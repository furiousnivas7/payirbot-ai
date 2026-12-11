#include "payirbot/UnixSocketServer.h"

#include <cerrno>
#include <exception>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

namespace payirbot {

namespace {

#ifdef MSG_NOSIGNAL
constexpr int kSendFlags = MSG_NOSIGNAL;
#else
constexpr int kSendFlags = 0;
#endif

std::string errnoText(const char* what) {
    return std::string(what) + ": " + std::strerror(errno);
}

void configureFd(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        throw SocketServerError(errnoText("fcntl(O_NONBLOCK)"));
    }
    const int fdFlags = ::fcntl(fd, F_GETFD, 0);
    if (fdFlags < 0 || ::fcntl(fd, F_SETFD, fdFlags | FD_CLOEXEC) < 0) {
        throw SocketServerError(errnoText("fcntl(FD_CLOEXEC)"));
    }
#ifdef SO_NOSIGPIPE
    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
}

sockaddr_un addressFor(const std::string& path) {
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (path.empty() || path.size() >= sizeof(addr.sun_path)) {
        throw SocketServerError("socket path is empty or longer than " + std::to_string(sizeof(addr.sun_path) - 1) +
                                " bytes: " + path);
    }
    std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
    return addr;
}

// True if something is accepting connections on `path`.
bool someoneListening(const sockaddr_un& addr) {
    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        return false;
    }
    const bool connected = ::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof addr) == 0;
    ::close(fd);
    return connected;
}

void sendBestEffort(int fd, const std::string& line) {
    (void)::send(fd, line.data(), line.size(), kSendFlags);
}

}  // namespace

std::string IConnectionHandler::onRestrictedLine(ConnectionId, const std::string&) {
    return transportError("TOO_MANY_CLIENTS", "too many clients are connected");
}

UnixSocketServer::UnixSocketServer(SocketServerConfig config, IConnectionHandler& handler)
    : config_(std::move(config)), handler_(handler) {
    if (config_.maxClients == 0 || config_.maxLineBytes < 64) {
        throw SocketServerError("maxClients must be >= 1 and maxLineBytes >= 64");
    }
    if ((config_.mode & 0007u) != 0) {
        throw SocketServerError("socket mode must not grant access to others (o=---)");
    }
    const sockaddr_un addr = addressFor(config_.path);

    struct stat existing {};
    if (::lstat(config_.path.c_str(), &existing) == 0) {
        if (!S_ISSOCK(existing.st_mode)) {
            throw SocketServerError(config_.path + " exists and is not a socket; refusing to remove it");
        }
        if (someoneListening(addr)) {
            throw SocketServerError("another server is already listening on " + config_.path);
        }
        if (::unlink(config_.path.c_str()) != 0) {
            throw SocketServerError(errnoText("unlink(stale socket)"));
        }
    }

    listenFd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (listenFd_ < 0) {
        throw SocketServerError(errnoText("socket"));
    }
    try {
        configureFd(listenFd_);
        const mode_t oldMask = ::umask(0177);  // the socket file is created 0600
        const int bound = ::bind(listenFd_, reinterpret_cast<const sockaddr*>(&addr), sizeof addr);
        const int bindErrno = errno;
        ::umask(oldMask);
        if (bound != 0) {
            errno = bindErrno;
            throw SocketServerError(errnoText(("bind " + config_.path).c_str()));
        }
        if (::chmod(config_.path.c_str(), static_cast<mode_t>(config_.mode)) != 0) {
            throw SocketServerError(errnoText("chmod"));
        }
        struct stat mine {};
        if (::stat(config_.path.c_str(), &mine) != 0) {
            throw SocketServerError(errnoText("stat"));
        }
        socketDev_ = mine.st_dev;
        socketIno_ = mine.st_ino;
        if (::listen(listenFd_, 8) != 0) {
            throw SocketServerError(errnoText("listen"));
        }
    } catch (...) {
        ::close(listenFd_);
        listenFd_ = -1;
        ::unlink(config_.path.c_str());
        throw;
    }
}

UnixSocketServer::~UnixSocketServer() {
    closeAll();
}

void UnixSocketServer::closeAll() noexcept {
    while (!clients_.empty()) {
        closeClient(clients_.begin()->first);
    }
    if (listenFd_ >= 0) {
        ::close(listenFd_);
        listenFd_ = -1;
        struct stat now {};
        if (::lstat(config_.path.c_str(), &now) == 0 && now.st_dev == socketDev_ && now.st_ino == socketIno_) {
            ::unlink(config_.path.c_str());
        }
    }
}

std::size_t UnixSocketServer::clientCount() const {
    std::size_t n = 0;
    for (const auto& entry : clients_) {
        n += entry.second.restricted ? 0 : 1;
    }
    return n;
}

std::size_t UnixSocketServer::restrictedCount() const {
    return clients_.size() - clientCount();
}

std::string UnixSocketServer::transportErrorLine(const std::string& code, const std::string& message) noexcept {
    try {
        return handler_.transportError(code, message) + "\n";
    } catch (...) {
        return "{\"ok\":false,\"error\":{\"code\":\"" + code + "\",\"message\":\"transport error\"}}\n";
    }
}

std::string UnixSocketServer::handle(ConnectionId id, const Client& client, const std::string& line,
                                     bool& failed) noexcept {
    try {
        return (client.restricted ? handler_.onRestrictedLine(id, line) : handler_.onLine(id, line)) + "\n";
    } catch (const std::exception& e) {
        failed = true;
        return transportErrorLine("INTERNAL_ERROR", std::string("request failed: ") + e.what());
    } catch (...) {
        failed = true;
        return transportErrorLine("INTERNAL_ERROR", "request failed");
    }
}

void UnixSocketServer::closeClient(ConnectionId id) {
    auto it = clients_.find(id);
    if (it == clients_.end()) {
        return;
    }
    ::close(it->second.fd);
    clients_.erase(it);
    try {
        handler_.onDisconnect(id);
    } catch (...) {
    }
}

void UnixSocketServer::acceptPending() {
    while (true) {
        const int fd = ::accept(listenFd_, nullptr, nullptr);
        if (fd < 0) {
            return;  // EAGAIN (no more), or a transient error: try next poll
        }
        try {
            configureFd(fd);
        } catch (...) {
            ::close(fd);
            continue;
        }
        Client client;
        client.fd = fd;
        if (clientCount() >= config_.maxClients) {
            // Over the limit: accept as restricted (one safety command, then
            // closed). Evict the oldest restricted connection when those are
            // full too, so a flood of idle connections cannot lock anyone out.
            if (restrictedCount() >= config_.maxClients) {
                for (auto& entry : clients_) {
                    if (entry.second.restricted) {
                        sendBestEffort(entry.second.fd,
                                       transportErrorLine("TOO_MANY_CLIENTS", "evicted: too many connections"));
                        closeClient(entry.first);
                        break;
                    }
                }
            }
            client.restricted = true;
        }
        clients_.emplace(nextId_++, std::move(client));
    }
}

bool UnixSocketServer::readFrom(ConnectionId id, Client& client) {
    char buffer[4096];
    bool peerGone = false;  // still process complete lines it sent before closing
    while (true) {
        const ssize_t n = ::recv(client.fd, buffer, sizeof buffer, 0);
        if (n > 0) {
            client.in.append(buffer, static_cast<std::size_t>(n));
            if (client.in.size() > config_.maxLineBytes + sizeof buffer) {
                break;  // process what we have; the size check below decides
            }
            continue;
        }
        if (n == 0) {
            peerGone = true;
            break;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }
        peerGone = true;
        break;
    }

    std::size_t newline;
    while ((newline = client.in.find('\n')) != std::string::npos) {
        std::string line = client.in.substr(0, newline);
        client.in.erase(0, newline + 1);
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.size() > config_.maxLineBytes) {
            client.out += transportErrorLine("MESSAGE_TOO_LARGE",
                                             "messages are limited to " + std::to_string(config_.maxLineBytes) + " bytes");
            flush(client);
            return false;
        }
        if (line.empty()) {
            continue;
        }
        bool failed = false;
        client.out += handle(id, client, line, failed);
        if (failed || client.restricted) {
            flush(client);  // best effort; then close (failure: fail safe; restricted: one line only)
            return false;
        }
    }
    if (client.in.size() > config_.maxLineBytes) {
        client.out += transportErrorLine("MESSAGE_TOO_LARGE",
                                         "messages are limited to " + std::to_string(config_.maxLineBytes) + " bytes");
        flush(client);
        return false;
    }
    if (peerGone) {
        flush(client);  // best effort; the peer may still be reading
        return false;
    }
    return true;
}

bool UnixSocketServer::flush(Client& client) {
    while (!client.out.empty()) {
        const ssize_t n = ::send(client.fd, client.out.data(), client.out.size(), kSendFlags);
        if (n > 0) {
            client.out.erase(0, static_cast<std::size_t>(n));
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            break;
        }
        return false;
    }
    return client.out.size() <= config_.maxPendingOutputBytes;
}

void UnixSocketServer::pollOnce(std::chrono::milliseconds timeout) {
    if (listenFd_ < 0) {
        return;
    }
    std::vector<pollfd> fds;
    std::vector<ConnectionId> ids;
    fds.push_back(pollfd{listenFd_, POLLIN, 0});
    ids.push_back(0);
    for (const auto& entry : clients_) {
        short events = POLLIN;
        if (!entry.second.out.empty()) {
            events = static_cast<short>(events | POLLOUT);
        }
        fds.push_back(pollfd{entry.second.fd, events, 0});
        ids.push_back(entry.first);
    }
    const int ready = ::poll(fds.data(), static_cast<nfds_t>(fds.size()), static_cast<int>(timeout.count()));
    if (ready <= 0) {
        return;  // timeout, or EINTR (a signal): the caller's loop checks its stop flag
    }
    for (std::size_t i = 1; i < fds.size(); ++i) {
        auto it = clients_.find(ids[i]);
        if (it == clients_.end() || fds[i].revents == 0) {
            continue;
        }
        bool keep = true;
        if ((fds[i].revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
            keep = readFrom(ids[i], it->second);
        }
        if (keep) {
            keep = flush(it->second);
        }
        if (!keep) {
            closeClient(ids[i]);
        }
    }
    if ((fds[0].revents & POLLIN) != 0) {
        acceptPending();
    }
}

}  // namespace payirbot
