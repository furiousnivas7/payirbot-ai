#include "payirbot/SystemdNotify.h"

#include <cerrno>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace payirbot {

namespace {

long long parseWhole(const char* text, const char* name) {
    if (text == nullptr || *text == '\0') {
        throw std::invalid_argument(std::string(name) + " is empty");
    }
    for (const char* p = text; *p != '\0'; ++p) {
        if (*p < '0' || *p > '9') {
            throw std::invalid_argument(std::string(name) + "=" + text + " is not a whole number");
        }
    }
    errno = 0;
    char* end = nullptr;
    const long long value = std::strtoll(text, &end, 10);
    if (errno != 0 || end == nullptr || *end != '\0') {
        throw std::invalid_argument(std::string(name) + "=" + text + " is out of range");
    }
    return value;
}

}  // namespace

std::optional<SystemdNotifyConfig> systemdNotifyFromEnvironment(const char* notifySocket, const char* watchdogUsec,
                                                                const char* watchdogPid, long ownPid) {
    if (notifySocket == nullptr) {
        return std::nullopt;
    }
    const std::string path = notifySocket;
    if (path.empty() || (path[0] != '/' && path[0] != '@')) {
        throw std::invalid_argument("NOTIFY_SOCKET must be an absolute path or an abstract '@' name, got '" + path +
                                    "'");
    }
    if (path.size() >= sizeof(sockaddr_un{}.sun_path)) {
        throw std::invalid_argument("NOTIFY_SOCKET path is too long");
    }
    SystemdNotifyConfig config;
    config.socketPath = path;
    if (watchdogUsec != nullptr) {
        const long long usec = parseWhole(watchdogUsec, "WATCHDOG_USEC");
        if (usec <= 0) {
            throw std::invalid_argument("WATCHDOG_USEC must be > 0");
        }
        bool forUs = true;
        if (watchdogPid != nullptr) {
            forUs = parseWhole(watchdogPid, "WATCHDOG_PID") == ownPid;
        }
        if (forUs) {
            config.watchdogTimeout = std::chrono::microseconds(usec);
        }
    }
    return config;
}

SystemdNotifier::SystemdNotifier(std::string socketPath) : path_(std::move(socketPath)) {
    fd_ = ::socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        lastError_ = std::string("socket: ") + std::strerror(errno);
        return;
    }
    ::fcntl(fd_, F_SETFD, FD_CLOEXEC);
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
    }
}

SystemdNotifier::~SystemdNotifier() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

bool SystemdNotifier::send(const std::string& message) noexcept {
    if (fd_ < 0) {
        return false;
    }
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (path_.empty() || path_.size() >= sizeof addr.sun_path) {
        lastError_ = "bad NOTIFY_SOCKET path";
        return false;
    }
    std::memcpy(addr.sun_path, path_.data(), path_.size());
    socklen_t length = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + path_.size());
    if (path_[0] == '@') {
        addr.sun_path[0] = '\0';  // Linux abstract namespace; fails harmlessly elsewhere
    } else {
        length = static_cast<socklen_t>(length + 1);  // include the terminating NUL
    }
    int flags = MSG_DONTWAIT;
#ifdef MSG_NOSIGNAL
    flags |= MSG_NOSIGNAL;
#endif
    const ssize_t sent =
        ::sendto(fd_, message.data(), message.size(), flags, reinterpret_cast<const sockaddr*>(&addr), length);
    if (sent < 0 || static_cast<std::size_t>(sent) != message.size()) {
        lastError_ = std::string("sendto ") + path_ + ": " + (sent < 0 ? std::strerror(errno) : "short write");
        return false;
    }
    lastError_.clear();
    return true;
}

WatchdogHealth checkWatchdogHealth(std::chrono::nanoseconds now, std::chrono::nanoseconds supervisorBeat,
                                   std::chrono::nanoseconds scanBeat, std::chrono::nanoseconds limit) {
    using std::chrono::duration_cast;
    using std::chrono::milliseconds;
    WatchdogHealth result;
    if (now - supervisorBeat > limit) {
        result.reason = "loop supervisor thread silent for " +
                        std::to_string(duration_cast<milliseconds>(now - supervisorBeat).count()) + " ms";
        return result;
    }
    if (now - scanBeat > limit) {
        result.reason = "obstacle scan thread silent for " +
                        std::to_string(duration_cast<milliseconds>(now - scanBeat).count()) + " ms";
        return result;
    }
    result.healthy = true;
    return result;
}

}  // namespace payirbot
