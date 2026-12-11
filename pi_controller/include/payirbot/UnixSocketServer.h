#pragma once
// Local-only command transport: a Unix domain stream socket carrying
// newline-delimited messages (one request per line, one response per line).
//
// Security / robustness:
//   - Unix socket only: no TCP, nothing reachable from the network.
//   - Created with a restrictive umask, then chmod to `mode` (default 0660:
//     owner and group only). Access control is the filesystem's.
//   - Refuses to start if `path` exists and is not a socket (never deletes
//     an unrelated file), or if another live server is listening on it.
//     A stale socket file (nobody listening) is removed and replaced.
//   - Non-blocking; at most maxClients full connections. Phase 7: a
//     connection over that limit is accepted as RESTRICTED (at most
//     maxClients of those; the oldest is evicted when full): its first line
//     goes to onRestrictedLine(), which may only act on safety commands, then
//     the connection is closed. A full server can therefore never block an
//     emergency stop. Lines longer than maxLineBytes get an error
//     line and the connection is closed; a client that does not read its
//     responses is dropped once maxPendingOutputBytes is buffered.
//   - SIGPIPE is suppressed per socket (a client vanishing cannot kill the
//     controller).
//   - The socket file is removed on destruction (only if it is still ours).
//   - A handler that throws never escapes pollOnce(): the client gets an
//     INTERNAL_ERROR line and is closed (which reports its disconnect).
//
// Single-threaded: call pollOnce() from one thread.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <sys/types.h>

namespace payirbot {

class SocketServerError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

using ConnectionId = std::uint64_t;  // never 0 (0 is the controller's "local" client)

class IConnectionHandler {
public:
    virtual ~IConnectionHandler() = default;
    // One complete line (without the newline). Returns the response line.
    virtual std::string onLine(ConnectionId client, const std::string& line) = 0;
    virtual void onDisconnect(ConnectionId client) = 0;
    // Error line sent by the transport itself (oversized line, too many clients).
    virtual std::string transportError(const std::string& code, const std::string& message) = 0;
    // First line from a connection over the client limit. The default refuses
    // it; the robot protocol still executes EMERGENCY_STOP / STOP.
    virtual std::string onRestrictedLine(ConnectionId client, const std::string& line);
};

struct SocketServerConfig {
    std::string path;
    std::size_t maxClients = 4;
    std::size_t maxLineBytes = 4096;
    std::size_t maxPendingOutputBytes = 1 << 20;
    unsigned mode = 0660;
};

class UnixSocketServer {
public:
    UnixSocketServer(SocketServerConfig config, IConnectionHandler& handler);
    ~UnixSocketServer();

    UnixSocketServer(const UnixSocketServer&) = delete;
    UnixSocketServer& operator=(const UnixSocketServer&) = delete;

    // Wait up to `timeout` for activity, then accept / read / respond / write.
    void pollOnce(std::chrono::milliseconds timeout);

    std::size_t clientCount() const;            // full (unrestricted) connections
    std::size_t restrictedCount() const;        // over-limit, one-line connections
    const std::string& path() const { return config_.path; }

private:
    struct Client {
        int fd = -1;
        std::string in;
        std::string out;
        bool restricted = false;
    };

    void acceptPending();
    bool readFrom(ConnectionId id, Client& client);   // false: close it
    std::string handle(ConnectionId id, const Client& client, const std::string& line, bool& failed) noexcept;
    std::string transportErrorLine(const std::string& code, const std::string& message) noexcept;
    bool flush(Client& client);                       // false: close it
    void closeClient(ConnectionId id);
    void closeAll() noexcept;

    SocketServerConfig config_;
    IConnectionHandler& handler_;
    int listenFd_ = -1;
    dev_t socketDev_ = 0;
    ino_t socketIno_ = 0;
    ConnectionId nextId_ = 1;
    std::map<ConnectionId, Client> clients_;
};

}  // namespace payirbot
