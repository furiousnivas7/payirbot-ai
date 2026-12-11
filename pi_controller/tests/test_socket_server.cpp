#include "TestHarness.h"
#include "ControllerRig.h"

#include "payirbot/ControllerRuntime.h"
#include "payirbot/Json.h"
#include "payirbot/MockGpioBackend.h"
#include "payirbot/MockPwmChannel.h"
#include "payirbot/SteadyClock.h"
#include "payirbot/RobotCommandProtocol.h"
#include "payirbot/UnixSocketServer.h"

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>
#include <atomic>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <thread>

using namespace payirbot;
using namespace std::chrono_literals;

namespace {

// Temporary directory for socket files, removed (with its contents) on exit.
struct TempDir {
    std::string path;
    TempDir() {
        const char* base = std::getenv("TMPDIR");
        std::string tmpl = std::string(base != nullptr && std::strlen(base) < 60 ? base : "/tmp") + "/pbsockXXXXXX";
        std::vector<char> buffer(tmpl.begin(), tmpl.end());
        buffer.push_back('\0');
        path = ::mkdtemp(buffer.data()) != nullptr ? std::string(buffer.data()) : std::string();
    }
    ~TempDir() {
        for (const char* name : {"/s.sock", "/file", "/other.sock"}) {
            ::unlink((path + name).c_str());
        }
        ::rmdir(path.c_str());
    }
    std::string file(const char* name) const { return path + "/" + name; }
};

// Echoes lines back as "echo:<line>" and records disconnects.
struct EchoHandler : IConnectionHandler {
    std::vector<ConnectionId> disconnected;
    std::vector<std::string> lines;
    std::string onLine(ConnectionId, const std::string& line) override {
        lines.push_back(line);
        return "echo:" + line;
    }
    void onDisconnect(ConnectionId id) override { disconnected.push_back(id); }
    std::string transportError(const std::string& code, const std::string&) override { return "error:" + code; }
};

int connectTo(const std::string& path) {
    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
        ::close(fd);
        return -1;
    }
    timeval tv{2, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
#ifdef SO_NOSIGPIPE
    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof one);
#endif
    return fd;
}

void sendAll(int fd, const std::string& data) {
    std::size_t sent = 0;
    while (sent < data.size()) {
        const ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, 0);
        if (n <= 0) {
            return;
        }
        sent += static_cast<std::size_t>(n);
    }
}

void pump(UnixSocketServer& server, int rounds = 5) {
    for (int i = 0; i < rounds; ++i) {
        server.pollOnce(5ms);
    }
}

// Reads one line, pumping the server (gives up after ~10 s). Empty on EOF/timeout.
std::string readLine(int fd, UnixSocketServer& server) {
    std::string line;
    char c;
    for (int guard = 0; guard < 2000; ++guard) {
        pump(server, 1);
        const ssize_t n = ::recv(fd, &c, 1, MSG_DONTWAIT);
        if (n == 1) {
            if (c == '\n') {
                return line;
            }
            line += c;
            continue;
        }
        if (n == 0) {
            return line;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            return line;
        }
    }
    return line;
}

bool peerClosed(int fd, UnixSocketServer& server) {
    pump(server);
    char c;
    for (int i = 0; i < 50; ++i) {
        const ssize_t n = ::recv(fd, &c, 1, MSG_DONTWAIT);
        if (n == 0) {
            return true;
        }
        pump(server, 1);
    }
    return false;
}

SocketServerConfig configAt(const std::string& path) {
    SocketServerConfig c;
    c.path = path;
    return c;
}

}  // namespace

TEST_CASE("socket: created 0660, removed on shutdown") {
    TempDir dir;
    EchoHandler handler;
    const std::string path = dir.file("s.sock");
    {
        UnixSocketServer server(configAt(path), handler);
        struct stat st {};
        CHECK(::stat(path.c_str(), &st) == 0);
        CHECK(S_ISSOCK(st.st_mode));
        CHECK((st.st_mode & 0777) == 0660);
    }
    struct stat st {};
    CHECK(::stat(path.c_str(), &st) != 0);
}

TEST_CASE("socket: refuses an existing non-socket file and leaves it alone") {
    TempDir dir;
    EchoHandler handler;
    const std::string path = dir.file("file");
    { std::ofstream(path) << "important"; }
    CHECK_THROWS_AS(UnixSocketServer(configAt(path), handler), SocketServerError);
    std::ifstream in(path);
    std::string content;
    in >> content;
    CHECK(content == "important");
}

TEST_CASE("socket: refuses when another server is listening; replaces a stale socket file") {
    TempDir dir;
    EchoHandler handler;
    const std::string path = dir.file("s.sock");
    {
        UnixSocketServer first(configAt(path), handler);
        CHECK_THROWS_AS(UnixSocketServer(configAt(path), handler), SocketServerError);
    }
    // stale: a bound socket file with nobody listening
    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
    CHECK(::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) == 0);
    ::close(fd);
    CHECK_NOTHROW(UnixSocketServer(configAt(path), handler));
}

TEST_CASE("socket: invalid configuration is rejected") {
    TempDir dir;
    EchoHandler handler;
    CHECK_THROWS_AS(UnixSocketServer(configAt(dir.path + "/" + std::string(120, 'x')), handler), SocketServerError);
    CHECK_THROWS_AS(UnixSocketServer(configAt(""), handler), SocketServerError);
    SocketServerConfig c = configAt(dir.file("s.sock"));
    c.mode = 0666;  // world access
    CHECK_THROWS_AS(UnixSocketServer(c, handler), SocketServerError);
    c = configAt(dir.file("s.sock"));
    c.maxClients = 0;
    CHECK_THROWS_AS(UnixSocketServer(c, handler), SocketServerError);
}

TEST_CASE("socket: line framing: split writes, several lines per write, CRLF, blank lines") {
    TempDir dir;
    EchoHandler handler;
    UnixSocketServer server(configAt(dir.file("s.sock")), handler);
    const int fd = connectTo(server.path());
    CHECK(fd >= 0);
    sendAll(fd, "he");
    pump(server);
    sendAll(fd, "llo\n\nsecond\r\nthird\n");
    CHECK(readLine(fd, server) == "echo:hello");
    CHECK(readLine(fd, server) == "echo:second");
    CHECK(readLine(fd, server) == "echo:third");
    CHECK(handler.lines.size() == 3);
    ::close(fd);
}

TEST_CASE("socket: oversized message gets MESSAGE_TOO_LARGE and the connection is closed") {
    TempDir dir;
    EchoHandler handler;
    SocketServerConfig c = configAt(dir.file("s.sock"));
    c.maxLineBytes = 128;
    UnixSocketServer server(c, handler);
    const int fd = connectTo(server.path());
    sendAll(fd, std::string(400, 'a'));  // no newline at all
    CHECK(readLine(fd, server) == "error:MESSAGE_TOO_LARGE");
    CHECK(peerClosed(fd, server));
    CHECK(handler.disconnected.size() == 1);
    CHECK(handler.lines.empty());
    ::close(fd);
}

TEST_CASE("socket: extra clients beyond the limit get one restricted line, then are closed") {
    TempDir dir;
    EchoHandler handler;
    SocketServerConfig c = configAt(dir.file("s.sock"));
    c.maxClients = 2;
    UnixSocketServer server(c, handler);
    const int a = connectTo(server.path());
    const int b = connectTo(server.path());
    pump(server);
    const int extra = connectTo(server.path());
    pump(server);
    CHECK(server.clientCount() == 2);
    CHECK(server.restrictedCount() == 1);
    sendAll(extra, "hello\n");
    // The default onRestrictedLine refuses; the full handler never saw it.
    CHECK(readLine(extra, server) == "error:TOO_MANY_CLIENTS");
    CHECK(peerClosed(extra, server));
    CHECK(handler.lines.empty());
    CHECK(server.clientCount() == 2);
    CHECK(server.restrictedCount() == 0);
    ::close(a);
    ::close(b);
    ::close(extra);
}

TEST_CASE("socket: a disconnect is reported once; a command sent just before closing still runs") {
    TempDir dir;
    EchoHandler handler;
    UnixSocketServer server(configAt(dir.file("s.sock")), handler);
    const int fd = connectTo(server.path());
    pump(server);
    sendAll(fd, "last words\n");
    ::close(fd);
    pump(server, 10);
    CHECK(handler.lines.size() == 1 && handler.lines[0] == "last words");
    CHECK(handler.disconnected.size() == 1);
    CHECK(server.clientCount() == 0);
}

TEST_CASE("socket: end to end: START over the socket, then disconnect stops the robot") {
    TempDir dir;
    testrig::ControllerRig rig;
    RobotCommandProtocol protocol(rig.controller);
    UnixSocketServer server(configAt(dir.file("s.sock")), protocol);
    const int fd = connectTo(server.path());

    sendAll(fd, "{\"command\":\"START\",\"id\":1}\n");
    Json r = Json::parse(readLine(fd, server));
    CHECK(r.find("error") != nullptr && r.at("error").at("code").asString() == "NOT_PERMITTED");

    rig.scans(3);
    sendAll(fd, "{\"command\":\"START\",\"id\":2}\n");
    r = Json::parse(readLine(fd, server));
    CHECK(r.at("ok").asBool());
    CHECK(r.at("id").asNumber() == 2.0);
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);

    sendAll(fd, "{bad json\n");
    r = Json::parse(readLine(fd, server));
    CHECK(r.at("error").at("code").asString() == "INVALID_JSON");
    CHECK(rig.controller.status().state == RobotState::LineFollowing);  // a bad message does not stop or start

    ::close(fd);
    pump(server, 10);
    CHECK(rig.motorsStopped());
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.stbyNeverHigh());
}

TEST_CASE("socket: end to end: EMERGENCY_STOP sent by a one-shot client is honoured") {
    TempDir dir;
    testrig::ControllerRig rig;
    RobotCommandProtocol protocol(rig.controller);
    UnixSocketServer server(configAt(dir.file("s.sock")), protocol);
    rig.startFollowing();
    rig.controller.step();
    const int fd = connectTo(server.path());
    sendAll(fd, "{\"command\":\"EMERGENCY_STOP\"}\n");
    ::close(fd);
    pump(server, 10);
    CHECK(rig.controller.status().state == RobotState::EmergencyStop);
    CHECK(rig.motorsStopped());
}

// ── Phase 7 ────────────────────────────────────────────────────────────────

namespace {

// Echoes, except that "boom" makes the handler throw.
struct ThrowingHandler : EchoHandler {
    std::string onLine(ConnectionId id, const std::string& line) override {
        if (line == "boom") {
            throw std::runtime_error("handler failure");
        }
        return EchoHandler::onLine(id, line);
    }
};

// Blocking read of one line (2 s receive timeout from connectTo); no server pump.
std::string readLineBlocking(int fd) {
    std::string line;
    char c;
    while (::recv(fd, &c, 1, 0) == 1) {
        if (c == '\n') {
            return line;
        }
        line += c;
    }
    return line;
}

bool eofBlocking(int fd) {
    char c;
    return ::recv(fd, &c, 1, 0) == 0;
}

}  // namespace

TEST_CASE("p7 F1: a throwing handler never escapes pollOnce; that client gets INTERNAL_ERROR and is closed") {
    TempDir dir;
    ThrowingHandler handler;
    UnixSocketServer server(configAt(dir.file("s.sock")), handler);
    const int bad = connectTo(server.path());
    const int good = connectTo(server.path());
    pump(server);
    sendAll(bad, "boom\n");
    bool escaped = false;
    try {
        pump(server, 10);
    } catch (...) {
        escaped = true;
    }
    CHECK(!escaped);
    CHECK(readLine(bad, server) == "error:INTERNAL_ERROR");
    CHECK(peerClosed(bad, server));
    CHECK(handler.disconnected.size() == 1);  // reported: a controlling client would stop the robot
    sendAll(good, "still here\n");
    CHECK(readLine(good, server) == "echo:still here");
    ::close(bad);
    ::close(good);
}

TEST_CASE("p7 F3: EMERGENCY_STOP from a connection over the client limit is executed") {
    TempDir dir;
    testrig::ControllerRig rig;
    RobotCommandProtocol protocol(rig.controller);
    SocketServerConfig c = configAt(dir.file("s.sock"));
    c.maxClients = 1;
    UnixSocketServer server(c, protocol);
    const int driver = connectTo(server.path());
    rig.scans(3);
    sendAll(driver, "{\"command\":\"START\"}\n");
    CHECK(Json::parse(readLine(driver, server)).at("ok").asBool());
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);

    const int extra = connectTo(server.path());  // over the limit
    pump(server);
    CHECK(server.restrictedCount() == 1);
    sendAll(extra, "{\"command\":\"EMERGENCY_STOP\"}\n");
    const Json r = Json::parse(readLine(extra, server));
    CHECK(r.at("ok").asBool());
    CHECK(rig.controller.status().state == RobotState::EmergencyStop);
    CHECK(rig.motorsStopped());
    CHECK(peerClosed(extra, server));
    CHECK(server.clientCount() == 1);  // the driver is still connected

    const int another = connectTo(server.path());  // over the limit: may not RESET
    pump(server);
    sendAll(another, "{\"command\":\"RESET\"}\n");
    CHECK(Json::parse(readLine(another, server)).at("error").at("code").asString() == "TOO_MANY_CLIENTS");
    CHECK(rig.controller.status().state == RobotState::EmergencyStop);
    CHECK(rig.stbyNeverHigh());
    ::close(driver);
    ::close(extra);
    ::close(another);
}

TEST_CASE("p7 F3: idle over-limit connections are evicted oldest-first, never piling up") {
    TempDir dir;
    EchoHandler handler;
    SocketServerConfig c = configAt(dir.file("s.sock"));
    c.maxClients = 1;
    UnixSocketServer server(c, handler);
    const int full = connectTo(server.path());
    pump(server);
    const int r1 = connectTo(server.path());
    pump(server);
    const int r2 = connectTo(server.path());
    pump(server);
    CHECK(server.clientCount() == 1);
    CHECK(server.restrictedCount() == 1);
    CHECK(readLine(r1, server) == "error:TOO_MANY_CLIENTS");  // evicted
    CHECK(peerClosed(r1, server));
    sendAll(r2, "x\n");
    CHECK(readLine(r2, server) == "error:TOO_MANY_CLIENTS");
    CHECK(peerClosed(r2, server));
    CHECK(handler.lines.empty());
    ::close(full);
    ::close(r1);
    ::close(r2);
}

TEST_CASE("p7 shutdown: destroying the server with clients connected stops the robot and closes them") {
    TempDir dir;
    testrig::ControllerRig rig;
    RobotCommandProtocol protocol(rig.controller);
    auto server = std::make_unique<UnixSocketServer>(configAt(dir.file("s.sock")), protocol);
    const int driver = connectTo(server->path());
    const int watcher = connectTo(server->path());
    rig.scans(3);
    sendAll(driver, "{\"command\":\"START\"}\n");
    CHECK(Json::parse(readLine(driver, *server)).at("ok").asBool());
    rig.controller.step();
    CHECK(rig.leftDuty() > 0.0);
    sendAll(watcher, "{\"command\":\"STATUS\"}\n");
    CHECK(Json::parse(readLine(watcher, *server)).at("ok").asBool());

    server.reset();
    CHECK(rig.controller.status().state == RobotState::Idle);
    CHECK(rig.motorsStopped());
    CHECK(eofBlocking(driver));
    CHECK(eofBlocking(watcher));
    CHECK(::access((dir.file("s.sock")).c_str(), F_OK) != 0);  // socket file removed
    CHECK(rig.stbyNeverHigh());
    ::close(driver);
    ::close(watcher);
}

TEST_CASE("p7 shutdown: the full runtime (real threads, real socket) shuts down safely with clients connected") {
    TempDir dir;
    MockGpioBackend backend;
    backend.setEventRecording(false);
    MockPwmChannel leftPwm("PWMA");
    MockPwmChannel rightPwm("PWMB");
    SteadyClock clock;
    RuntimeOptions options;
    SocketServerConfig sc;
    sc.path = dir.file("s.sock");
    options.socket = sc;
    options.maxRunTime = std::chrono::seconds(20);  // backstop only
    options.lineSensors.polarity = SensorPolarity::ActiveHigh;
    std::atomic<bool> stop{false};
    std::ostringstream out;
    int rc = -1;
    std::thread runtime([&] { rc = runRobotRuntime(backend, leftPwm, rightPwm, clock, stop, options, out); });

    int a = -1;
    for (int i = 0; i < 200 && a < 0; ++i) {
        a = connectTo(sc.path);
        if (a < 0) {
            std::this_thread::sleep_for(10ms);
        }
    }
    const int b = connectTo(sc.path);
    CHECK(a >= 0 && b >= 0);
    sendAll(a, "{\"command\":\"STATUS\"}\n");
    CHECK(Json::parse(readLineBlocking(a)).at("ok").asBool());
    sendAll(b, "{\"command\":\"START\"}\n");  // no echo simulator: sensors fault, START refused
    CHECK(Json::parse(readLineBlocking(b)).at("error").at("code").asString() == "NOT_PERMITTED");

    stop.store(true);  // both clients still connected
    runtime.join();
    CHECK(rc == 0);
    CHECK(out.str().find("Shutdown complete: all outputs LOW, STBY LOW, all lines released.") != std::string::npos);
    CHECK(eofBlocking(a));
    CHECK(eofBlocking(b));
    CHECK(backend.claimedCount() == 0);
    CHECK(!backend.wasEverHigh(testrig::bcm(PinRole::MotorStandby)));
    CHECK(!leftPwm.wasEverNonZero());
    CHECK(!rightPwm.wasEverNonZero());
    CHECK(leftPwm.dutyCycle() == 0.0 && rightPwm.dutyCycle() == 0.0);
    ::close(a);
    ::close(b);
}
