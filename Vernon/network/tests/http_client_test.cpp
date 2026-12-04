#include "network/http_client.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketHandle = SOCKET;
constexpr SocketHandle kInvalidSocket = INVALID_SOCKET;
inline void closeSocket(SocketHandle s) {
    if (s != INVALID_SOCKET) {
        closesocket(s);
    }
}
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using SocketHandle = int;
constexpr SocketHandle kInvalidSocket = -1;
inline void closeSocket(SocketHandle s) {
    if (s >= 0) {
        ::close(s);
    }
}
#endif

#include <atomic>
#include <cctype>
#include <chrono>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace vernon::net {
namespace {

using namespace std::chrono_literals;

/// Minimal local loopback HTTP/1.1 mock server for testing HttpClient without external dependencies.
class LocalHttpServer {
public:
    LocalHttpServer() {
#ifdef _WIN32
        WSADATA wsa{};
        WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
        listen_sock_ = ::socket(AF_INET, SOCK_STREAM, 0);
        EXPECT_NE(listen_sock_, kInvalidSocket);

        int reuse = 1;
        ::setsockopt(listen_sock_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&reuse), sizeof(reuse));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        EXPECT_EQ(::bind(listen_sock_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), 0);
        EXPECT_EQ(::listen(listen_sock_, 32), 0);

        sockaddr_in bound{};
        socklen_t len = sizeof(bound);
        EXPECT_EQ(::getsockname(listen_sock_, reinterpret_cast<sockaddr *>(&bound), &len), 0);
        port_ = ntohs(bound.sin_port);

        running_.store(true);
        accept_thread_ = std::thread([this]() { acceptLoop(); });
    }

    ~LocalHttpServer() {
        running_.store(false);
        // Poke the listening socket so accept() unblocks immediately.
        SocketHandle poke = ::socket(AF_INET, SOCK_STREAM, 0);
        if (poke != kInvalidSocket) {
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            addr.sin_port = htons(port_);
            ::connect(poke, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
            closeSocket(poke);
        }
        closeSocket(listen_sock_);
        listen_sock_ = kInvalidSocket;
        if (accept_thread_.joinable()) {
            accept_thread_.join();
        }
        for (std::thread &t : client_threads_) {
            if (t.joinable()) {
                t.join();
            }
        }
    }

    std::string url(const std::string &path) const { return "http://127.0.0.1:" + std::to_string(port_) + path; }

private:
    void acceptLoop() {
        while (running_.load()) {
            SocketHandle client = ::accept(listen_sock_, nullptr, nullptr);
            if (client == kInvalidSocket) {
                break;
            }
            if (!running_.load()) {
                closeSocket(client);
                break;
            }
            client_threads_.emplace_back([this, client]() { handleClient(client); });
        }
    }

    void handleClient(SocketHandle client) {
        std::string raw;
        char buf[4096];
        usize header_end = std::string::npos;
        usize content_length = 0;

        while (running_.load()) {
            const int n = ::recv(client, buf, sizeof(buf), 0);
            if (n <= 0) {
                break;
            }
            raw.append(buf, static_cast<usize>(n));
            if (header_end == std::string::npos) {
                header_end = raw.find("\r\n\r\n");
                if (header_end != std::string::npos) {
                    const std::string headers_lower = [&]() {
                        std::string s = raw.substr(0, header_end);
                        for (char &c : s) {
                            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                        }
                        return s;
                    }();
                    if (const usize cl = headers_lower.find("content-length:"); cl != std::string::npos) {
                        const usize eol = headers_lower.find("\r\n", cl);
                        const std::string val = headers_lower.substr(cl + 15, eol - (cl + 15));
                        content_length = static_cast<usize>(std::stoull(val));
                    }
                }
            }
            if (header_end != std::string::npos && raw.size() >= header_end + 4 + content_length) {
                break;
            }
        }

        if (header_end == std::string::npos) {
            closeSocket(client);
            return;
        }

        const std::string req_line = raw.substr(0, raw.find("\r\n"));
        const usize sp1 = req_line.find(' ');
        const usize sp2 = req_line.find(' ', sp1 + 1);
        const std::string method = req_line.substr(0, sp1);
        const std::string target = req_line.substr(sp1 + 1, sp2 - sp1 - 1);
        const std::string headers_str = raw.substr(0, header_end);
        const std::string body = raw.substr(header_end + 4, content_length);

        i32 status = 200;
        std::string status_text = "OK";
        std::string content_type = "text/plain";
        std::vector<u8> resp_body;

        if (target == "/ping") {
            const std::string s = "pong";
            resp_body.assign(s.begin(), s.end());
        } else if (target == "/login" && method == "POST") {
            content_type = "application/json";
            nlohmann::json req_json = nlohmann::json::parse(body);
            nlohmann::json resp_json = {
                {"ok", true}, {"player_id", req_json.value("player_id", "")}, {"token", "tok_123"}};
            const std::string s = resp_json.dump();
            resp_body.assign(s.begin(), s.end());
        } else if (target == "/sync_states" && method == "POST") {
            content_type = "application/json";
            const bool has_custom = headers_str.find("X-Client-Tag: vernon-test") != std::string::npos;
            nlohmann::json resp_json = {{"synced", true}, {"has_custom_header", has_custom}, {"bytes", body.size()}};
            const std::string s = resp_json.dump();
            resp_body.assign(s.begin(), s.end());
        } else if (target == "/get_tiles") {
            content_type = "application/octet-stream";
            resp_body.resize(512);
            for (usize i = 0; i < resp_body.size(); ++i) {
                resp_body[i] = static_cast<u8>(i & 0xFF);
            }
        } else if (target.rfind("/echo_id?n=", 0) == 0) {
            const std::string s = target.substr(11);
            resp_body.assign(s.begin(), s.end());
        } else if (target.rfind("/slow?ms=", 0) == 0) {
            const int delay_ms = std::stoi(target.substr(9));
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(delay_ms);
            while (running_.load() && std::chrono::steady_clock::now() < end) {
                std::this_thread::sleep_for(10ms);
            }
            const std::string s = "slow_done";
            resp_body.assign(s.begin(), s.end());
        } else {
            status = 404;
            status_text = "Not Found";
            const std::string s = "missing:" + target;
            resp_body.assign(s.begin(), s.end());
        }

        std::string wire = "HTTP/1.1 " + std::to_string(status) + " " + status_text + "\r\n" +
                           "Content-Type: " + content_type + "\r\n" +
                           "Content-Length: " + std::to_string(resp_body.size()) + "\r\n" + "X-Vernon-Mock: 1\r\n" +
                           "Connection: close\r\n\r\n";
        std::vector<u8> packet(wire.begin(), wire.end());
        packet.insert(packet.end(), resp_body.begin(), resp_body.end());

        usize sent = 0;
        while (sent < packet.size()) {
            const int n = ::send(client, reinterpret_cast<const char *>(packet.data() + sent),
                                 static_cast<int>(packet.size() - sent), 0);
            if (n <= 0) {
                break;
            }
            sent += static_cast<usize>(n);
        }
        closeSocket(client);
    }

    SocketHandle listen_sock_{kInvalidSocket};
    u16 port_{0};
    std::atomic<bool> running_{false};
    std::thread accept_thread_;
    std::vector<std::thread> client_threads_;
};

bool pumpUntil(HttpClient &client, const std::function<bool()> &done, std::chrono::milliseconds timeout = 5000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!done() && std::chrono::steady_clock::now() < deadline) {
        client.poll();
        if (!done()) {
            std::this_thread::sleep_for(5ms);
        }
    }
    return done();
}

TEST(UrlParserTest, ParsesHttpHttpsPortsIPv6AndQueries) {
    auto r1 = parseUrl("http://127.0.0.1:8000/get_tiles?lod=2");
    ASSERT_TRUE(r1);
    EXPECT_FALSE(r1.unwrap().secure);
    EXPECT_EQ(r1.unwrap().host, "127.0.0.1");
    EXPECT_EQ(r1.unwrap().port, 8000);
    EXPECT_EQ(r1.unwrap().target, "/get_tiles?lod=2");

    auto r2 = parseUrl("https://api.example.com");
    ASSERT_TRUE(r2);
    EXPECT_TRUE(r2.unwrap().secure);
    EXPECT_EQ(r2.unwrap().host, "api.example.com");
    EXPECT_EQ(r2.unwrap().port, 443);
    EXPECT_EQ(r2.unwrap().target, "/");

    auto r3 = parseUrl("http://[::1]:9090/sync_states#ignored");
    ASSERT_TRUE(r3);
    EXPECT_EQ(r3.unwrap().host, "::1");
    EXPECT_EQ(r3.unwrap().port, 9090);
    EXPECT_EQ(r3.unwrap().target, "/sync_states");

    EXPECT_FALSE(parseUrl("ftp://example.com/file"));
    EXPECT_FALSE(parseUrl("not-a-url"));
    EXPECT_FALSE(parseUrl("http://localhost:99999/bad"));
}

TEST(HttpClientTest, JsonPostAndBinaryDownloadDeliverOnMainThreadPoll) {
    LocalHttpServer server;
    HttpClient client;
    const std::thread::id main_thread = std::this_thread::get_id();

    bool login_done = false;
    bool sync_done = false;
    bool tiles_done = false;
    std::thread::id login_cb_thread{};

    // 1. JSON POST /login
    {
        const std::string payload = nlohmann::json{{"player_id", "alice"}}.dump();
        HttpRequest req;
        req.method = "POST";
        req.url = server.url("/login");
        req.headers = {{"Content-Type", "application/json"}};
        req.body.assign(payload.begin(), payload.end());
        client.send(std::move(req), [&](HttpResponse resp) {
            login_cb_thread = std::this_thread::get_id();
            EXPECT_TRUE(resp.ok()) << resp.error;
            EXPECT_EQ(resp.status_code, 200);
            const auto json = nlohmann::json::parse(resp.bodyString());
            EXPECT_EQ(json.at("player_id"), "alice");
            EXPECT_EQ(json.at("token"), "tok_123");
            login_done = true;
        });
    }

    // 2. JSON POST /sync_states with custom header
    {
        const std::string payload = nlohmann::json{{"state", "ok"}}.dump();
        HttpRequest req;
        req.method = "POST";
        req.url = server.url("/sync_states");
        req.headers = {{"Content-Type", "application/json"}, {"X-Client-Tag", "vernon-test"}};
        req.body.assign(payload.begin(), payload.end());
        client.send(std::move(req), [&](HttpResponse resp) {
            EXPECT_EQ(std::this_thread::get_id(), main_thread);
            EXPECT_TRUE(resp.ok()) << resp.error;
            const auto json = nlohmann::json::parse(resp.bodyString());
            EXPECT_TRUE(json.at("synced").get<bool>());
            EXPECT_TRUE(json.at("has_custom_header").get<bool>());
            sync_done = true;
        });
    }

    // 3. Binary GET /get_tiles (verifies embedded null bytes survive intact)
    {
        HttpRequest req;
        req.method = "GET";
        req.url = server.url("/get_tiles");
        client.send(std::move(req), [&](HttpResponse resp) {
            EXPECT_EQ(std::this_thread::get_id(), main_thread);
            EXPECT_TRUE(resp.ok()) << resp.error;
            ASSERT_EQ(resp.body.size(), 512U);
            for (usize i = 0; i < resp.body.size(); ++i) {
                EXPECT_EQ(resp.body[i], static_cast<u8>(i & 0xFF));
            }
            tiles_done = true;
        });
    }

    // Wait slightly before first poll to verify callbacks do NOT fire off the main thread before poll().
    std::this_thread::sleep_for(50ms);
    EXPECT_FALSE(login_done);
    EXPECT_FALSE(sync_done);
    EXPECT_FALSE(tiles_done);

    ASSERT_TRUE(pumpUntil(client, [&]() { return login_done && sync_done && tiles_done; }));
    EXPECT_EQ(login_cb_thread, main_thread);
    EXPECT_EQ(client.pendingCount(), 0U);
}

TEST(HttpClientTest, SupportsConcurrentInFlightRequests) {
    LocalHttpServer server;
    HttpClient client;
    constexpr int kCount = 12;
    std::vector<bool> received(kCount, false);
    int completed = 0;

    for (int i = 0; i < kCount; ++i) {
        HttpRequest req;
        req.url = server.url("/echo_id?n=" + std::to_string(i));
        client.send(std::move(req), [&, i](HttpResponse resp) {
            EXPECT_TRUE(resp.ok()) << resp.error;
            EXPECT_EQ(resp.bodyString(), std::to_string(i));
            received[static_cast<usize>(i)] = true;
            ++completed;
        });
    }

    ASSERT_TRUE(pumpUntil(client, [&]() { return completed == kCount; }));
    for (int i = 0; i < kCount; ++i) {
        EXPECT_TRUE(received[static_cast<usize>(i)]);
    }
}

TEST(HttpClientTest, CancelPreventsCallbackFromFiring) {
    LocalHttpServer server;
    HttpClient client;

    bool slow_fired = false;
    bool fast_done = false;

    HttpRequest slow;
    slow.url = server.url("/slow?ms=600");
    const RequestId slow_id = client.send(std::move(slow), [&](HttpResponse) { slow_fired = true; });

    HttpRequest fast;
    fast.url = server.url("/ping");
    client.send(std::move(fast), [&](HttpResponse resp) {
        EXPECT_TRUE(resp.ok());
        EXPECT_EQ(resp.bodyString(), "pong");
        fast_done = true;
    });

    client.cancel(slow_id);

    ASSERT_TRUE(pumpUntil(client, [&]() { return fast_done; }));
    std::this_thread::sleep_for(150ms);
    client.poll();
    EXPECT_FALSE(slow_fired);
}

TEST(HttpClientTest, TimeoutReportsTransportError) {
    LocalHttpServer server;
    HttpClient client;

    bool done = false;
    HttpResponse result;
    HttpRequest req;
    req.url = server.url("/slow?ms=1200");
    req.timeout_s = 0.15F;
    client.send(std::move(req), [&](HttpResponse resp) {
        result = std::move(resp);
        done = true;
    });

    ASSERT_TRUE(pumpUntil(client, [&]() { return done; }, 4000ms));
    EXPECT_FALSE(result.ok());
    EXPECT_FALSE(result.error.empty());
}

TEST(HttpClientTest, Non2xxStatusReturnsBodyWithoutTransportError) {
    LocalHttpServer server;
    HttpClient client;

    bool done = false;
    HttpResponse result;
    HttpRequest req;
    req.url = server.url("/does_not_exist");
    client.send(std::move(req), [&](HttpResponse resp) {
        result = std::move(resp);
        done = true;
    });

    ASSERT_TRUE(pumpUntil(client, [&]() { return done; }));
    EXPECT_TRUE(result.error.empty());
    EXPECT_EQ(result.status_code, 404);
    EXPECT_FALSE(result.ok());
    EXPECT_EQ(result.bodyString(), "missing:/does_not_exist");
}

TEST(HttpClientTest, InvalidUrlReportsErrorThroughPollWithoutBlocking) {
    HttpClient client;
    bool done = false;
    HttpResponse result;

    HttpRequest req;
    req.url = "bad-url-without-scheme";
    client.send(std::move(req), [&](HttpResponse resp) {
        result = std::move(resp);
        done = true;
    });

    EXPECT_FALSE(done); // Still delivered only via poll()
    EXPECT_EQ(client.poll(), 1U);
    EXPECT_TRUE(done);
    EXPECT_FALSE(result.error.empty());
}

} // namespace
} // namespace vernon::net
