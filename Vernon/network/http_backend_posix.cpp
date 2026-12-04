#include "network/http_backend.h"

#if !defined(_WIN32) && !defined(__APPLE__) && !defined(__EMSCRIPTEN__)

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <mutex>
#include <string>
#include <vector>

namespace vernon::net::detail {
namespace {

using Clock = std::chrono::steady_clock;

std::string toLowerAscii(std::string_view text) {
    std::string out(text);
    for (char &ch : out) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return out;
}

struct SocketGuard {
    std::mutex mutex;
    int fd{-1};

    void set(int sock) {
        std::lock_guard<std::mutex> lock(mutex);
        fd = sock;
    }

    void closeSocket() {
        int to_close = -1;
        {
            std::lock_guard<std::mutex> lock(mutex);
            to_close = fd;
            fd = -1;
        }
        if (to_close >= 0) {
            ::shutdown(to_close, SHUT_RDWR);
            ::close(to_close);
        }
    }

    ~SocketGuard() { closeSocket(); }
};

int remainingMs(Clock::time_point deadline) {
    const auto now = Clock::now();
    if (now >= deadline) {
        return 0;
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
    return static_cast<int>(std::min<long long>(ms, 1000000));
}

bool waitReady(int fd, short events, Clock::time_point deadline, const std::shared_ptr<CancelToken> &cancel,
               std::string &error) {
    while (!cancel->isCancelled()) {
        const int rem = remainingMs(deadline);
        if (rem <= 0) {
            error = "request timed out";
            return false;
        }
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = events;
        const int slice = std::min(rem, 100);
        const int rc = ::poll(&pfd, 1, slice);
        if (rc > 0) {
            return true;
        }
        if (rc < 0 && errno != EINTR) {
            error = std::string("poll failed: ") + std::strerror(errno);
            return false;
        }
    }
    error = "request cancelled";
    return false;
}

bool decodeChunkedBody(std::string_view raw, std::vector<u8> &out) {
    usize pos = 0;
    while (pos < raw.size()) {
        const usize line_end = raw.find("\r\n", pos);
        if (line_end == std::string_view::npos) {
            return false;
        }
        std::string_view size_str = raw.substr(pos, line_end - pos);
        const usize semi = size_str.find(';');
        if (semi != std::string_view::npos) {
            size_str = size_str.substr(0, semi);
        }
        usize chunk_size = 0;
        const auto [ptr, ec] = std::from_chars(size_str.data(), size_str.data() + size_str.size(), chunk_size, 16);
        if (ec != std::errc()) {
            return false;
        }
        pos = line_end + 2;
        if (chunk_size == 0) {
            return true;
        }
        if (pos + chunk_size + 2 > raw.size()) {
            return false;
        }
        out.insert(out.end(), raw.begin() + static_cast<isize>(pos),
                   raw.begin() + static_cast<isize>(pos + chunk_size));
        pos += chunk_size + 2;
    }
    return false;
}

} // namespace

HttpResponse executeHttpRequest(const HttpRequest &request, const ParsedUrl &parsed,
                                const std::shared_ptr<CancelToken> &cancel) {
    HttpResponse response;
    if (parsed.secure) {
        response.error = "HTTPS is not yet enabled on the POSIX socket backend (build with TLS backend)";
        return response;
    }
    if (cancel->isCancelled()) {
        response.error = "request cancelled";
        return response;
    }

    const f32 timeout_s = request.timeout_s > 0.0F ? request.timeout_s : 30.0F;
    const auto deadline = Clock::now() + std::chrono::milliseconds(std::max(1, static_cast<int>(timeout_s * 1000.0F)));

    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *res = nullptr;
    const std::string port_str = std::to_string(parsed.port);
    if (const int rc = ::getaddrinfo(parsed.host.c_str(), port_str.c_str(), &hints, &res); rc != 0) {
        response.error = std::string("DNS resolution failed: ") + ::gai_strerror(rc);
        return response;
    }

    auto guard = std::make_shared<SocketGuard>();
    cancel->setAbort([guard]() { guard->closeSocket(); });

    int sock = -1;
    std::string connect_err = "unable to connect";
    for (addrinfo *it = res; it != nullptr; it = it->ai_next) {
        if (cancel->isCancelled()) {
            connect_err = "request cancelled";
            break;
        }
        sock = ::socket(it->ai_family, it->ai_socktype, it->ai_protocol);
        if (sock < 0) {
            continue;
        }
        const int flags = ::fcntl(sock, F_GETFL, 0);
        ::fcntl(sock, F_SETFL, flags | O_NONBLOCK);
        guard->set(sock);

        const int rc = ::connect(sock, it->ai_addr, it->ai_addrlen);
        if (rc == 0) {
            break;
        }
        if (errno == EINPROGRESS) {
            if (waitReady(sock, POLLOUT, deadline, cancel, connect_err)) {
                int so_err = 0;
                socklen_t len = sizeof(so_err);
                if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &len) == 0 && so_err == 0) {
                    break;
                }
                connect_err = std::string("connect failed: ") + std::strerror(so_err);
            }
        } else {
            connect_err = std::string("connect failed: ") + std::strerror(errno);
        }
        guard->closeSocket();
        sock = -1;
    }
    ::freeaddrinfo(res);

    if (sock < 0) {
        response.error = connect_err;
        cancel->clearAbort();
        return response;
    }

    bool has_host = false;
    bool has_content_length = false;
    bool has_connection = false;
    for (const auto &[k, v] : request.headers) {
        const std::string lower = toLowerAscii(k);
        if (lower == "host") {
            has_host = true;
        } else if (lower == "content-length") {
            has_content_length = true;
        } else if (lower == "connection") {
            has_connection = true;
        }
    }

    std::string wire = request.method + " " + parsed.target + " HTTP/1.1\r\n";
    if (!has_host) {
        wire += "Host: " + parsed.host;
        if (parsed.port != 80) {
            wire += ":" + port_str;
        }
        wire += "\r\n";
    }
    for (const auto &[k, v] : request.headers) {
        wire += k + ": " + v + "\r\n";
    }
    if (!has_content_length && (!request.body.empty() || request.method == "POST" || request.method == "PUT")) {
        wire += "Content-Length: " + std::to_string(request.body.size()) + "\r\n";
    }
    if (!has_connection) {
        wire += "Connection: close\r\n";
    }
    wire += "\r\n";

    std::vector<u8> send_buf(wire.begin(), wire.end());
    send_buf.insert(send_buf.end(), request.body.begin(), request.body.end());

    usize sent = 0;
    while (sent < send_buf.size()) {
        if (!waitReady(sock, POLLOUT, deadline, cancel, response.error)) {
            cancel->clearAbort();
            return response;
        }
        const ssize_t n = ::send(sock, send_buf.data() + sent, send_buf.size() - sent, MSG_NOSIGNAL);
        if (n > 0) {
            sent += static_cast<usize>(n);
        } else if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
            continue;
        } else {
            response.error =
                cancel->isCancelled() ? "request cancelled" : std::string("send failed: ") + std::strerror(errno);
            cancel->clearAbort();
            return response;
        }
    }

    std::string raw_response;
    char buf[8192];
    for (;;) {
        if (!waitReady(sock, POLLIN, deadline, cancel, response.error)) {
            cancel->clearAbort();
            return response;
        }
        const ssize_t n = ::recv(sock, buf, sizeof(buf), 0);
        if (n > 0) {
            raw_response.append(buf, static_cast<usize>(n));
        } else if (n == 0) {
            break;
        } else if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            continue;
        } else {
            response.error =
                cancel->isCancelled() ? "request cancelled" : std::string("recv failed: ") + std::strerror(errno);
            cancel->clearAbort();
            return response;
        }
    }

    cancel->clearAbort();

    const usize header_end = raw_response.find("\r\n\r\n");
    if (header_end == std::string::npos) {
        response.error = "malformed HTTP response (missing header terminator)";
        return response;
    }

    const std::string_view header_block(raw_response.data(), header_end);
    const std::string_view body_view(raw_response.data() + header_end + 4, raw_response.size() - header_end - 4);

    const usize first_line_end = header_block.find("\r\n");
    const std::string_view status_line =
        first_line_end == std::string_view::npos ? header_block : header_block.substr(0, first_line_end);
    const usize sp1 = status_line.find(' ');
    if (sp1 == std::string_view::npos) {
        response.error = "malformed HTTP status line";
        return response;
    }
    const usize sp2 = status_line.find(' ', sp1 + 1);
    const std::string_view code_str =
        sp2 == std::string_view::npos ? status_line.substr(sp1 + 1) : status_line.substr(sp1 + 1, sp2 - sp1 - 1);
    i32 code = 0;
    const auto [ptr, ec] = std::from_chars(code_str.data(), code_str.data() + code_str.size(), code);
    if (ec != std::errc() || ptr != code_str.data() + code_str.size()) {
        response.error = "invalid HTTP status code";
        return response;
    }
    response.status_code = code;

    bool chunked = false;
    if (first_line_end != std::string_view::npos) {
        usize pos = first_line_end + 2;
        while (pos < header_block.size()) {
            usize end = header_block.find("\r\n", pos);
            if (end == std::string_view::npos) {
                end = header_block.size();
            }
            const std::string_view line = header_block.substr(pos, end - pos);
            pos = end + 2;
            const usize colon = line.find(':');
            if (colon == std::string_view::npos) {
                continue;
            }
            std::string_view name = line.substr(0, colon);
            std::string_view value = line.substr(colon + 1);
            while (!value.empty() && (value.front() == ' ' || value.front() == '\t')) {
                value.remove_prefix(1);
            }
            if (toLowerAscii(name) == "transfer-encoding" && toLowerAscii(value).find("chunked") != std::string::npos) {
                chunked = true;
            }
            response.headers.emplace_back(std::string(name), std::string(value));
        }
    }

    if (chunked) {
        if (!decodeChunkedBody(body_view, response.body)) {
            response.error = "malformed chunked HTTP body";
        }
    } else {
        response.body.assign(body_view.begin(), body_view.end());
    }
    return response;
}

} // namespace vernon::net::detail

#endif
