#ifndef VERNON_NETWORK_HTTP_CLIENT_H
#define VERNON_NETWORK_HTTP_CLIENT_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace vernon::net {

struct ParsedUrl {
    std::string scheme;
    std::string host;
    u16 port{80};
    std::string target; // path + optional ?query, always starts with '/'
    bool secure{false};
};

Result<ParsedUrl, std::string> parseUrl(std::string_view url);

struct HttpRequest {
    std::string method{"GET"};
    std::string url;
    std::vector<std::pair<std::string, std::string>> headers;
    std::vector<u8> body;
    f32 timeout_s{30.0F};
};

struct HttpResponse {
    i32 status_code{0};
    std::vector<std::pair<std::string, std::string>> headers;
    std::vector<u8> body;
    std::string error; // empty on transport success

    bool ok() const { return error.empty() && status_code >= 200 && status_code < 300; }
    std::string bodyString() const { return std::string(body.begin(), body.end()); }
};

using RequestId = u64;
using HttpCallback = std::function<void(HttpResponse)>;

/// Non-blocking HTTP client modeled on UE's FHttpModule.
/// - `send()` never blocks the caller's thread; network I/O runs asynchronously.
/// - Callbacks execute strictly inside `poll()` on the caller's (main) thread.
/// - `cancel(id)` / `cancelAll()` / `~HttpClient()` guarantee cancelled callbacks never fire afterward.
class HttpClient {
public:
    HttpClient();
    ~HttpClient();

    HttpClient(const HttpClient &) = delete;
    HttpClient &operator=(const HttpClient &) = delete;

    RequestId send(HttpRequest request, HttpCallback on_complete);
    void cancel(RequestId id);
    void cancelAll();

    /// Dispatches completed callbacks on the caller's (main) thread.
    /// Returns the number of callbacks invoked.
    usize poll();

    /// Number of requests currently queued, in flight, or awaiting `poll()`.
    usize pendingCount() const;

private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
};

} // namespace vernon::net

#endif
