#ifndef VERNON_NETWORK_HTTP_BACKEND_H
#define VERNON_NETWORK_HTTP_BACKEND_H

#include "network/http_client.h"

#include <atomic>
#include <functional>
#include <mutex>

namespace vernon::net::detail {

/// Thread-safe cancellation token shared between `HttpClient` and a single backend request.
/// Calling `cancel()` invokes any registered abort callback at most once, even if `setAbort()` is called
/// concurrently with or after `cancel()`.
class CancelToken {
public:
    bool isCancelled() const { return cancelled_.load(std::memory_order_acquire); }

    void setAbort(std::function<void()> abort_fn) {
        std::function<void()> immediate;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (cancelled_.load(std::memory_order_relaxed)) {
                immediate = std::move(abort_fn);
            } else {
                abort_fn_ = std::move(abort_fn);
            }
        }
        if (immediate) {
            immediate();
        }
    }

    void clearAbort() {
        std::lock_guard<std::mutex> lock(mutex_);
        abort_fn_ = nullptr;
    }

    void cancel() {
        std::function<void()> to_run;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cancelled_.store(true, std::memory_order_release);
            to_run = std::move(abort_fn_);
        }
        if (to_run) {
            to_run();
        }
    }

private:
    mutable std::mutex mutex_;
    std::atomic<bool> cancelled_{false};
    std::function<void()> abort_fn_;
};

#if defined(__APPLE__) || defined(__EMSCRIPTEN__)
/// Asynchronous native backends (NSURLSession on Apple, emscripten_fetch on WASM) call `deliver` when done.
void startAsyncHttpRequest(const HttpRequest &request, const ParsedUrl &parsed, std::shared_ptr<CancelToken> cancel,
                           std::function<void(HttpResponse)> deliver);
#else
/// Blocking transport executed on `HttpClient`'s background worker pool (WinHTTP on Windows, POSIX on Linux).
HttpResponse executeHttpRequest(const HttpRequest &request, const ParsedUrl &parsed,
                                const std::shared_ptr<CancelToken> &cancel);
#endif

} // namespace vernon::net::detail

#endif
