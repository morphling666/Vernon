#include "network/http_client.h"

#include "network/http_backend.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace vernon::net {
namespace {

constexpr usize kDefaultWorkerCount = 4;

std::string toLowerAscii(std::string_view text) {
    std::string out(text);
    for (char &ch : out) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return out;
}

} // namespace

Result<ParsedUrl, std::string> parseUrl(std::string_view url) {
    const usize scheme_sep = url.find("://");
    if (scheme_sep == std::string_view::npos || scheme_sep == 0) {
        return Err(std::string("URL missing scheme (expected http:// or https://)"));
    }

    ParsedUrl parsed;
    parsed.scheme = toLowerAscii(url.substr(0, scheme_sep));
    if (parsed.scheme == "http") {
        parsed.secure = false;
        parsed.port = 80;
    } else if (parsed.scheme == "https") {
        parsed.secure = true;
        parsed.port = 443;
    } else {
        return Err("unsupported URL scheme: " + parsed.scheme);
    }

    std::string_view rest = url.substr(scheme_sep + 3);
    // Drop optional #fragment (never sent over HTTP).
    const usize hash_pos = rest.find('#');
    if (hash_pos != std::string_view::npos) {
        rest = rest.substr(0, hash_pos);
    }

    const usize path_pos = rest.find_first_of("/?");
    const std::string_view authority = path_pos == std::string_view::npos ? rest : rest.substr(0, path_pos);
    if (authority.empty()) {
        return Err(std::string("URL missing host"));
    }

    if (path_pos == std::string_view::npos) {
        parsed.target = "/";
    } else if (rest[path_pos] == '?') {
        parsed.target = "/";
        parsed.target.append(rest.substr(path_pos));
    } else {
        parsed.target = std::string(rest.substr(path_pos));
    }

    std::string_view host_part;
    std::string_view port_part;
    if (authority.front() == '[') {
        const usize close_bracket = authority.find(']');
        if (close_bracket == std::string_view::npos || close_bracket == 1) {
            return Err(std::string("malformed IPv6 host in URL"));
        }
        host_part = authority.substr(1, close_bracket - 1);
        if (close_bracket + 1 < authority.size()) {
            if (authority[close_bracket + 1] != ':') {
                return Err(std::string("unexpected characters after IPv6 host"));
            }
            port_part = authority.substr(close_bracket + 2);
        }
    } else {
        const usize colon = authority.rfind(':');
        if (colon != std::string_view::npos) {
            host_part = authority.substr(0, colon);
            port_part = authority.substr(colon + 1);
        } else {
            host_part = authority;
        }
    }

    if (host_part.empty()) {
        return Err(std::string("URL host is empty"));
    }
    parsed.host = std::string(host_part);

    if (!port_part.empty()) {
        u32 port_value = 0;
        const auto [ptr, ec] = std::from_chars(port_part.data(), port_part.data() + port_part.size(), port_value);
        if (ec != std::errc() || ptr != port_part.data() + port_part.size() || port_value == 0 || port_value > 65535) {
            return Err("invalid port in URL: " + std::string(port_part));
        }
        parsed.port = static_cast<u16>(port_value);
    }

    return Ok(std::move(parsed));
}

struct HttpClient::Impl : std::enable_shared_from_this<HttpClient::Impl> {
    struct Entry {
        RequestId id{0};
        HttpCallback callback;
        std::shared_ptr<detail::CancelToken> cancel;
    };

    struct QueuedTask {
        RequestId id{0};
        HttpRequest request;
        ParsedUrl parsed;
        std::shared_ptr<detail::CancelToken> cancel;
    };

    struct CompletedItem {
        RequestId id{0};
        HttpCallback callback;
        HttpResponse response;
    };

    mutable std::mutex mutex;
    std::condition_variable cv;
    bool shutting_down{false};
    RequestId next_id{1};

    std::unordered_map<RequestId, Entry> active;
    std::deque<CompletedItem> completed;
    // Tracks cancellations that happen while `poll()` is iterating a drained batch so a callback cancelling a sibling
    // request in the same batch prevents that sibling from firing.
    std::unordered_set<RequestId> cancelled_in_poll;
    bool polling{false};

#if !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
    std::deque<QueuedTask> queue;
    std::vector<std::thread> workers;

    void ensureWorkersLocked() {
        if (!workers.empty() || shutting_down) {
            return;
        }
        workers.reserve(kDefaultWorkerCount);
        for (usize i = 0; i < kDefaultWorkerCount; ++i) {
            workers.emplace_back([self = shared_from_this()]() { self->workerLoop(); });
        }
    }

    void workerLoop() {
        for (;;) {
            QueuedTask task;
            {
                std::unique_lock<std::mutex> lock(mutex);
                cv.wait(lock, [&]() { return shutting_down || !queue.empty(); });
                if (shutting_down && queue.empty()) {
                    return;
                }
                task = std::move(queue.front());
                queue.pop_front();
                if (task.cancel->isCancelled()) {
                    active.erase(task.id);
                    continue;
                }
            }

            HttpResponse response = detail::executeHttpRequest(task.request, task.parsed, task.cancel);
            complete(task.id, std::move(response));
        }
    }
#endif

    void complete(RequestId id, HttpResponse response) {
        std::lock_guard<std::mutex> lock(mutex);
        auto it = active.find(id);
        if (it == active.end()) {
            return;
        }
        Entry entry = std::move(it->second);
        active.erase(it);
        if (shutting_down || entry.cancel->isCancelled()) {
            return;
        }
        completed.push_back(CompletedItem{id, std::move(entry.callback), std::move(response)});
    }

    void shutdown() {
        std::vector<std::shared_ptr<detail::CancelToken>> tokens;
#if !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
        std::vector<std::thread> to_join;
#endif
        {
            std::lock_guard<std::mutex> lock(mutex);
            shutting_down = true;
            for (auto &[id, entry] : active) {
                tokens.push_back(entry.cancel);
            }
            active.clear();
            completed.clear();
#if !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
            queue.clear();
            to_join.swap(workers);
#endif
        }
        for (const auto &token : tokens) {
            token->cancel();
        }
        cv.notify_all();
#if !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
        for (std::thread &worker : to_join) {
            if (worker.joinable()) {
                worker.join();
            }
        }
#endif
    }
};

HttpClient::HttpClient() : impl_(std::make_shared<Impl>()) {}

HttpClient::~HttpClient() {
    if (impl_) {
        impl_->shutdown();
    }
}

RequestId HttpClient::send(HttpRequest request, HttpCallback on_complete) {
    auto token = std::make_shared<detail::CancelToken>();
    auto parsed = parseUrl(request.url);
    if (request.method.empty()) {
        request.method = "GET";
    }

    RequestId id = 0;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        id = impl_->next_id++;
        if (impl_->shutting_down) {
            return id;
        }
        if (!parsed) {
            HttpResponse response;
            response.error = std::move(parsed).unwrap_err();
            impl_->completed.push_back(Impl::CompletedItem{id, std::move(on_complete), std::move(response)});
            return id;
        }

        impl_->active.emplace(id, Impl::Entry{id, std::move(on_complete), token});

#if !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
        impl_->ensureWorkersLocked();
        impl_->queue.push_back(Impl::QueuedTask{id, std::move(request), std::move(parsed).unwrap(), token});
#endif
    }

#if defined(__APPLE__) || defined(__EMSCRIPTEN__)
    std::weak_ptr<Impl> weak_impl = impl_;
    detail::startAsyncHttpRequest(request, parsed.unwrap(), token, [weak_impl, id](HttpResponse response) {
        if (auto locked = weak_impl.lock()) {
            locked->complete(id, std::move(response));
        }
    });
#else
    impl_->cv.notify_one();
#endif
    return id;
}

void HttpClient::cancel(RequestId id) {
    std::shared_ptr<detail::CancelToken> token;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->polling) {
            impl_->cancelled_in_poll.insert(id);
        }
        if (auto it = impl_->active.find(id); it != impl_->active.end()) {
            token = it->second.cancel;
            impl_->active.erase(it);
        }
        impl_->completed.erase(std::remove_if(impl_->completed.begin(), impl_->completed.end(),
                                              [id](const Impl::CompletedItem &item) { return item.id == id; }),
                               impl_->completed.end());
    }
    if (token) {
        token->cancel();
    }
}

void HttpClient::cancelAll() {
    std::vector<std::shared_ptr<detail::CancelToken>> tokens;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (impl_->polling) {
            for (const auto &item : impl_->completed) {
                impl_->cancelled_in_poll.insert(item.id);
            }
            for (const auto &[id, entry] : impl_->active) {
                impl_->cancelled_in_poll.insert(id);
            }
            impl_->cancelled_in_poll.insert(0); // sentinel meaning "cancel remaining batch"
        }
        for (auto &[id, entry] : impl_->active) {
            tokens.push_back(entry.cancel);
        }
        impl_->active.clear();
        impl_->completed.clear();
#if !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
        impl_->queue.clear();
#endif
    }
    for (const auto &token : tokens) {
        token->cancel();
    }
}

usize HttpClient::poll() {
    std::deque<Impl::CompletedItem> batch;
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        batch.swap(impl_->completed);
        if (batch.empty()) {
            return 0;
        }
        impl_->polling = true;
        impl_->cancelled_in_poll.clear();
    }

    usize dispatched = 0;
    for (auto &item : batch) {
        bool skip = false;
        {
            std::lock_guard<std::mutex> lock(impl_->mutex);
            skip = impl_->shutting_down || impl_->cancelled_in_poll.count(0) > 0 ||
                   impl_->cancelled_in_poll.count(item.id) > 0;
        }
        if (skip) {
            continue;
        }
        if (item.callback) {
            item.callback(std::move(item.response));
        }
        ++dispatched;
    }

    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->polling = false;
        impl_->cancelled_in_poll.clear();
    }
    return dispatched;
}

usize HttpClient::pendingCount() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->active.size() + impl_->completed.size();
}

} // namespace vernon::net
