#include "network/http_backend.h"

#ifdef __EMSCRIPTEN__

#include <emscripten/fetch.h>

#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace vernon::net::detail {
namespace {

struct WasmFetchContext {
    std::shared_ptr<CancelToken> cancel;
    std::function<void(HttpResponse)> deliver;
    std::vector<u8> request_body;
    std::vector<std::string> header_storage;
    std::vector<const char *> header_ptrs;
};

void parseResponseHeaders(emscripten_fetch_t *fetch, std::vector<std::pair<std::string, std::string>> &out) {
    const usize header_len = emscripten_fetch_get_response_headers_length(fetch);
    if (header_len == 0) {
        return;
    }
    std::string raw(header_len + 1, '\0');
    emscripten_fetch_get_response_headers(fetch, raw.data(), raw.size());
    usize pos = 0;
    while (pos < raw.size()) {
        usize end = raw.find('\n', pos);
        if (end == std::string::npos) {
            end = raw.size();
        }
        std::string_view line(raw.data() + pos, end - pos);
        pos = end + 1;
        if (!line.empty() && line.back() == '\r') {
            line.remove_suffix(1);
        }
        const usize colon = line.find(':');
        if (colon == std::string_view::npos) {
            continue;
        }
        std::string_view name = line.substr(0, colon);
        std::string_view value = line.substr(colon + 1);
        while (!value.empty() && (value.front() == ' ' || value.front() == '\t')) {
            value.remove_prefix(1);
        }
        out.emplace_back(std::string(name), std::string(value));
    }
}

void onFetchSuccess(emscripten_fetch_t *fetch) {
    auto *ctx = static_cast<WasmFetchContext *>(fetch->userData);
    ctx->cancel->clearAbort();
    HttpResponse response;
    response.status_code = static_cast<i32>(fetch->status);
    parseResponseHeaders(fetch, response.headers);
    if (fetch->data != nullptr && fetch->numBytes > 0) {
        response.body.resize(static_cast<usize>(fetch->numBytes));
        std::memcpy(response.body.data(), fetch->data, static_cast<usize>(fetch->numBytes));
    }
    auto deliver = std::move(ctx->deliver);
    delete ctx;
    emscripten_fetch_close(fetch);
    if (deliver) {
        deliver(std::move(response));
    }
}

void onFetchError(emscripten_fetch_t *fetch) {
    auto *ctx = static_cast<WasmFetchContext *>(fetch->userData);
    ctx->cancel->clearAbort();
    HttpResponse response;
    response.status_code = static_cast<i32>(fetch->status);
    if (fetch->status == 0) {
        response.error = ctx->cancel->isCancelled() ? "request cancelled" : "emscripten fetch failed";
    } else if (fetch->data != nullptr && fetch->numBytes > 0) {
        response.body.resize(static_cast<usize>(fetch->numBytes));
        std::memcpy(response.body.data(), fetch->data, static_cast<usize>(fetch->numBytes));
    }
    auto deliver = std::move(ctx->deliver);
    delete ctx;
    emscripten_fetch_close(fetch);
    if (deliver) {
        deliver(std::move(response));
    }
}

} // namespace

void startAsyncHttpRequest(const HttpRequest &request, const ParsedUrl &, std::shared_ptr<CancelToken> cancel,
                           std::function<void(HttpResponse)> deliver) {
    if (cancel->isCancelled()) {
        HttpResponse response;
        response.error = "request cancelled";
        deliver(std::move(response));
        return;
    }

    auto *ctx = new WasmFetchContext();
    ctx->cancel = std::move(cancel);
    ctx->deliver = std::move(deliver);
    ctx->request_body = request.body;

    emscripten_fetch_attr_t attr;
    emscripten_fetch_attr_init(&attr);
    std::strncpy(attr.requestMethod, request.method.c_str(), sizeof(attr.requestMethod) - 1);
    attr.attributes = EMSCRIPTEN_FETCH_LOAD_TO_MEMORY;
    attr.onsuccess = &onFetchSuccess;
    attr.onerror = &onFetchError;
    attr.userData = ctx;
    if (request.timeout_s > 0.0F) {
        attr.timeoutMSecs = static_cast<unsigned long>(request.timeout_s * 1000.0F);
    }

    if (!request.headers.empty()) {
        ctx->header_storage.reserve(request.headers.size() * 2);
        for (const auto &[k, v] : request.headers) {
            ctx->header_storage.push_back(k);
            ctx->header_storage.push_back(v);
        }
        ctx->header_ptrs.reserve(ctx->header_storage.size() + 1);
        for (const std::string &s : ctx->header_storage) {
            ctx->header_ptrs.push_back(s.c_str());
        }
        ctx->header_ptrs.push_back(nullptr);
        attr.requestHeaders = ctx->header_ptrs.data();
    }

    if (!ctx->request_body.empty()) {
        attr.requestData = reinterpret_cast<const char *>(ctx->request_body.data());
        attr.requestDataSize = ctx->request_body.size();
    }

    emscripten_fetch(&attr, request.url.c_str());
}

} // namespace vernon::net::detail

#endif
