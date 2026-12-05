#include "network/http_backend.h"

#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winhttp.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace vernon::net::detail {
namespace {

std::wstring utf8ToWide(std::string_view input) {
    if (input.empty()) {
        return {};
    }
    const int needed = MultiByteToWideChar(CP_UTF8, 0, input.data(), static_cast<int>(input.size()), nullptr, 0);
    if (needed <= 0) {
        return {};
    }
    std::wstring out(static_cast<usize>(needed), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, input.data(), static_cast<int>(input.size()), out.data(), needed);
    return out;
}

std::string wideToUtf8(std::wstring_view input) {
    if (input.empty()) {
        return {};
    }
    const int needed =
        WideCharToMultiByte(CP_UTF8, 0, input.data(), static_cast<int>(input.size()), nullptr, 0, nullptr, nullptr);
    if (needed <= 0) {
        return {};
    }
    std::string out(static_cast<usize>(needed), '\0');
    WideCharToMultiByte(CP_UTF8, 0, input.data(), static_cast<int>(input.size()), out.data(), needed, nullptr, nullptr);
    return out;
}

std::string formatWinError(const char *stage, DWORD code) {
    return std::string(stage) + " failed (WinHTTP error " + std::to_string(static_cast<unsigned long>(code)) + ")";
}

struct HandleGuard {
    std::mutex mutex;
    HINTERNET request{nullptr};
    HINTERNET connect{nullptr};
    HINTERNET session{nullptr};
    std::atomic<bool> timed_out{false};

    void closeAll() {
        HINTERNET req = nullptr;
        HINTERNET conn = nullptr;
        HINTERNET sess = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex);
            req = request;
            conn = connect;
            sess = session;
            request = nullptr;
            connect = nullptr;
            session = nullptr;
        }
        if (req != nullptr) {
            WinHttpCloseHandle(req);
        }
        if (conn != nullptr) {
            WinHttpCloseHandle(conn);
        }
        if (sess != nullptr) {
            WinHttpCloseHandle(sess);
        }
    }

    ~HandleGuard() { closeAll(); }
};

class DeadlineTimer {
public:
    DeadlineTimer(HandleGuard *handles, int timeout_ms) {
        if (timeout_ms <= 0 || handles == nullptr) {
            return;
        }
        timer_ = CreateThreadpoolTimer(&DeadlineTimer::onTimeout, handles, nullptr);
        if (timer_ == nullptr) {
            return;
        }
        const LONGLONG relative_100ns = -static_cast<LONGLONG>(timeout_ms) * 10000LL;
        FILETIME due{};
        due.dwLowDateTime = static_cast<DWORD>(relative_100ns & 0xFFFFFFFFLL);
        due.dwHighDateTime = static_cast<DWORD>((relative_100ns >> 32) & 0xFFFFFFFFLL);
        SetThreadpoolTimer(timer_, &due, 0, 0);
    }

    ~DeadlineTimer() { disarm(); }

    void disarm() {
        if (timer_ != nullptr) {
            SetThreadpoolTimer(timer_, nullptr, 0, 0);
            WaitForThreadpoolTimerCallbacks(timer_, TRUE);
            CloseThreadpoolTimer(timer_);
            timer_ = nullptr;
        }
    }

private:
    static VOID CALLBACK onTimeout(PTP_CALLBACK_INSTANCE, PVOID context, PTP_TIMER) {
        auto *handles = static_cast<HandleGuard *>(context);
        handles->timed_out.store(true, std::memory_order_release);
        handles->closeAll();
    }

    PTP_TIMER timer_{nullptr};
};

void parseRawHeaders(const std::wstring &raw, std::vector<std::pair<std::string, std::string>> &out) {
    usize pos = 0;
    bool first_line = true;
    while (pos < raw.size()) {
        usize end = raw.find(L"\r\n", pos);
        if (end == std::wstring::npos) {
            end = raw.size();
        }
        const std::wstring_view line(raw.data() + pos, end - pos);
        pos = end + 2;
        if (first_line) {
            first_line = false;
            continue;
        }
        if (line.empty()) {
            continue;
        }
        const usize colon = line.find(L':');
        if (colon == std::wstring_view::npos) {
            continue;
        }
        std::wstring_view name = line.substr(0, colon);
        std::wstring_view value = line.substr(colon + 1);
        while (!value.empty() && (value.front() == L' ' || value.front() == L'\t')) {
            value.remove_prefix(1);
        }
        out.emplace_back(wideToUtf8(name), wideToUtf8(value));
    }
}

} // namespace

HttpResponse executeHttpRequest(const HttpRequest &request, const ParsedUrl &parsed,
                                const std::shared_ptr<CancelToken> &cancel) {
    HttpResponse response;
    if (cancel->isCancelled()) {
        response.error = "request cancelled";
        return response;
    }

    auto handles = std::make_shared<HandleGuard>();
    cancel->setAbort([handles]() { handles->closeAll(); });

    const auto cleanup_abort = [&]() { cancel->clearAbort(); };
    const auto fail_stage = [&](const char *stage) -> std::string {
        if (cancel->isCancelled()) {
            return "request cancelled";
        }
        if (handles->timed_out.load(std::memory_order_acquire)) {
            return "request timed out";
        }
        return formatWinError(stage, GetLastError());
    };

    const int timeout_ms =
        request.timeout_s > 0.0F
            ? std::max(1, static_cast<int>(std::min<f64>(static_cast<f64>(request.timeout_s) * 1000.0,
                                                         static_cast<f64>(std::numeric_limits<int>::max()))))
            : 0;

    // WinHTTP's synchronous receive timeout has coarse granularity (~1-2s on Windows) and is
    // per-phase rather than total-request. Arm an OS threadpool deadline timer so sub-second
    // and total-request timeouts abort promptly via WinHttpCloseHandle.
    DeadlineTimer deadline(handles.get(), timeout_ms);

    HINTERNET session = WinHttpOpen(L"VernonNetwork/1.0", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME,
                                    WINHTTP_NO_PROXY_BYPASS, 0);
    if (session == nullptr) {
        response.error = fail_stage("WinHttpOpen");
        cleanup_abort();
        return response;
    }
    {
        std::lock_guard<std::mutex> lock(handles->mutex);
        handles->session = session;
    }

    WinHttpSetTimeouts(session, timeout_ms, timeout_ms, timeout_ms, timeout_ms);

    const std::wstring host_w = utf8ToWide(parsed.host);
    HINTERNET connect = WinHttpConnect(session, host_w.c_str(), static_cast<INTERNET_PORT>(parsed.port), 0);
    if (connect == nullptr) {
        response.error = fail_stage("WinHttpConnect");
        cleanup_abort();
        return response;
    }
    {
        std::lock_guard<std::mutex> lock(handles->mutex);
        handles->connect = connect;
    }

    const std::wstring method_w = utf8ToWide(request.method);
    const std::wstring target_w = utf8ToWide(parsed.target);
    const DWORD flags = parsed.secure ? WINHTTP_FLAG_SECURE : 0;
    HINTERNET req = WinHttpOpenRequest(connect, method_w.c_str(), target_w.c_str(), nullptr, WINHTTP_NO_REFERER,
                                       WINHTTP_DEFAULT_ACCEPT_TYPES, flags);
    if (req == nullptr) {
        response.error = fail_stage("WinHttpOpenRequest");
        cleanup_abort();
        return response;
    }
    {
        std::lock_guard<std::mutex> lock(handles->mutex);
        handles->request = req;
    }

    if (timeout_ms > 0) {
        WinHttpSetTimeouts(req, timeout_ms, timeout_ms, timeout_ms, timeout_ms);
        DWORD timeout_dw = static_cast<DWORD>(timeout_ms);
        WinHttpSetOption(req, WINHTTP_OPTION_CONNECT_TIMEOUT, &timeout_dw, sizeof(timeout_dw));
        WinHttpSetOption(req, WINHTTP_OPTION_SEND_TIMEOUT, &timeout_dw, sizeof(timeout_dw));
        WinHttpSetOption(req, WINHTTP_OPTION_RECEIVE_TIMEOUT, &timeout_dw, sizeof(timeout_dw));
        WinHttpSetOption(req, WINHTTP_OPTION_RECEIVE_RESPONSE_TIMEOUT, &timeout_dw, sizeof(timeout_dw));
    }

    if (cancel->isCancelled() || handles->timed_out.load(std::memory_order_acquire)) {
        response.error = fail_stage("WinHttpOpenRequest");
        cleanup_abort();
        return response;
    }

    if (!request.headers.empty()) {
        std::wstring header_block;
        for (const auto &[key, value] : request.headers) {
            header_block.append(utf8ToWide(key));
            header_block.append(L": ");
            header_block.append(utf8ToWide(value));
            header_block.append(L"\r\n");
        }
        if (!WinHttpAddRequestHeaders(req, header_block.c_str(), static_cast<DWORD>(header_block.size()),
                                      WINHTTP_ADDREQ_FLAG_ADD | WINHTTP_ADDREQ_FLAG_REPLACE)) {
            response.error = fail_stage("WinHttpAddRequestHeaders");
            cleanup_abort();
            return response;
        }
    }

    if (request.body.size() > static_cast<usize>(std::numeric_limits<DWORD>::max())) {
        response.error = "request body exceeds maximum size";
        cleanup_abort();
        return response;
    }

    const DWORD body_len = static_cast<DWORD>(request.body.size());
    LPVOID body_ptr = body_len > 0 ? const_cast<u8 *>(request.body.data()) : WINHTTP_NO_REQUEST_DATA;
    if (!WinHttpSendRequest(req, WINHTTP_NO_ADDITIONAL_HEADERS, 0, body_ptr, body_len, body_len, 0)) {
        response.error = fail_stage("WinHttpSendRequest");
        cleanup_abort();
        return response;
    }

    if (!WinHttpReceiveResponse(req, nullptr)) {
        response.error = fail_stage("WinHttpReceiveResponse");
        cleanup_abort();
        return response;
    }

    DWORD status_code = 0;
    DWORD status_size = sizeof(status_code);
    if (!WinHttpQueryHeaders(req, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX,
                             &status_code, &status_size, WINHTTP_NO_HEADER_INDEX)) {
        response.error = fail_stage("WinHttpQueryHeaders(status)");
        cleanup_abort();
        return response;
    }
    response.status_code = static_cast<i32>(status_code);

    DWORD raw_header_bytes = 0;
    WinHttpQueryHeaders(req, WINHTTP_QUERY_RAW_HEADERS_CRLF, WINHTTP_HEADER_NAME_BY_INDEX, WINHTTP_NO_OUTPUT_BUFFER,
                        &raw_header_bytes, WINHTTP_NO_HEADER_INDEX);
    if (GetLastError() == ERROR_INSUFFICIENT_BUFFER && raw_header_bytes > 0) {
        std::wstring raw_headers(raw_header_bytes / sizeof(wchar_t), L'\0');
        if (WinHttpQueryHeaders(req, WINHTTP_QUERY_RAW_HEADERS_CRLF, WINHTTP_HEADER_NAME_BY_INDEX, raw_headers.data(),
                                &raw_header_bytes, WINHTTP_NO_HEADER_INDEX)) {
            if (!raw_headers.empty() && raw_headers.back() == L'\0') {
                raw_headers.pop_back();
            }
            parseRawHeaders(raw_headers, response.headers);
        }
    }

    for (;;) {
        if (cancel->isCancelled() || handles->timed_out.load(std::memory_order_acquire)) {
            response.error = fail_stage("WinHttpReadData");
            break;
        }
        DWORD available = 0;
        if (!WinHttpQueryDataAvailable(req, &available)) {
            response.error = fail_stage("WinHttpQueryDataAvailable");
            break;
        }
        if (available == 0) {
            break;
        }
        const usize old_size = response.body.size();
        response.body.resize(old_size + available);
        DWORD read_bytes = 0;
        if (!WinHttpReadData(req, response.body.data() + old_size, available, &read_bytes)) {
            response.body.resize(old_size);
            response.error = fail_stage("WinHttpReadData");
            break;
        }
        response.body.resize(old_size + read_bytes);
        if (read_bytes == 0) {
            break;
        }
    }

    deadline.disarm();
    cleanup_abort();
    return response;
}

} // namespace vernon::net::detail

#endif
