// The executable of a Host app (cmake/VernonHostApp.cmake): calls `main() -> None` of the app's Host module, linked as
// the AOT object of the asset VERNON_HOST_APP_ID, as `python <app>.py` runs it in Python mode. Its arguments are the
// command line the Engine API's `option_*` functions read.

#include "VernonRuntime.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "api/host_app.h"

#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#ifndef VERNON_HOST_APP_ID
#error "VERNON_HOST_APP_ID names the Host module asset the app runs"
#endif

int main(int argc, char **argv) {
    constexpr std::string_view id = VERNON_HOST_APP_ID;
    const VhModule *module = vernonRuntimeFindHostModule(VernonStringView{id.data(), id.size()});
    if (module == nullptr) {
        std::fprintf(stderr, "no Host module is linked as %s\n", VERNON_HOST_APP_ID);
        return 1;
    }
    const VhFunction *entry = vh_find_function(module, "main");
    if (entry == nullptr || entry->address == nullptr || entry->param_count != 0 || entry->result != nullptr) {
        std::fprintf(stderr, "%s has no `main() -> None`\n", VERNON_HOST_APP_ID);
        return 1;
    }
    vernon::api::setCommandLine(std::vector<std::string>(argv + 1, argv + argc));

    const auto call = reinterpret_cast<int32_t (*)()>(const_cast<void *>(entry->address));
    const std::string before = vernon::api::lastEngineError();
    int exit_code = 0;
    if (const int32_t status = call(); status != 0) {
        std::fprintf(stderr, "%s\n", vernon::api::hostFailure("main", status, before).c_str());
        exit_code = 1;
    }
    // A main that failed before destroying its application leaves it, with what it made.
    if (auto left = vernon::api::impl::handles::destroy_all<VernonEngineApplication>(); !left.ok()) {
        std::fprintf(stderr, "%s\n", left.error().message.c_str());
        exit_code = 1;
    }
    if (auto destroyed = vernon::api::destroyApiObjects(); !destroyed) {
        std::fprintf(stderr, "%s\n", destroyed.unwrap_err().c_str());
        exit_code = 1;
    }
    return exit_code;
}
