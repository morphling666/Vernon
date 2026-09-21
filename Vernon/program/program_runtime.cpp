#include "program_runtime.h"

#include <cassert>

namespace vernon::program {

ProgramRuntimeState::ProgramRuntimeState(VernonRuntimeContext *context, VernonRuntimeBackend backend, void *window,
                                         void *graphics_context)
    : context_(context), backend_(backend), window_(window), graphics_context_(graphics_context) {}

ProgramRuntimeState::~ProgramRuntimeState() {
    if (context_ == nullptr) {
        return;
    }
    const VernonStatus status = vernonRuntimeDestroy(context_);
    assert(status == VERNON_STATUS_OK);
    (void)status;
}

} // namespace vernon::program
