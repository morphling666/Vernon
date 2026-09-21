#ifndef VERNON_PROGRAM_RUNTIME_H
#define VERNON_PROGRAM_RUNTIME_H

#include <VernonRuntime.h>

#include <memory>

namespace vernon::program {

class ProgramRuntimeState {
public:
    ProgramRuntimeState(VernonRuntimeContext *context, VernonRuntimeBackend backend, void *window = nullptr,
                        void *graphics_context = nullptr);
    ProgramRuntimeState(const ProgramRuntimeState &) = delete;
    ProgramRuntimeState &operator=(const ProgramRuntimeState &) = delete;
    ~ProgramRuntimeState();

    VernonRuntimeContext *context() const { return context_; }
    VernonRuntimeBackend backend() const { return backend_; }
    void *window() const { return window_; }
    void *graphicsContext() const { return graphics_context_; }
    void setContext(VernonRuntimeContext *context) { context_ = context; }

private:
    VernonRuntimeContext *context_{};
    VernonRuntimeBackend backend_{};
    void *window_{};
    void *graphics_context_{};
};

using SharedProgramRuntime = std::shared_ptr<ProgramRuntimeState>;

} // namespace vernon::program

#endif
