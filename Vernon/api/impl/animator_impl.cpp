#include "api/generated/vernon_api_cpp.h"

namespace vernon::api::impl {

Result<std::unique_ptr<Animator>, std::string> animatorCreate(world::World &world, world::Entity instance) {
    return Animator::create(world, instance);
}

Result<f64, std::string> animatorClipDuration(Animator &animator, std::string_view name) {
    return animator.clipDuration(std::string(name));
}

Result<Unit, std::string> animatorPlay(Animator &animator, std::string_view name, bool loop) {
    return animator.play(std::string(name), loop);
}

Result<Unit, std::string> animatorUpdate(Animator &animator, f64 seconds) { return animator.update(seconds); }

} // namespace vernon::api::impl