#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"

namespace vernon::api::impl {

vh::Result<std::unique_ptr<Animator>> animator_create(world::World &world, world::Entity instance) {
    return toVh(Animator::create(world, instance));
}

vh::Status animator_destroy(std::unique_ptr<Animator> /*animator*/) { return {}; }

vh::Result<f64> animator_clip_duration(const Animator &animator, std::string_view name) {
    return toVh(animator.clipDuration(std::string(name)));
}

vh::Status animator_play(Animator &animator, std::string_view name, bool loop) {
    return toVh(animator.play(std::string(name), loop));
}

vh::Status animator_update(Animator &animator, f64 seconds) { return toVh(animator.update(seconds)); }

} // namespace vernon::api::impl
