#ifndef VERNON_RENDER_FRAME_CASCADED_SHADOWS_H
#define VERNON_RENDER_FRAME_CASCADED_SHADOWS_H

#include "render/frame/cull_tree.h"
#include "render/frame/frame_view.h"
#include "render/scene/render_scene.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>

#include <array>
#include <string>
#include <vector>

namespace vernon::render {

/// The cascade count the shadow shaders are compiled for.
constexpr u32 max_shadow_cascades = 4;

/// Fixes the shadow atlas, so changing it recompiles the frame.
struct ShadowSettings {
    /// 0 compiles a frame without shadows.
    u32 cascades{max_shadow_cascades};
    /// Texels per side of each cascade's tile.
    u32 resolution{1024};

    Result<Unit, std::string> validate() const;
};

/// Per-frame shaping of the directional light's cascades.
struct FrameShadows {
    /// View depth at which the last cascade ends; 0 turns shadows off for the frame.
    f32 distance{100.0F};
    /// Weight of logarithmic against uniform splits in the practical split scheme.
    f32 split_lambda{0.75F};
    /// Fraction of the view depth from the previous cascade's end, or from the camera for the first cascade, to a
    /// cascade's end over which it fades into the next.
    f32 blend{0.1F};
    /// Receiver offset along its normal, in texels of the receiver's cascade.
    f32 normal_offset{1.5F};
    /// Furthest a caster may extend toward the light beyond a cascade's box and still cast into it. Every unit
    /// stretches the cascade's depth range, so this trades far casters against depth precision.
    f32 caster_distance{200.0F};
};

/// Atlas layout of `ShadowSettings`: cascades fill tiles row by row, two per row.
struct ShadowAtlas {
    std::array<u32, 2> extent{};
    /// Texel origin of each cascade's tile.
    std::vector<std::array<u32, 2>> tiles;

    static ShadowAtlas layout(const ShadowSettings &settings);
};

struct ShadowCascade {
    /// Camera-relative position to the cascade's light clip space, depth 0 at the near plane and 1 at the far one.
    Eigen::Matrix4f caster{Eigen::Matrix4f::Identity()};
    /// Camera-relative position to (atlas texel x, atlas texel y, stored depth, 1).
    Eigen::Matrix4f receiver{Eigen::Matrix4f::Identity()};
    /// View depth at which the cascade ends.
    f32 split{};
    /// World size of one texel.
    f32 texel_size{};
    /// World center of the cascade's light-space box, snapped to its texel grid, and the box's half size.
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    f64 radius{};
    /// Distance from `center` toward the light to the near plane: `radius` until casters beyond the box extend it.
    f64 near{};
    /// Texel origin of the cascade's atlas tile and the tile's size.
    std::array<u32, 2> tile{};
    u32 resolution{};
};

/// Light-space basis of the directional light, a function of its direction only so cascades stay put while the
/// camera turns.
struct ShadowBasis {
    Eigen::Vector3d right{Eigen::Vector3d::UnitX()};
    Eigen::Vector3d up{Eigen::Vector3d::UnitY()};
    /// Unit direction from surfaces toward the light.
    Eigen::Vector3d toward_light{Eigen::Vector3d::UnitZ()};
};

/// The cascades of one frame. Fitting sizes each cascade's box around its slice of the view; the casters drawn into a
/// cascade then move its near plane toward the light (`includeCaster`) before its matrices are read.
struct CascadedShadows {
    ShadowBasis basis;
    /// Unit camera forward in camera-relative space; view depth is the dot product with it.
    Eigen::Vector3f view_forward{-Eigen::Vector3f::UnitZ()};
    /// World camera position the matrices are relative to.
    Eigen::Vector3d camera{Eigen::Vector3d::Zero()};
    f64 caster_distance{};
    std::vector<ShadowCascade> cascades;

    /// The volume of the casters that can shadow a receiver of `cascade`, testing entries of `classes`: the cascade's
    /// box sideways, from its far side toward the light up to `caster_distance` beyond the box.
    CullVolume casterVolume(const ShadowCascade &cascade, u8 classes) const;
    /// Moves the near plane of cascade `index` toward the light until it contains `bounds`, by at most
    /// `caster_distance` beyond the box, and recomputes the cascade's matrices.
    void includeCaster(usize index, const geometry::AxisAlignedBound3d &bounds);
    /// `includeCaster` for casters reaching `furthest` toward the light from the cascade's center.
    void includeCasterReach(usize index, f64 furthest);
};

/// Fits the cascades of one frame (see specs/render/design.md, "Cascaded shadow maps"). No cascades when the frame has
/// no shadows.
Result<CascadedShadows, std::string> fitCascades(const FrameView &view, const Eigen::Vector3f &light_direction,
                                                 const ShadowSettings &settings, const FrameShadows &shadows);

} // namespace vernon::render

#endif
