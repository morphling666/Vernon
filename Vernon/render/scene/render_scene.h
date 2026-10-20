#ifndef VERNON_RENDER_SCENE_H
#define VERNON_RENDER_SCENE_H

#include "render/scene/generational_table.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Geometry>

#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

struct RenderProxyTag;
struct GeometryTag;
struct MaterialInstanceTag;
using RenderProxyHandle = TableHandle<RenderProxyTag>;
using GeometryHandle = TableHandle<GeometryTag>;
using MaterialInstanceHandle = TableHandle<MaterialInstanceTag>;

enum class ProxyFlags : u32 {
    None = 0,
    Visible = 1U << 0U,
    CastShadow = 1U << 1U,
    ReceiveShadow = 1U << 2U,
    Selectable = 1U << 3U,
    Selected = 1U << 4U,
    // Shadow-cache eligible: the proxy promises not to move.
    Static = 1U << 5U,
};

constexpr ProxyFlags operator|(ProxyFlags left, ProxyFlags right) {
    return static_cast<ProxyFlags>(static_cast<u32>(left) | static_cast<u32>(right));
}
constexpr ProxyFlags operator&(ProxyFlags left, ProxyFlags right) {
    return static_cast<ProxyFlags>(static_cast<u32>(left) & static_cast<u32>(right));
}
constexpr bool hasFlags(ProxyFlags set, ProxyFlags flags) { return (set & flags) == flags; }

inline constexpr ProxyFlags all_proxy_flags = ProxyFlags::Visible | ProxyFlags::CastShadow | ProxyFlags::ReceiveShadow |
                                              ProxyFlags::Selectable | ProxyFlags::Selected | ProxyFlags::Static;

/// What a delta consumer must re-upload for one proxy. `Flags` covers flags and the layer mask.
enum class ProxyDirty : u8 {
    None = 0,
    Added = 1U << 0U,
    Transform = 1U << 1U,
    Geometry = 1U << 2U,
    Materials = 1U << 3U,
    Flags = 1U << 4U,
    Pose = 1U << 5U,
};

constexpr ProxyDirty operator|(ProxyDirty left, ProxyDirty right) {
    return static_cast<ProxyDirty>(static_cast<u8>(left) | static_cast<u8>(right));
}
constexpr ProxyDirty operator&(ProxyDirty left, ProxyDirty right) {
    return static_cast<ProxyDirty>(static_cast<u8>(left) & static_cast<u8>(right));
}
constexpr bool hasDirty(ProxyDirty set, ProxyDirty bits) { return (set & bits) == bits; }

struct ProxyTransform {
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Quaternionf rotation{Eigen::Quaternionf::Identity()};
    Eigen::Vector3f scale{Eigen::Vector3f::Ones()};

    friend bool operator==(const ProxyTransform &left, const ProxyTransform &right) {
        return left.translation == right.translation && left.rotation.coeffs() == right.rotation.coeffs() &&
               left.scale == right.scale;
    }
    friend bool operator!=(const ProxyTransform &left, const ProxyTransform &right) { return !(left == right); }
};

/// World-space axis-aligned bounds; the center is f64 so planet-scale positions keep their precision.
struct ProxyBounds {
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    Eigen::Vector3f extent{Eigen::Vector3f::Zero()};
};

/// Joint matrices of one skinned proxy, row-major 4x4 per joint, each taking a bind-pose vertex to the proxy's local
/// space. Immutable once shared: a new pose is a new object, so consumers may key mirrors by its address while holding
/// it.
struct SkinPose {
    std::vector<f32> bones;

    u32 jointCount() const { return static_cast<u32>(bones.size() / 16); }
};

struct RenderProxyDesc {
    GeometryHandle geometry;
    // One material instance per geometry section, in section order.
    std::vector<MaterialInstanceHandle> section_materials;
    /// Required exactly when the geometry is skinned; `local_bounds` are then the posed bounds.
    std::shared_ptr<const SkinPose> pose;
    Eigen::AlignedBox3f local_bounds;
    ProxyTransform transform;
    ProxyFlags flags{ProxyFlags::Visible | ProxyFlags::CastShadow | ProxyFlags::ReceiveShadow};
    u32 layer_mask{std::numeric_limits<u32>::max()};
};

struct SectionSpan {
    u32 first{};
    u32 count{};
};

struct RenderProxy {
    RenderProxyHandle handle;
    GeometryHandle geometry;
    SectionSpan sections;
    std::shared_ptr<const SkinPose> pose;
    Eigen::AlignedBox3f local_bounds;
    ProxyTransform transform;
    // The transform at the last consumeDelta() boundary.
    ProxyTransform previous_transform;
    ProxyBounds world_bounds;
    ProxyFlags flags{ProxyFlags::None};
    u32 layer_mask{};
};

struct ProxyUpdate {
    RenderProxyHandle handle;
    ProxyDirty dirty{ProxyDirty::None};
};

/// Changes since the previous consumeDelta(). Apply `removed_slots` before `updated`: a slot freed and reused within
/// one frame appears in both.
struct RenderSceneDelta {
    std::vector<u32> removed_slots;
    std::vector<ProxyUpdate> updated;
};

/// CPU table of render proxies. Proxies are dense for iteration; mirrors index rows by handle slot, which is stable
/// for a proxy's lifetime.
class RenderScene {
public:
    Result<RenderProxyHandle, std::string> add(const RenderProxyDesc &desc);
    Result<Unit, std::string> remove(RenderProxyHandle handle);
    Result<Unit, std::string> setTransform(RenderProxyHandle handle, const ProxyTransform &transform);
    Result<Unit, std::string> setFlags(RenderProxyHandle handle, ProxyFlags flags);
    Result<Unit, std::string> setLayerMask(RenderProxyHandle handle, u32 layer_mask);
    Result<Unit, std::string> setGeometry(RenderProxyHandle handle, GeometryHandle geometry,
                                          const Eigen::AlignedBox3f &local_bounds,
                                          const std::vector<MaterialInstanceHandle> &section_materials);
    Result<Unit, std::string> setSectionMaterial(RenderProxyHandle handle, u32 section,
                                                 MaterialInstanceHandle material);
    /// Poses a skinned proxy; `local_bounds` are the bounds under the new pose.
    Result<Unit, std::string> setPose(RenderProxyHandle handle, std::shared_ptr<const SkinPose> pose,
                                      const Eigen::AlignedBox3f &local_bounds);

    bool contains(RenderProxyHandle handle) const;
    ConstOptionRef<RenderProxy> find(RenderProxyHandle handle) const;
    Option<MaterialInstanceHandle> sectionMaterial(RenderProxyHandle handle, u32 section) const;
    const std::vector<RenderProxy> &proxies() const { return proxies_; }
    usize size() const { return proxies_.size(); }
    /// Number of slot rows a mirror table needs.
    usize slotCapacity() const { return slots_.size(); }

    RenderSceneDelta consumeDelta();
    Result<Unit, std::string> validate() const;

private:
    static constexpr u32 npos = std::numeric_limits<u32>::max();

    struct Slot {
        u32 generation{1};
        u32 dense{npos};
        u32 next_free{npos};
        u32 dirty_position{npos};
        ProxyDirty dirty{ProxyDirty::None};
    };

    Result<std::reference_wrapper<RenderProxy>, std::string> live(RenderProxyHandle handle);
    Result<SectionSpan, std::string> appendSections(const std::vector<MaterialInstanceHandle> &materials);
    void markDirty(u32 slot, ProxyDirty bits);
    void clearDirty(u32 slot);
    void releaseSections(SectionSpan span);
    void compactSections();

    std::vector<RenderProxy> proxies_;
    std::vector<Slot> slots_;
    u32 free_head_{npos};
    std::vector<u32> dirty_slots_;
    std::vector<u32> removed_slots_;
    // Proxies whose last published transform differs from their previous transform.
    std::vector<RenderProxyHandle> settling_;
    std::vector<MaterialInstanceHandle> section_materials_;
    usize dead_sections_{};
};

ProxyBounds computeWorldBounds(const Eigen::AlignedBox3f &local_bounds, const ProxyTransform &transform);

} // namespace vernon::render

#endif
