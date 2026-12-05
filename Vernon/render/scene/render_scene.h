#ifndef VERNON_RENDER_SCENE_H
#define VERNON_RENDER_SCENE_H

#include "geometry/common/bound.hpp"
#include "render/scene/generational_table.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Geometry>

#include <limits>
#include <memory>
#include <string>
#include <utility>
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
    KindData = 1U << 5U,
    Instances = 1U << 6U,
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

/// Where an instance draws: its geometry's positions p map to `linear * p + translation` in world space.
struct InstancePlacement {
    Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
    Eigen::Matrix3f linear{Eigen::Matrix3f::Identity()};
};

struct GeometryKindData;

/// Pick ids name instances; the ID target stores id + 1 below `selected_object_bit` (frame_feature.h).
inline constexpr u32 max_pick_ids = (1U << 31U) - 1;

struct RenderProxyDesc {
    GeometryHandle geometry;
    // One material instance per geometry section, in section order.
    std::vector<MaterialInstanceHandle> section_materials;
    /// What the geometry's kind draws every instance of the proxy with, null for kinds that take none;
    /// `local_bounds` are then the kind's bounds of the geometry under it (`GeometryKind::kindDataBounds`).
    std::shared_ptr<const GeometryKindData> kind_data;
    geometry::AxisAlignedBound3f local_bounds;
    ProxyTransform transform;
    /// The instances drawn, relative to `transform`; none draws one instance at `transform`.
    std::vector<ProxyTransform> instances;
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
    std::shared_ptr<const GeometryKindData> kind_data;
    // The kind data at the last consumeDelta() boundary.
    std::shared_ptr<const GeometryKindData> previous_kind_data;
    geometry::AxisAlignedBound3f local_bounds;
    ProxyTransform transform;
    // The transform at the last consumeDelta() boundary.
    ProxyTransform previous_transform;
    /// As in `RenderProxyDesc`.
    std::vector<ProxyTransform> instances;
    /// The pick id of each instance drawn, `instanceCount()` of them.
    std::vector<u32> pick_ids;
    /// Of every instance.
    geometry::AxisAlignedBound3d world_bounds;
    ProxyFlags flags{ProxyFlags::None};
    u32 layer_mask{};

    u32 instanceCount() const { return instances.empty() ? 1 : static_cast<u32>(instances.size()); }
    /// The transform of instance `index` relative to the proxy's.
    ProxyTransform instanceTransform(u32 index) const {
        return instances.empty() ? ProxyTransform{} : instances[index];
    }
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
                                          const geometry::AxisAlignedBound3f &local_bounds,
                                          const std::vector<MaterialInstanceHandle> &section_materials);
    Result<Unit, std::string> setSectionMaterial(RenderProxyHandle handle, u32 section,
                                                 MaterialInstanceHandle material);
    /// Replaces the kind data the proxy is drawn with; `local_bounds` are the bounds under the new data.
    Result<Unit, std::string> setKindData(RenderProxyHandle handle, std::shared_ptr<const GeometryKindData> kind_data,
                                          const geometry::AxisAlignedBound3f &local_bounds);
    /// Replaces the proxy's instances. While the count stays, every instance keeps its pick id.
    Result<Unit, std::string> setInstances(RenderProxyHandle handle, std::vector<ProxyTransform> instances);

    bool contains(RenderProxyHandle handle) const;
    ConstOptionRef<RenderProxy> find(RenderProxyHandle handle) const;
    Option<MaterialInstanceHandle> sectionMaterial(RenderProxyHandle handle, u32 section) const;
    /// The proxy and instance index holding `pick_id`; none for an id no instance holds.
    Option<std::pair<RenderProxyHandle, u32>> resolvePick(u32 pick_id) const;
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

    /// An instance's place in the pick id space, or the next free id.
    struct Pick {
        u32 slot{npos};
        u32 instance{};
        u32 next_free{npos};
    };

    Result<std::reference_wrapper<RenderProxy>, std::string> live(RenderProxyHandle handle);
    /// Whether the pick id space holds `count` more ids once `released` are freed.
    bool pickRoom(u32 count, u32 released) const;
    /// Gives the proxy `count` pick ids, keeping the ids of the instances below both counts.
    void resizePicks(RenderProxy &proxy, u32 count);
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
    // Proxies whose last published transform or kind data differs from their previous one.
    std::vector<RenderProxyHandle> settling_;
    std::vector<MaterialInstanceHandle> section_materials_;
    usize dead_sections_{};
    std::vector<Pick> picks_;
    u32 free_pick_{npos};
    u32 live_picks_{};
};

/// The placement of an instance at `relative` to a proxy at `proxy`, composed in f64 for the translation.
InstancePlacement placeInstance(const ProxyTransform &proxy, const ProxyTransform &relative);
geometry::AxisAlignedBound3d computeWorldBounds(const geometry::AxisAlignedBound3f &local_bounds,
                                                const InstancePlacement &placement);
geometry::AxisAlignedBound3d computeWorldBounds(const geometry::AxisAlignedBound3f &local_bounds,
                                                const ProxyTransform &transform);
/// The bounds of every instance of a proxy.
geometry::AxisAlignedBound3d computeWorldBounds(const geometry::AxisAlignedBound3f &local_bounds,
                                                const ProxyTransform &transform,
                                                const std::vector<ProxyTransform> &instances);

} // namespace vernon::render

#endif
