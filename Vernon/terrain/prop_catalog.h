#ifndef VERNON_TERRAIN_PROP_CATALOG_H
#define VERNON_TERRAIN_PROP_CATALOG_H

#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>
#include <nlohmann/json_fwd.hpp>

#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {

/// The mesh a placement label draws.
struct PropMesh {
    std::filesystem::path file;
    /// The source's largest extent is scaled to this; 0 keeps a mesh authored in meters.
    f32 extent_m{0.0F};
    /// The node whose material each site recolors with one of `tints` (sRGB), picked from its place; repeating a
    /// color weights it. No node keeps the model's colors.
    std::string tint_node;
    std::vector<Eigen::Vector3f> tints;
    /// The node a building recolors with the tint its grammar gives a module; none draws the module as modeled.
    std::string paint_node;
};

/// A ground cover clump: the prop it draws and the range its scale is drawn from.
struct CoverClump {
    std::string prop;
    f64 scale_min{1.0};
    f64 scale_max{1.0};
};

/// A meadow flower: its clump, and the label a vegetation spawn field names it by.
struct CoverFlower {
    CoverClump clump;
    std::string spawn_label;
};

/// What the ground cover grows: a lawn of short and long clumps on grass, tall grass in encounter areas, and flowers in
/// meadows and wildflower pockets.
struct GroundCover {
    CoverClump lawn_short;
    CoverClump lawn_long;
    CoverClump tall;
    std::vector<CoverFlower> flowers;
    /// The spawn field category whose areas grow tall grass, and the one whose areas grow meadows.
    std::string encounter_category;
    std::string meadow_category;
    /// Tall grass and flowers grow within this radius of the eye, or the lawn's if that is farther. Their materials
    /// must fade out a half chunk diagonal inside it.
    f64 tall_radius_m{0.0};
};

/// The content a terrain's tiles name by label: the mesh each placed label draws and what its ground cover grows.
/// Baked tiles store labels only, so a catalog swaps a label's mesh without a rebake. An app owns its catalog, a JSON
/// file (see `load`).
class PropCatalog {
public:
    PropCatalog() = default;

    /// Reads a catalog file:
    ///
    ///     {"mesh_root": "../props/meshes",
    ///      "tint_sets": {"broadleaf": [[0.7, 0.92, 0.38], ...]},
    ///      "props": {"tree": {"mesh": "kit/tree_round.glb", "extent_m": 0,
    ///                         "tint": {"node": "leaves", "set": "broadleaf"}, "paint_node": ""}},
    ///      "ground_cover": {"lawn_short": {"prop": "grass_a", "scale": [0.8, 1.2]}, "lawn_long": ..., "tall": ...,
    ///                       "flowers": [{"prop": "flower_red", "scale": [0.8, 1.2], "spawn_label": "red"}],
    ///                       "encounter_category": "monster", "meadow_category": "vegetation",
    ///                       "tall_radius_m": 115}}
    ///
    /// Meshes are relative to `mesh_root`, itself relative to the file's folder, and must exist. `ground_cover` is
    /// optional; without it no ground cover grows.
    static Result<PropCatalog, std::string> load(const std::filesystem::path &file);
    /// `parse` reads the file's JSON with meshes relative to `mesh_root`.
    static Result<PropCatalog, std::string> parse(const nlohmann::json &json, const std::filesystem::path &mesh_root);

    /// The mesh `label` draws, or null for a label the catalog does not know.
    const PropMesh *find(const std::string &label) const;
    const Option<GroundCover> &groundCover() const { return ground_cover_; }
    usize size() const { return props_.size(); }

    /// Every mesh is named and its extent finite and non-negative, a tinted mesh has colors, and every ground cover
    /// clump names a known prop with a positive, ordered scale range.
    Result<Unit, std::string> validate() const;

private:
    std::unordered_map<std::string, PropMesh> props_;
    Option<GroundCover> ground_cover_;
};

/// The catalog file `file` names, or an empty catalog for no file.
Result<PropCatalog, std::string> loadProps(const std::string &file);

} // namespace vernon

#endif
