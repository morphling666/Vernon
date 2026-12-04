#include "model/prefab_cook.h"

#include "asset/asset_document.h"
#include "asset/asset_service.h"
#include "geometry/algorithm/convex_decompose.h"
#include "geometry/algorithm/quick_hull.h"
#include "geometry/algorithm/tetrahedralize.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/document_json.h"
#include "model/mesh_build.h"
#include "model/model_artifact.h"
#include "physics/deformable_derivation.h"
#include "render/scene/mesh_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <set>
#include <type_traits>
#include <utility>

namespace vernon {
namespace {

using namespace document;

constexpr i64 prefab_document_version = 1;

/// Material instance ids by slot, as `{"0": id}`.
Result<std::map<u32, asset::AssetId>, std::string> materials(const Json &json, const std::string &what) {
    std::map<u32, asset::AssetId> out;
    const auto found = json.find("materials");
    if (found == json.end()) {
        return Ok(std::move(out));
    }
    if (!found->is_object()) {
        return Err(what + " materials must map slots to material instance ids");
    }
    for (const auto &[slot, value] : found->items()) {
        if (slot.empty() || slot.size() > 9 || slot.find_first_not_of("0123456789") != std::string::npos) {
            return Err(what + " has a material slot '" + slot + "' that is not a number");
        }
        auto parsed = idAt(*found, slot, what + " material " + slot);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        out.emplace(static_cast<u32>(std::stoul(slot)), std::move(parsed).unwrap());
    }
    return Ok(std::move(out));
}

/// The bone `json[key]` names of skeleton `json["skeleton"]`, an index into the prefab's skeletons, its first when
/// absent.
Result<PrefabAsset::Bone, std::string> boneAt(const Json &json, std::string_view key, usize skeletons,
                                              const std::string &what) {
    auto bone = text(json, key, what);
    if (!bone) {
        return Err(std::move(bone).unwrap_err());
    }
    usize skeleton = 0;
    if (const auto found = json.find("skeleton"); found != json.end()) {
        if (!found->is_number_unsigned()) {
            return Err(what + " needs a skeleton that is an index into skeletons");
        }
        skeleton = found->get<usize>();
    }
    if (skeleton >= skeletons) {
        return Err(what + " names a bone of skeleton " + std::to_string(skeleton) + ", which does not exist");
    }
    return Ok(PrefabAsset::Bone{skeleton, bone.unwrap()});
}

/// The index of the node `json[key]` names.
/// The nodes read so far, which references name by a name only one of them has or else by index.
struct NodeNames {
    std::map<std::string, usize> unique;
    std::set<std::string> shared;
    usize count{0};

    void add(const std::string &name) {
        if (!shared.count(name) && !unique.emplace(name, count).second) {
            unique.erase(name);
            shared.insert(name);
        }
        ++count;
    }
};

Result<usize, std::string> node(const NodeNames &nodes, const Json &json, std::string_view key,
                                const std::string &what) {
    const auto found = json.find(key);
    if (found != json.end() && found->is_number_unsigned()) {
        if (found->get<usize>() >= nodes.count) {
            return Err(what + " names node " + std::to_string(found->get<usize>()) + ", which is not an earlier node");
        }
        return Ok(found->get<usize>());
    }
    auto name = text(json, key, what);
    if (!name) {
        return Err(what + " needs a " + std::string(key) + " that is a node's name or index");
    }
    if (nodes.shared.count(name.unwrap()) != 0) {
        return Err(what + " names node '" + name.unwrap() + "', which several nodes are named; name it by its index");
    }
    const auto named = nodes.unique.find(name.unwrap());
    if (named == nodes.unique.end()) {
        return Err(what + " names node '" + name.unwrap() + "', which is not an earlier node");
    }
    return Ok(named->second);
}

constexpr std::array<std::string_view, 3> primitive_keys{"box", "sphere", "capsule"};

Result<Primitive, std::string> parsePrimitive(const std::string &key, const Json &json, const std::string &what) {
    const std::string where = what + " " + key;
    const auto positive = [&](std::string_view name) -> Result<f32, std::string> {
        auto value = number(json, name, where);
        if (!value) {
            return Err(std::move(value).unwrap_err());
        }
        if (!(value.unwrap() > 0.0)) {
            return Err(where + " needs a positive " + std::string(name));
        }
        return Ok(static_cast<f32>(value.unwrap()));
    };
    if (key == "box") {
        if (auto keys = onlyKeys(json, {"size"}, where); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto size = numbers<3>(json, "size", where);
        if (!size) {
            return Err(std::move(size).unwrap_err());
        }
        if (!(size.unwrap().minCoeff() > 0.0)) {
            return Err(where + " needs a positive size");
        }
        return Ok(Primitive(geometry::Box3f(size.unwrap().cast<f32>())));
    }
    if (key == "sphere") {
        if (auto keys = onlyKeys(json, {"radius"}, where); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto radius = positive("radius");
        if (!radius) {
            return Err(std::move(radius).unwrap_err());
        }
        return Ok(Primitive(geometry::Sphere3f(radius.unwrap())));
    }
    if (auto keys = onlyKeys(json, {"length", "radius"}, where); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto length = positive("length");
    auto radius = positive("radius");
    if (!length || !radius) {
        return Err(!length ? length.unwrap_err() : radius.unwrap_err());
    }
    return Ok(Primitive(geometry::Capsule3f(length.unwrap(), radius.unwrap())));
}

/// The one primitive key `json` holds beside other keys.
Result<std::string, std::string> primitiveKey(const Json &json, const std::string &what) {
    std::string found;
    for (const std::string_view key : primitive_keys) {
        if (json.contains(key)) {
            if (!found.empty()) {
                return Err(what + " gives both a " + found + " and a " + std::string(key));
            }
            found = key;
        }
    }
    if (found.empty()) {
        return Err(what + " needs one of box, sphere and capsule");
    }
    return Ok(std::move(found));
}

/// A cylinder along z of `{length, radius}`, both positive.
Result<geometry::Cylinderf, std::string> parseCylinder(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"length", "radius"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto length = number(json, "length", what);
    auto radius = number(json, "radius", what);
    if (!length || !radius || !(length.unwrap() > 0.0) || !(radius.unwrap() > 0.0)) {
        return Err(what + " needs a positive length and radius");
    }
    return Ok(geometry::Cylinderf(static_cast<f32>(length.unwrap()), static_cast<f32>(radius.unwrap())));
}

Result<MeshShape, std::string> parseMeshShape(const Json &json, MeshShape::Kind kind, const std::string &what) {
    const bool decomposition = kind == MeshShape::Kind::Decomposition;
    if (auto keys = decomposition ? onlyKeys(json, {"mesh", "min_thickness"}, what) : onlyKeys(json, {"mesh"}, what);
        !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto mesh = idAt(json, "mesh", what);
    if (!mesh) {
        return Err(std::move(mesh).unwrap_err());
    }
    MeshShape shape{kind, mesh.unwrap(), none};
    if (json.contains("min_thickness")) {
        auto thickness = number(json, "min_thickness", what);
        if (!thickness || !(thickness.unwrap() >= 0.0)) {
            return Err(what + " needs a min_thickness that is not negative");
        }
        shape.min_thickness = thickness.unwrap();
    }
    return Ok(std::move(shape));
}

/// The keys of a collider shape besides its pose and material, exactly one of which a shape gives.
constexpr std::array<std::string_view, 7> shape_keys{
    "plane", "box", "sphere", "capsule", "cylinder", "convex_hull", "convex_decomposition"};

Result<ColliderRecipe, std::string> parseShapes(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"shapes"}, what + " collider"); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto shapes = entries(json, "shapes");
    if (!shapes) {
        return Err(what + ": " + shapes.unwrap_err());
    }
    if (shapes.unwrap().empty()) {
        return Err(what + " collider has no shape");
    }
    ColliderRecipe collider;
    for (usize index = 0; index < shapes.unwrap().size(); ++index) {
        const Json &entry = shapes.unwrap()[index];
        const std::string shape = what + " shape " + std::to_string(index);
        if (auto keys = onlyKeys(entry,
                                 {"box", "sphere", "capsule", "cylinder", "plane", "convex_hull",
                                  "convex_decomposition", "translation", "rotation", "material"},
                                 shape);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        std::string key;
        for (const std::string_view candidate : shape_keys) {
            if (entry.contains(candidate)) {
                if (!key.empty()) {
                    return Err(shape + " gives both a " + key + " and a " + std::string(candidate));
                }
                key = candidate;
            }
        }
        if (key.empty()) {
            return Err(shape + " needs one of box, sphere, capsule, cylinder, plane, convex_hull and "
                               "convex_decomposition");
        }
        auto pose = parseRigid(entry, shape);
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        const Json &value = entry.at(key);
        ColliderRecipe::Shape &held = collider.shapes.emplace_back();
        held.pose = pose.unwrap();
        if (key == "plane") {
            // A plane is the solid below its frame's xy-plane; it has no size and no renderer mesh.
            if (!value.is_object() || !value.empty()) {
                return Err(shape + " plane takes no keys");
            }
            held.shape =
                physics::ColliderShape(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
        } else if (key == "cylinder") {
            auto cylinder = parseCylinder(value, shape + " cylinder");
            if (!cylinder) {
                return Err(std::move(cylinder).unwrap_err());
            }
            held.shape = physics::ColliderShape(cylinder.unwrap());
        } else if (key == "convex_hull" || key == "convex_decomposition") {
            auto made =
                parseMeshShape(value, key == "convex_hull" ? MeshShape::Kind::Hull : MeshShape::Kind::Decomposition,
                               shape + " " + key);
            if (!made) {
                return Err(std::move(made).unwrap_err());
            }
            held.shape = made.unwrap();
        } else {
            auto primitive = parsePrimitive(key, value, shape);
            if (!primitive) {
                return Err(std::move(primitive).unwrap_err());
            }
            held.shape = std::visit([](const auto &primitive_shape) { return physics::ColliderShape(primitive_shape); },
                                    primitive.unwrap());
        }
        if (entry.contains("material")) {
            auto parsed = idAt(entry, "material", shape);
            if (!parsed) {
                return Err(std::move(parsed).unwrap_err());
            }
            held.material = parsed.unwrap();
        }
        if (const auto *whole = std::get_if<physics::ColliderShape>(&held.shape)) {
            if (auto valid = physics::ColliderAsset{{{*whole, held.pose, held.material}}}.validate(); !valid) {
                return Err(shape + ": " + valid.unwrap_err());
            }
        }
    }
    return Ok(std::move(collider));
}

/// A body's explicit mass `{mass, center?, rotational}`.
Result<physics::BodyAsset, std::string> parseInertia(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"mass", "center", "rotational"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto mass = number(json, "mass", what);
    if (!mass) {
        return Err(std::move(mass).unwrap_err());
    }
    physics::BodyAsset body;
    body.inertia.mass = mass.unwrap();
    if (json.contains("center")) {
        auto center = numbers<3>(json, "center", what);
        if (!center) {
            return Err(std::move(center).unwrap_err());
        }
        body.inertia.center = center.unwrap();
    }
    const auto rows = json.find("rotational");
    if (rows == json.end() || !rows->is_array() || rows->size() != 3) {
        return Err(what + " needs rotational of three rows of three numbers");
    }
    for (usize row = 0; row < 3; ++row) {
        auto values = numbers<3>(Json{{"row", (*rows)[row]}}, "row", what + " rotational");
        if (!values) {
            return Err(std::move(values).unwrap_err());
        }
        body.inertia.rotational.row(static_cast<Eigen::Index>(row)) = values.unwrap().transpose();
    }
    if (auto valid = body.validate(); !valid) {
        return Err(what + ": " + valid.unwrap_err());
    }
    return Ok(body);
}

/// A place named by a node's name at `node_key` or a bone at `bone_key` (`boneAt`); none when neither is given.
Result<Option<PrefabAsset::Place>, std::string> placeAt(const Json &json, std::string_view node_key,
                                                        std::string_view bone_key, const NodeNames &nodes,
                                                        usize skeletons, const std::string &what) {
    const bool at_node = json.contains(node_key);
    const bool at_bone = json.contains(bone_key);
    if (at_node && at_bone) {
        return Err(what + " gives both " + std::string(node_key) + " and " + std::string(bone_key));
    }
    if (!at_bone && json.contains("skeleton")) {
        return Err(what + " gives a skeleton without a " + std::string(bone_key));
    }
    if (at_node) {
        auto at = node(nodes, json, node_key, what);
        if (!at) {
            return Err(std::move(at).unwrap_err());
        }
        return Ok(Option<PrefabAsset::Place>(PrefabAsset::Place(at.unwrap())));
    }
    if (at_bone) {
        auto bone = boneAt(json, bone_key, skeletons, what);
        if (!bone) {
            return Err(std::move(bone).unwrap_err());
        }
        return Ok(Option<PrefabAsset::Place>(PrefabAsset::Place(bone.unwrap())));
    }
    return Ok(Option<PrefabAsset::Place>(none));
}

/// `placeAt` for an entry that must be somewhere.
Result<PrefabAsset::Place, std::string> requiredPlace(const Json &json, std::string_view node_key,
                                                      std::string_view bone_key, const NodeNames &nodes,
                                                      usize skeletons, const std::string &what) {
    auto place = placeAt(json, node_key, bone_key, nodes, skeletons, what);
    if (!place) {
        return Err(std::move(place).unwrap_err());
    }
    if (!place.unwrap()) {
        return Err(what + " needs a " + std::string(node_key) + " or a " + std::string(bone_key));
    }
    return Ok(*place.unwrap());
}

/// The node `json` describes as the `index`th, the primitives its renderers draw recorded by renderer index.
Result<PrefabAsset::Node, std::string> parseNode(const Json &json, const NodeNames &nodes, usize index, usize skeletons,
                                                 std::map<std::pair<usize, usize>, Primitive> &primitives) {
    // Names may be empty or repeat, as imported ones do; references then name the node by index.
    const auto named = json.is_object() ? json.find("name") : json.end();
    if (named == json.end() || !named->is_string()) {
        return Err("node " + std::to_string(index) + " needs a name that is a string");
    }
    const std::string name = named->get<std::string>();
    const std::string what = "node " + std::to_string(index) + " '" + name + "'";
    if (auto keys = onlyKeys(
            json, {"name", "parent", "bone", "skeleton", "translation", "rotation", "scale", "linear", "renderers"},
            what);
        !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    PrefabAsset::Node out;
    out.name = name;
    auto parent = placeAt(json, "parent", "bone", nodes, skeletons, what);
    if (!parent) {
        return Err(std::move(parent).unwrap_err());
    }
    if (parent.unwrap()) {
        std::visit([&](const auto &at) { out.parent = at; }, *parent.unwrap());
    }
    auto place = parseTransform(json, what);
    if (!place) {
        return Err(std::move(place).unwrap_err());
    }
    out.parent_from_local = place.unwrap();
    auto renderers = entries(json, "renderers");
    if (!renderers) {
        return Err(what + ": " + renderers.unwrap_err());
    }
    for (const Json &entry : renderers.unwrap()) {
        // Renderer names may be empty, as imported ones are.
        const auto named_renderer = entry.is_object() ? entry.find("name") : entry.end();
        if (named_renderer == entry.end() || !named_renderer->is_string()) {
            return Err(what + " renderer needs a name that is a string");
        }
        const std::string renderer_name = named_renderer->get<std::string>();
        const std::string renderer = what + " renderer '" + renderer_name + "'";
        if (auto keys = onlyKeys(entry, {"name", "mesh", "materials", "skeleton"}, renderer); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        Option<usize> posed_by;
        if (const auto found = entry.find("skeleton"); found != entry.end()) {
            if (!found->is_number_unsigned() || found->get<usize>() >= skeletons) {
                return Err(renderer + " needs a skeleton that is an index into skeletons");
            }
            posed_by = found->get<usize>();
        }
        auto slots = materials(entry, renderer);
        if (!slots) {
            return Err(std::move(slots).unwrap_err());
        }
        asset::AssetId mesh;
        if (const auto found = entry.find("mesh"); found != entry.end() && found->is_object()) {
            if (found->size() != 1) {
                return Err(renderer + " mesh must be an id or an object of one of box, sphere and capsule");
            }
            auto key = primitiveKey(*found, renderer + " mesh");
            if (!key) {
                return Err(std::move(key).unwrap_err());
            }
            auto primitive = parsePrimitive(key.unwrap(), found->at(key.unwrap()), renderer + " mesh");
            if (!primitive) {
                return Err(std::move(primitive).unwrap_err());
            }
            primitives.emplace(std::pair<usize, usize>(index, out.renderers.size()), primitive.unwrap());
        } else {
            auto named = idAt(entry, "mesh", renderer);
            if (!named) {
                return Err(std::move(named).unwrap_err());
            }
            mesh = named.unwrap();
        }
        out.renderers.push_back({renderer_name, std::move(mesh), slots.unwrap(), posed_by});
    }
    return Ok(std::move(out));
}

Result<geometry::SheetGrid, std::string> parseGrid(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"size", "cells", "origin", "axes", "strips", "gap"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    geometry::SheetGrid grid;
    auto size = numbers<2>(json, "size", what);
    auto cells = counts<2>(json, "cells", what);
    if (!size || !cells) {
        return Err(!size ? size.unwrap_err() : cells.unwrap_err());
    }
    grid.size = size.unwrap();
    grid.cells = cells.unwrap();
    if (json.contains("origin")) {
        auto origin = numbers<3>(json, "origin", what);
        if (!origin) {
            return Err(std::move(origin).unwrap_err());
        }
        grid.origin = origin.unwrap();
    }
    if (const auto axes = json.find("axes"); axes != json.end()) {
        if (!axes->is_array() || axes->size() != 2) {
            return Err(what + " needs axes of two of \"x\", \"y\" and \"z\"");
        }
        for (usize k = 0; k < 2; ++k) {
            const Json &axis = (*axes)[k];
            if (!axis.is_string() || axis.get<std::string>().size() != 1 ||
                std::string("xyz").find(axis.get<std::string>()) == std::string::npos) {
                return Err(what + " needs axes of two of \"x\", \"y\" and \"z\"");
            }
            grid.axes[k] = static_cast<u32>(std::string("xyz").find(axis.get<std::string>()));
        }
    }
    if (const auto strips = json.find("strips"); strips != json.end()) {
        if (!positiveCount(*strips)) {
            return Err(what + " needs a positive integer strips");
        }
        grid.strips = static_cast<u32>(strips->get<i64>());
    }
    if (json.contains("gap")) {
        auto gap = number(json, "gap", what);
        if (!gap) {
            return Err(std::move(gap).unwrap_err());
        }
        grid.gap = gap.unwrap();
    }
    return Ok(grid);
}

Result<BoxCells, std::string> parseBox(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"size", "cells", "origin"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    BoxCells box;
    auto size = numbers<3>(json, "size", what);
    auto cells = counts<3>(json, "cells", what);
    if (!size || !cells) {
        return Err(!size ? size.unwrap_err() : cells.unwrap_err());
    }
    box.size = size.unwrap();
    box.cells = cells.unwrap();
    if (json.contains("origin")) {
        auto origin = numbers<3>(json, "origin", what);
        if (!origin) {
            return Err(std::move(origin).unwrap_err());
        }
        box.origin = origin.unwrap();
    }
    return Ok(box);
}

Result<LineSegments, std::string> parseLine(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"from", "to", "segments"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto from = numbers<3>(json, "from", what);
    auto to = numbers<3>(json, "to", what);
    if (!from || !to) {
        return Err(!from ? from.unwrap_err() : to.unwrap_err());
    }
    const auto segments = json.find("segments");
    if (segments == json.end() || !positiveCount(*segments)) {
        return Err(what + " needs a positive integer segments");
    }
    return Ok(LineSegments{from.unwrap(), to.unwrap(), static_cast<u32>(segments->get<i64>())});
}

Result<TetrahedralizedMesh, std::string> parseTetrahedralize(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"mesh", "cell"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto mesh = idAt(json, "mesh", what);
    auto cell = number(json, "cell", what);
    if (!mesh || !cell) {
        return Err(!mesh ? mesh.unwrap_err() : cell.unwrap_err());
    }
    if (!(cell.unwrap() > 0.0)) {
        return Err(what + " needs a positive cell");
    }
    return Ok(TetrahedralizedMesh{mesh.unwrap(), cell.unwrap()});
}

/// The simulation mesh `json` gives, with the kind of deformable it makes.
Result<std::pair<PrefabAsset::SimulationMesh, SimulationSource>, std::string> parseMesh(const Json &json,
                                                                                        const std::string &what) {
    using Kind = PrefabAsset::SimulationMesh;
    if (!json.is_object() || json.size() != 1) {
        return Err(what + " mesh must be an object of one key: triangles, tets, polyline, grid, box, line or "
                          "tetrahedralize");
    }
    const std::string key = json.begin().key();
    const Json &value = json.begin().value();
    const std::string generator = what + " " + key;
    const auto named = [&](Kind kind) -> Result<std::pair<Kind, SimulationSource>, std::string> {
        auto parsed = idAt(json, key, what + " mesh");
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        return Ok(std::pair<Kind, SimulationSource>(kind, parsed.unwrap()));
    };
    const auto made = [&](Kind kind, auto parsed) -> Result<std::pair<Kind, SimulationSource>, std::string> {
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        return Ok(std::pair<Kind, SimulationSource>(kind, parsed.unwrap()));
    };
    if (key == "triangles") {
        return named(Kind::Triangles);
    }
    if (key == "tets") {
        return named(Kind::Tets);
    }
    if (key == "polyline") {
        return named(Kind::Polyline);
    }
    if (key == "grid") {
        return made(Kind::Triangles, parseGrid(value, generator));
    }
    if (key == "box") {
        return made(Kind::Tets, parseBox(value, generator));
    }
    if (key == "line") {
        return made(Kind::Polyline, parseLine(value, generator));
    }
    if (key == "tetrahedralize") {
        return made(Kind::Tets, parseTetrahedralize(value, generator));
    }
    return Err(what + " mesh '" + key + "' is none of triangles, tets, polyline, grid, box, line and tetrahedralize");
}

Result<DeformableSurface, std::string> parseSurface(const Json &json, const std::string &what) {
    DeformableSurface surface;
    const auto found = json.find("surface");
    if (found == json.end()) {
        return Ok(std::move(surface));
    }
    const std::string where = what + " surface";
    if (auto keys = onlyKeys(*found, {"materials", "radius"}, where); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto slots = materials(*found, where);
    if (!slots) {
        return Err(std::move(slots).unwrap_err());
    }
    surface.materials = slots.unwrap();
    if (found->contains("radius")) {
        auto radius = number(*found, "radius", where);
        if (!radius) {
            return Err(std::move(radius).unwrap_err());
        }
        surface.radius = radius.unwrap();
    }
    return Ok(std::move(surface));
}

template <typename T> Result<asset::AssetHandle<T>, std::string> load(const asset::AssetId &id) {
    auto loaded = asset::AssetService::load<T>(id);
    if (!loaded) {
        return Err("cannot load " + id.string() + ": " + loaded.unwrap_err());
    }
    return loaded;
}

/// The points and triangles a mesh asset draws.
Result<geometry::UvSurface, std::string> pointsOf(const MeshAsset &mesh, const std::string &what) {
    if (mesh.skin) {
        return Err(what + " is skinned, which no deformable carries");
    }
    const std::shared_ptr<const geometry::SurfaceMesh> surface = render::geometryMesh(mesh.geometry);
    if (surface == nullptr) {
        return Err(what + " is not made of a surface mesh");
    }
    return Ok(geometry::pointSurface(*surface));
}

/// Writes `surface` as the mesh asset `id` and returns the points it draws, positions rounded as stored.
Result<geometry::UvSurface, std::string> writeSurface(CookWriter &writer, const asset::AssetId &id,
                                                      const geometry::UvSurface &surface) {
    auto mesh = geometry::surfaceMesh(surface);
    if (!mesh) {
        return Err(id.string() + ": " + mesh.unwrap_err());
    }
    auto geometry = buildGeometry(std::move(mesh).unwrap());
    if (!geometry) {
        return Err(id.string() + ": " + geometry.unwrap_err());
    }
    MeshAsset asset;
    asset.geometry = std::move(geometry).unwrap();
    auto points = pointsOf(asset, id.string());
    if (!points) {
        return points;
    }
    if (auto written = writer.write(id, asset); !written) {
        return Err(std::move(written).unwrap_err());
    }
    return points;
}

/// A deformable's simulation mesh in hand: a cloth's points and triangles, a solid's tets or a rod's strands.
using Simulated = std::variant<geometry::UvSurface, geometry::TetMesh, geometry::Polyline>;

template <typename T, typename Asset>
Result<Simulated, std::string> written(CookWriter &writer, const asset::AssetId &id, Result<T, std::string> made) {
    if (!made) {
        return Err(std::move(made).unwrap_err());
    }
    Asset asset;
    if constexpr (std::is_same_v<T, geometry::TetMesh>) {
        asset.mesh = made.unwrap();
    } else {
        asset.line = made.unwrap();
    }
    if (auto put = writer.write(id, asset); !put) {
        return Err(std::move(put).unwrap_err());
    }
    return Ok(Simulated(std::move(made).unwrap()));
}

Result<Simulated, std::string> simulationMesh(CookWriter &writer, PrefabAsset::Deformable &deformable,
                                              const SimulationSource &source, LeafNames &mesh_leaves) {
    using Kind = PrefabAsset::SimulationMesh;
    if (const auto *named = std::get_if<asset::AssetId>(&source)) {
        deformable.mesh = *named;
        switch (deformable.kind) {
        case Kind::Triangles: {
            auto mesh = writer.sources().cookedMesh(*named);
            if (!mesh) {
                return Err(std::move(mesh).unwrap_err());
            }
            auto points = pointsOf(*mesh.unwrap(), named->string());
            if (!points) {
                return Err(std::move(points).unwrap_err());
            }
            return Ok(Simulated(std::move(points).unwrap()));
        }
        case Kind::Tets: {
            auto mesh = load<TetMeshAsset>(*named);
            if (!mesh) {
                return Err(std::move(mesh).unwrap_err());
            }
            return Ok(Simulated(*mesh.unwrap()->mesh));
        }
        case Kind::Polyline: {
            auto line = load<PolylineAsset>(*named);
            if (!line) {
                return Err(std::move(line).unwrap_err());
            }
            return Ok(Simulated(*line.unwrap()->line));
        }
        }
        return Err(std::string("a simulation mesh of an unknown kind"));
    }
    const asset::AssetId id = writer.part("meshes", mesh_leaves.take(deformable.name, "deformable"));
    deformable.mesh = id;
    if (const auto *grid = std::get_if<geometry::SheetGrid>(&source)) {
        auto sheet = geometry::gridSheet(*grid);
        if (!sheet) {
            return Err(std::move(sheet).unwrap_err());
        }
        auto points = writeSurface(writer, id, sheet.unwrap());
        if (!points) {
            return Err(std::move(points).unwrap_err());
        }
        return Ok(Simulated(std::move(points).unwrap()));
    }
    if (const auto *box = std::get_if<BoxCells>(&source)) {
        return written<geometry::TetMesh, TetMeshAsset>(writer, id,
                                                        geometry::boxTets(box->size, box->cells, box->origin));
    }
    if (const auto *line = std::get_if<LineSegments>(&source)) {
        return written<geometry::Polyline, PolylineAsset>(writer, id,
                                                          geometry::linePolyline(line->from, line->to, line->segments));
    }
    const auto &carved = std::get<TetrahedralizedMesh>(source);
    auto mesh = writer.sources().cookedMesh(carved.mesh);
    if (!mesh) {
        return Err(std::move(mesh).unwrap_err());
    }
    auto surface = pointsOf(*mesh.unwrap(), carved.mesh.string());
    if (!surface) {
        return Err(std::move(surface).unwrap_err());
    }
    const geometry::UvSurface &closed = surface.unwrap();
    return written<geometry::TetMesh, TetMeshAsset>(
        writer, id, geometry::tetrahedralize(closed.positions, closed.triangles, carved.cell, closed.positions));
}

geometry::SurfaceMesh primitiveMesh(const Primitive &primitive) {
    if (const auto *box = std::get_if<geometry::Box3f>(&primitive)) {
        return geometry::boxMesh(box->size());
    }
    if (const auto *sphere = std::get_if<geometry::Sphere3f>(&primitive)) {
        return geometry::sphereMesh(sphere->radius());
    }
    const auto &capsule = std::get<geometry::Capsule3f>(primitive);
    geometry::SurfaceMesh mesh = geometry::capsuleMesh(capsule.length(), capsule.radius());
    std::vector<Eigen::Vector3f> &positions =
        mesh.attributes().writable(geometry::attributes::position).expect("a mesh has positions").get();
    for (Eigen::Vector3f &position : positions) {
        position = Eigen::Vector3f(position.x(), -position.z(), position.y());
    }
    return mesh;
}

/// The points each primitive renderer draws, by node and renderer index.
using DrawnPrimitives = std::map<std::pair<usize, usize>, geometry::UvSurface>;

Result<DrawnPrimitives, std::string> cookPrimitives(CookWriter &writer, PrefabAsset &prefab,
                                                    const std::map<std::pair<usize, usize>, Primitive> &primitives,
                                                    LeafNames &mesh_leaves) {
    DrawnPrimitives drawn;
    for (const auto &[at, primitive] : primitives) {
        PrefabAsset::Renderer &renderer = prefab.nodes[at.first].renderers[at.second];
        const std::string what = "node '" + prefab.nodes[at.first].name + "' renderer '" + renderer.name + "'";
        auto geometry = buildGeometry(primitiveMesh(primitive));
        if (!geometry) {
            return Err(what + ": " + geometry.unwrap_err());
        }
        MeshAsset asset;
        asset.geometry = std::move(geometry).unwrap();
        auto points = pointsOf(asset, what);
        if (!points) {
            return Err(std::move(points).unwrap_err());
        }
        renderer.mesh = writer.part("meshes", mesh_leaves.take(renderer.name, "renderer"));
        if (auto written = writer.write(renderer.mesh, asset); !written) {
            return Err(std::move(written).unwrap_err());
        }
        drawn.emplace(at, std::move(points).unwrap());
    }
    return Ok(std::move(drawn));
}

Result<Unit, std::string> cookDeformable(CookWriter &writer, PrefabAsset &prefab, usize index,
                                         const SimulationSource &source, const DeformableSurface &surface,
                                         const DrawnPrimitives &primitives, LeafNames &mesh_leaves,
                                         LeafNames &derived_leaves) {
    PrefabAsset::Deformable &deformable = prefab.deformables[index];
    auto simulated = simulationMesh(writer, deformable, source, mesh_leaves);
    if (!simulated) {
        return Err(std::move(simulated).unwrap_err());
    }
    const Simulated &mesh = simulated.unwrap();
    const auto *sheet = std::get_if<geometry::UvSurface>(&mesh);
    const auto *tets = std::get_if<geometry::TetMesh>(&mesh);
    const auto *line = std::get_if<geometry::Polyline>(&mesh);
    auto derivation = sheet != nullptr  ? physics::deriveCloth(sheet->positions, sheet->triangles)
                      : tets != nullptr ? physics::deriveSolid(*tets)
                                        : physics::deriveRod(*line);
    if (!derivation) {
        return Err(std::move(derivation).unwrap_err());
    }

    PrefabAsset::Node &node = prefab.nodes[deformable.node];
    std::vector<geometry::UvSurface> drawn;
    if (node.renderers.empty()) {
        geometry::UvSurface generated;
        if (sheet != nullptr) {
            generated = geometry::twoSided(*sheet);
        } else if (tets != nullptr) {
            generated = geometry::boundarySurface(*tets);
        } else {
            if (!surface.radius) {
                return Err(std::string("a rod's node without renderers needs a surface radius to draw its tube"));
            }
            auto tube = geometry::tubeSurface(*line, *surface.radius);
            if (!tube) {
                return Err(std::move(tube).unwrap_err());
            }
            generated = std::move(tube).unwrap();
        }
        const asset::AssetId id = writer.part("meshes", mesh_leaves.take(deformable.name + "_surface", "surface"));
        auto points = writeSurface(writer, id, generated);
        if (!points) {
            return Err(std::move(points).unwrap_err());
        }
        drawn.push_back(std::move(points).unwrap());
        node.renderers.push_back({"surface", id, surface.materials, none});
    } else {
        if (!surface.materials.empty() || surface.radius) {
            return Err(std::string("a surface is drawn only at a node without renderers"));
        }
        for (usize slot = 0; slot < node.renderers.size(); ++slot) {
            const PrefabAsset::Renderer &renderer = node.renderers[slot];
            const std::string what = "renderer '" + renderer.name + "'";
            if (renderer.skeleton) {
                return Err(what + " is posed by a skeleton, which no deformable carries");
            }
            if (const auto cooked = primitives.find({deformable.node, slot}); cooked != primitives.end()) {
                drawn.push_back(cooked->second);
                continue;
            }
            auto loaded = writer.sources().cookedMesh(renderer.mesh);
            if (!loaded) {
                return Err(what + ": " + loaded.unwrap_err());
            }
            auto points = pointsOf(*loaded.unwrap(), what);
            if (!points) {
                return Err(std::move(points).unwrap_err());
            }
            drawn.push_back(std::move(points).unwrap());
        }
    }

    physics::DerivedDeformableAsset derived{std::move(derivation).unwrap(),
                                            sheet != nullptr  ? sheet->positions
                                            : tets != nullptr ? tets->positions()
                                                              : line->positions(),
                                            {}};
    for (const geometry::UvSurface &render : drawn) {
        auto embedding = sheet != nullptr  ? physics::embedOnSheet(sheet->positions, sheet->triangles, render)
                         : tets != nullptr ? physics::embedInSolid(*tets, render)
                                           : physics::embedOnRod(*line, render);
        if (!embedding) {
            return Err(std::move(embedding).unwrap_err());
        }
        derived.embeddings.push_back(std::move(embedding).unwrap());
    }
    deformable.derived = writer.part("derived", derived_leaves.take(deformable.name, "deformable"));
    return writer.write(deformable.derived, derived);
}

} // namespace

Result<PrefabDocument, std::string> PrefabDocument::parse(const Json &json) {
    if (auto header =
            asset::checkDocument(json, "prefab", prefab_document_version,
                                 {"schema_version", "type", "id", "import", "skeletons", "animations", "nodes",
                                  "collisions", "bodies", "actuators", "deformables", "attachments", "continua"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    PrefabDocument document;
    auto prefab_id = asset::parseAssetId(json, "id");
    if (!prefab_id) {
        return Err(std::move(prefab_id).unwrap_err());
    }
    document.id = prefab_id.unwrap();
    PrefabAsset &prefab = document.prefab;
    // Skeletons come first, as nodes name their bones, but the node a skeleton is attached to is resolved after the
    // nodes are read.
    auto skeleton_entries = entries(json, "skeletons");
    if (!skeleton_entries) {
        return Err(std::move(skeleton_entries).unwrap_err());
    }
    std::vector<Option<Json>> skeleton_nodes;
    for (const Json &entry : skeleton_entries.unwrap()) {
        const std::string what = "skeleton " + std::to_string(prefab.skeletons.size());
        if (auto keys = onlyKeys(entry, {"skeleton", "node", "self_collision"}, what); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto skeleton = idAt(entry, "skeleton", what);
        if (!skeleton) {
            return Err(std::move(skeleton).unwrap_err());
        }
        PrefabAsset::Skeleton &added = prefab.skeletons.emplace_back();
        added.skeleton = skeleton.unwrap();
        if (const auto found = entry.find("self_collision"); found != entry.end()) {
            if (!found->is_boolean()) {
                return Err(what + " needs a self_collision that is true or false");
            }
            added.self_collision = found->get<bool>();
        }
        skeleton_nodes.push_back(entry.contains("node") ? Option<Json>(Json{{"node", entry.at("node")}})
                                                        : Option<Json>(none));
    }
    auto animation_entries = entries(json, "animations");
    if (!animation_entries) {
        return Err(std::move(animation_entries).unwrap_err());
    }
    for (usize index = 0; index < animation_entries.unwrap().size(); ++index) {
        auto animation = idAt(Json{{"animation", animation_entries.unwrap()[index]}}, "animation",
                              "animation " + std::to_string(index));
        if (!animation) {
            return Err(std::move(animation).unwrap_err());
        }
        prefab.animations.push_back(animation.unwrap());
    }

    NodeNames nodes;
    auto node_entries = entries(json, "nodes");
    if (!node_entries) {
        return Err(std::move(node_entries).unwrap_err());
    }
    for (const Json &entry : node_entries.unwrap()) {
        auto parsed = parseNode(entry, nodes, prefab.nodes.size(), prefab.skeletons.size(), document.primitives);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        nodes.add(parsed.unwrap().name);
        prefab.nodes.push_back(std::move(parsed).unwrap());
    }
    for (usize index = 0; index < skeleton_nodes.size(); ++index) {
        if (skeleton_nodes[index]) {
            auto at = node(nodes, *skeleton_nodes[index], "node", "skeleton " + std::to_string(index));
            if (!at) {
                return Err(std::move(at).unwrap_err());
            }
            prefab.skeletons[index].node = at.unwrap();
        }
    }

    auto collisions = entries(json, "collisions");
    if (!collisions) {
        return Err(std::move(collisions).unwrap_err());
    }
    for (const Json &entry : collisions.unwrap()) {
        auto name = text(entry, "name", "a collision");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        const std::string what = "collision '" + name.unwrap() + "'";
        if (auto keys = onlyKeys(entry, {"name", "node", "bone", "skeleton", "collider", "groups", "mask"}, what);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto at = requiredPlace(entry, "node", "bone", nodes, prefab.skeletons.size(), what);
        if (!at) {
            return Err(std::move(at).unwrap_err());
        }
        physics::CollisionFilter filter;
        for (auto [key, bits] : {std::make_pair("groups", &filter.groups), std::make_pair("mask", &filter.mask)}) {
            if (const auto found = entry.find(key); found != entry.end()) {
                if (!found->is_number_unsigned() || found->get<u64>() > std::numeric_limits<u32>::max()) {
                    return Err(what + " needs " + key + " of 32 bits");
                }
                *bits = found->get<u32>();
            }
        }
        asset::AssetId collider;
        if (const auto found = entry.find("collider"); found != entry.end() && found->is_object()) {
            auto shapes = parseShapes(*found, what);
            if (!shapes) {
                return Err(std::move(shapes).unwrap_err());
            }
            document.colliders.emplace(prefab.collisions.size(), std::move(shapes).unwrap());
        } else {
            auto named = idAt(entry, "collider", what);
            if (!named) {
                return Err(std::move(named).unwrap_err());
            }
            collider = named.unwrap();
        }
        prefab.collisions.push_back({name.unwrap(), at.unwrap(), std::move(collider), filter});
    }

    auto bodies = entries(json, "bodies");
    if (!bodies) {
        return Err(std::move(bodies).unwrap_err());
    }
    for (const Json &entry : bodies.unwrap()) {
        if (auto keys = onlyKeys(entry, {"node", "bone", "skeleton", "body", "inertia"}, "a body"); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto at = requiredPlace(entry, "node", "bone", nodes, prefab.skeletons.size(), "a body");
        if (!at) {
            return Err(std::move(at).unwrap_err());
        }
        PrefabAsset::Body body{at.unwrap(), none};
        if (entry.contains("body")) {
            auto explicit_mass = idAt(entry, "body", "a body");
            if (!explicit_mass) {
                return Err(std::move(explicit_mass).unwrap_err());
            }
            body.body = explicit_mass.unwrap();
        }
        if (entry.contains("inertia")) {
            if (entry.contains("body")) {
                return Err(std::string("a body gives both a body and an inertia"));
            }
            auto inertia = parseInertia(entry.at("inertia"), "a body's inertia");
            if (!inertia) {
                return Err(std::move(inertia).unwrap_err());
            }
            document.bodies.emplace(prefab.bodies.size(), inertia.unwrap());
        }
        prefab.bodies.push_back(std::move(body));
    }

    auto actuators = entries(json, "actuators");
    if (!actuators) {
        return Err(std::move(actuators).unwrap_err());
    }
    for (const Json &entry : actuators.unwrap()) {
        auto name = text(entry, "name", "an actuator");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        const std::string what = "actuator '" + name.unwrap() + "'";
        if (auto keys = onlyKeys(entry, {"name", "skeleton", "joint", "motor", "gear", "control_range"}, what); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto joint = boneAt(entry, "joint", prefab.skeletons.size(), what);
        auto motor = idAt(entry, "motor", what);
        auto gear = numberOr(entry, "gear", 1.0, what);
        if (!joint || !motor || !gear) {
            return Err(!joint ? joint.unwrap_err() : !motor ? motor.unwrap_err() : gear.unwrap_err());
        }
        PrefabAsset::Actuator actuator{name.unwrap(),  joint.unwrap().skeleton, joint.unwrap().bone,
                                       motor.unwrap(), gear.unwrap(),           none};
        if (entry.contains("control_range")) {
            auto range = interval(entry, "control_range", what);
            if (!range) {
                return Err(std::move(range).unwrap_err());
            }
            actuator.control_range = range.unwrap();
        }
        prefab.actuators.push_back(std::move(actuator));
    }

    std::map<std::string, usize> deformables;
    auto deformable_entries = entries(json, "deformables");
    if (!deformable_entries) {
        return Err(std::move(deformable_entries).unwrap_err());
    }
    for (const Json &entry : deformable_entries.unwrap()) {
        auto name = text(entry, "name", "a deformable");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        const std::string what = "deformable '" + name.unwrap() + "'";
        if (auto keys =
                onlyKeys(entry, {"name", "node", "material", "mesh", "mass", "drag", "self_contact", "surface"}, what);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto at = node(nodes, entry, "node", what);
        auto material = idAt(entry, "material", what);
        if (!at || !material) {
            return Err(!at ? at.unwrap_err() : material.unwrap_err());
        }
        if (!entry.contains("mesh")) {
            return Err(what + " needs a mesh");
        }
        auto mesh = parseMesh(entry.at("mesh"), what);
        auto surface = parseSurface(entry, what);
        if (!mesh || !surface) {
            return Err(!mesh ? mesh.unwrap_err() : surface.unwrap_err());
        }
        PrefabAsset::Deformable deformable;
        deformable.name = name.unwrap();
        deformable.node = at.unwrap();
        deformable.kind = mesh.unwrap().first;
        deformable.material = material.unwrap();
        if (entry.contains("mass")) {
            auto mass = number(entry, "mass", what);
            if (!mass) {
                return Err(std::move(mass).unwrap_err());
            }
            deformable.mass = mass.unwrap();
        }
        if (entry.contains("drag")) {
            auto drag = number(entry, "drag", what);
            if (!drag) {
                return Err(std::move(drag).unwrap_err());
            }
            deformable.drag = drag.unwrap();
        }
        if (entry.contains("self_contact")) {
            if (!entry.at("self_contact").is_boolean()) {
                return Err(what + " needs a self_contact that is true or false");
            }
            deformable.self_contact = entry.at("self_contact").get<bool>();
        }
        deformables.emplace(deformable.name, prefab.deformables.size());
        prefab.deformables.push_back(std::move(deformable));
        document.sources.push_back(mesh.unwrap().second);
        document.surfaces.push_back(surface.unwrap());
    }

    auto attachments = entries(json, "attachments");
    if (!attachments) {
        return Err(std::move(attachments).unwrap_err());
    }
    for (const Json &entry : attachments.unwrap()) {
        auto name = text(entry, "name", "an attachment");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        const std::string what = "attachment '" + name.unwrap() + "'";
        if (auto keys =
                onlyKeys(entry, {"name", "deformable", "low", "high", "to", "to_bone", "skeleton", "stiffness"}, what);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto held = text(entry, "deformable", what);
        if (!held) {
            return Err(std::move(held).unwrap_err());
        }
        const auto found = deformables.find(held.unwrap());
        if (found == deformables.end()) {
            return Err(what + " holds deformable '" + held.unwrap() + "', which does not exist");
        }
        auto low = numbers<3>(entry, "low", what);
        auto high = numbers<3>(entry, "high", what);
        if (!low || !high) {
            return Err(!low ? low.unwrap_err() : high.unwrap_err());
        }
        PrefabAsset::Attachment attachment{name.unwrap(), found->second, low.unwrap(), high.unwrap(), none, 0.0};
        auto to = placeAt(entry, "to", "to_bone", nodes, prefab.skeletons.size(), what);
        if (!to) {
            return Err(std::move(to).unwrap_err());
        }
        attachment.to = to.unwrap();
        if (entry.contains("stiffness")) {
            auto stiffness = number(entry, "stiffness", what);
            if (!stiffness) {
                return Err(std::move(stiffness).unwrap_err());
            }
            attachment.stiffness = stiffness.unwrap();
        }
        prefab.attachments.push_back(std::move(attachment));
    }

    auto continua = entries(json, "continua");
    if (!continua) {
        return Err(std::move(continua).unwrap_err());
    }
    for (const Json &entry : continua.unwrap()) {
        auto name = text(entry, "name", "a continuum");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        const std::string what = "continuum '" + name.unwrap() + "'";
        if (auto keys =
                onlyKeys(entry, {"name", "node", "material", "box", "sphere", "capsule", "velocity", "bed"}, what);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto at = node(nodes, entry, "node", what);
        auto material = idAt(entry, "material", what);
        auto key = primitiveKey(entry, what);
        if (!at || !material || !key) {
            return Err(!at ? at.unwrap_err() : !material ? material.unwrap_err() : key.unwrap_err());
        }
        auto region = parsePrimitive(key.unwrap(), entry.at(key.unwrap()), what);
        if (!region) {
            return Err(std::move(region).unwrap_err());
        }
        PrefabAsset::Continuum continuum{name.unwrap(), at.unwrap(), std::move(region).unwrap(), material.unwrap(),
                                         Eigen::Vector3d::Zero()};
        if (entry.contains("velocity")) {
            auto velocity = numbers<3>(entry, "velocity", what);
            if (!velocity) {
                return Err(std::move(velocity).unwrap_err());
            }
            continuum.velocity = velocity.unwrap();
        }
        if (entry.contains("bed")) {
            if (!entry.at("bed").is_boolean()) {
                return Err(what + " needs a bed that is true or false");
            }
            continuum.bed = entry.at("bed").get<bool>();
        }
        prefab.continua.push_back(std::move(continuum));
    }
    return Ok(std::move(document));
}

Result<PrefabDocument, std::string> PrefabDocument::read(const std::filesystem::path &path) {
    auto json = asset::readDocument(path);
    if (!json) {
        return Err("invalid prefab document " + path.string() + ": " + json.unwrap_err());
    }
    auto document = parse(json.unwrap());
    if (!document) {
        return Err("invalid prefab document " + path.string() + ": " + document.unwrap_err());
    }
    return document;
}

Result<physics::ColliderAsset, std::string> cookCollider(const ColliderRecipe &recipe, const MeshSurfaces &surfaces,
                                                         std::vector<std::string> *warnings) {
    physics::ColliderAsset collider;
    for (const ColliderRecipe::Shape &shape : recipe.shapes) {
        if (const auto *whole = std::get_if<physics::ColliderShape>(&shape.shape)) {
            collider.shapes.push_back({*whole, shape.pose, shape.material});
            continue;
        }
        const MeshShape &made = std::get<MeshShape>(shape.shape);
        auto surface = surfaces(made.mesh);
        if (!surface) {
            return Err("mesh " + made.mesh.string() + ": " + surface.unwrap_err());
        }
        if (made.kind == MeshShape::Kind::Hull) {
            std::vector<Eigen::Vector3d> points;
            for (const Eigen::Vector3f &position : surface.unwrap().positions()) {
                points.push_back(position.cast<f64>());
            }
            if (points.size() < 4) {
                return Err("mesh " + made.mesh.string() + " has fewer than 4 vertices, which bound no volume");
            }
            collider.shapes.push_back(
                {physics::ColliderShape(geometry::ConvexHullf(geometry::QuickHull(points).generate())), shape.pose,
                 shape.material});
            continue;
        }
        geometry::AxisAlignedBound3f bound;
        for (const Eigen::Vector3f &position : surface.unwrap().positions()) {
            bound.Union(position);
        }
        geometry::ConvexDecomposition options;
        options.min_thickness =
            made.min_thickness.value_or(std::max(1e-3, 1e-2 * static_cast<f64>(bound.sizes().maxCoeff())));
        auto pieces = geometry::convexDecompose(surface.unwrap(), options);
        if (!pieces) {
            return Err("mesh " + made.mesh.string() + ": " + pieces.unwrap_err());
        }
        if (pieces.unwrap().thickened && warnings != nullptr) {
            warnings->push_back("mesh " + made.mesh.string() + " is flat; it is thickened to " +
                                std::to_string(*pieces.unwrap().thickened) + " m");
        }
        for (geometry::ConvexHullf &hull : pieces.unwrap().hulls) {
            collider.shapes.push_back({physics::ColliderShape(std::move(hull)), shape.pose, shape.material});
        }
    }
    if (auto valid = collider.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(collider));
}

Result<nlohmann::ordered_json, std::string> colliderJson(const ColliderRecipe &recipe) {
    OrderedJson shapes = OrderedJson::array();
    for (const ColliderRecipe::Shape &shape : recipe.shapes) {
        OrderedJson entry = OrderedJson::object();
        if (const auto *made = std::get_if<MeshShape>(&shape.shape)) {
            OrderedJson value = {{"mesh", made->mesh.string()}};
            if (made->min_thickness) {
                value["min_thickness"] = *made->min_thickness;
            }
            entry[made->kind == MeshShape::Kind::Hull ? "convex_hull" : "convex_decomposition"] = std::move(value);
        } else {
            const physics::ColliderShape &whole = std::get<physics::ColliderShape>(shape.shape);
            if (const auto *box = std::get_if<geometry::Box3f>(&whole)) {
                entry["box"] = {{"size", array(Eigen::Vector3d(box->size().cast<f64>()))}};
            } else if (const auto *sphere = std::get_if<geometry::Sphere3f>(&whole)) {
                entry["sphere"] = {{"radius", sphere->radius()}};
            } else if (const auto *capsule = std::get_if<geometry::Capsule3f>(&whole)) {
                entry["capsule"] = {{"length", capsule->length()}, {"radius", capsule->radius()}};
            } else if (const auto *cylinder = std::get_if<geometry::Cylinderf>(&whole)) {
                entry["cylinder"] = {{"length", cylinder->length()}, {"radius", cylinder->radius()}};
            } else if (std::holds_alternative<geometry::PlaneSurface3f>(whole)) {
                entry["plane"] = OrderedJson::object();
            } else {
                return Err(std::string("a computed collider shape has no document form; give the mesh it is made of"));
            }
        }
        writeTransform(entry, SpaceTransform(shape.pose));
        if (shape.material) {
            entry["material"] = shape.material->string();
        }
        shapes.push_back(std::move(entry));
    }
    return Ok(OrderedJson{{"shapes", std::move(shapes)}});
}

Result<Unit, std::string> cookPrefab(const PrefabDocument &document, CookWriter &writer) {
    PrefabAsset prefab = document.prefab;
    LeafNames mesh_leaves;
    LeafNames collider_leaves;
    LeafNames derived_leaves;
    // Mesh shapes are made from the sources of the meshes the document names (`CookSources::surface`).
    const MeshSurfaces surfaces = [&writer](const asset::AssetId &mesh) { return writer.sources().surface(mesh); };
    for (const auto &[index, recipe] : document.colliders) {
        PrefabAsset::Collision &collision = prefab.collisions[index];
        std::vector<std::string> warnings;
        auto collider = cookCollider(recipe, surfaces, &warnings);
        if (!collider) {
            return Err(document.id.string() + ": collision '" + collision.name + "': " + collider.unwrap_err());
        }
        for (std::string &warning : warnings) {
            writer.warn("collision '" + collision.name + "': " + warning);
        }
        collision.collider = writer.part("colliders", collider_leaves.take(collision.name, "collision"));
        if (auto written = writer.write(collision.collider, collider.unwrap()); !written) {
            return Err(document.id.string() + ": collision '" + collision.name + "': " + written.unwrap_err());
        }
    }
    LeafNames body_leaves;
    for (const auto &[index, body] : document.bodies) {
        PrefabAsset::Body &placed = prefab.bodies[index];
        const asset::AssetId id = writer.part("bodies", body_leaves.take("body" + std::to_string(index), "body"));
        if (auto written = writer.write(id, body); !written) {
            return Err(document.id.string() + ": body " + std::to_string(index) + ": " + written.unwrap_err());
        }
        placed.body = id;
    }
    auto primitives = cookPrimitives(writer, prefab, document.primitives, mesh_leaves);
    if (!primitives) {
        return Err(document.id.string() + ": " + primitives.unwrap_err());
    }
    for (usize index = 0; index < prefab.deformables.size(); ++index) {
        if (auto cooked = cookDeformable(writer, prefab, index, document.sources[index], document.surfaces[index],
                                         primitives.unwrap(), mesh_leaves, derived_leaves);
            !cooked) {
            return Err(document.id.string() + ": deformable '" + prefab.deformables[index].name +
                       "': " + cooked.unwrap_err());
        }
    }
    return writer.write(writer.id(), prefab);
}

CookKind prefabCookKind() {
    CookKind kind;
    kind.manifest_suffix = prefab_manifest_suffix;
    kind.type = "prefab";
    kind.outputs = {
        {ArtifactType<physics::ColliderAsset>::extension, readArtifactHash<physics::ColliderAsset>},
        {ArtifactType<physics::BodyAsset>::extension, readArtifactHash<physics::BodyAsset>},
        {ArtifactType<TetMeshAsset>::extension, readArtifactHash<TetMeshAsset>},
        {ArtifactType<PolylineAsset>::extension, readArtifactHash<PolylineAsset>},
        {ArtifactType<physics::DerivedDeformableAsset>::extension, readArtifactHash<physics::DerivedDeformableAsset>}};
    kind.parse = [](const std::filesystem::path &manifest_path,
                    const CookSources &sources) -> Result<CookJob, std::string> {
        auto document = PrefabDocument::read(manifest_path);
        if (!document) {
            return Err(std::move(document).unwrap_err());
        }
        CookJob job;
        job.id = document.unwrap().id;
        job.manifest_path = manifest_path;
        // The meshes the cook reads from their Layer 2 sources: those colliders are cut from and deformables simulate
        // or embed. A change to one recooks the prefab.
        const PrefabDocument &parsed = document.unwrap();
        std::vector<asset::AssetId> read;
        for (const auto &[index, recipe] : parsed.colliders) {
            for (const ColliderRecipe::Shape &shape : recipe.shapes) {
                if (const auto *made = std::get_if<MeshShape>(&shape.shape)) {
                    read.push_back(made->mesh);
                }
            }
        }
        for (usize index = 0; index < parsed.prefab.deformables.size(); ++index) {
            if (const auto *named = std::get_if<asset::AssetId>(&parsed.sources[index])) {
                read.push_back(*named);
            } else if (const auto *carved = std::get_if<TetrahedralizedMesh>(&parsed.sources[index])) {
                read.push_back(carved->mesh);
            }
            for (const PrefabAsset::Renderer &renderer :
                 parsed.prefab.nodes[parsed.prefab.deformables[index].node].renderers) {
                read.push_back(renderer.mesh);
            }
        }
        for (const asset::AssetId &mesh : read) {
            for (std::filesystem::path &file : sources.files(mesh)) {
                job.inputs.push_back(std::move(file));
            }
        }
        job.cook = [document = document.unwrap()](CookWriter &writer) { return cookPrefab(document, writer); };
        return Ok(std::move(job));
    };
    return kind;
}

namespace {

OrderedJson primitiveJson(const physics::ContinuumRegion &region) {
    return std::visit(
        [](const auto &shape) -> OrderedJson {
            using T = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<T, geometry::Box3f>) {
                return {{"box", {{"size", array(Eigen::Vector3d(shape.size().template cast<f64>()))}}}};
            } else if constexpr (std::is_same_v<T, geometry::Sphere3f>) {
                return {{"sphere", {{"radius", shape.radius()}}}};
            } else {
                return {{"capsule", {{"length", shape.length()}, {"radius", shape.radius()}}}};
            }
        },
        region);
}

OrderedJson materialsJson(const std::map<u32, asset::AssetId> &materials) {
    OrderedJson out = OrderedJson::object();
    for (const auto &[slot, material] : materials) {
        out[std::to_string(slot)] = material.string();
    }
    return out;
}

/// Adds the keys naming `bone`: `bone_key`, and `skeleton` unless it is the first.
void putBone(OrderedJson &json, const PrefabAsset::Bone &bone, const char *bone_key) {
    json[bone_key] = bone.bone;
    if (bone.skeleton != 0) {
        json["skeleton"] = bone.skeleton;
    }
}

/// How a document refers to each node: by its name when no other node has it, else by its index.
std::vector<OrderedJson> nodeReferences(const PrefabAsset &prefab) {
    std::map<std::string, usize> uses;
    for (const PrefabAsset::Node &node : prefab.nodes) {
        ++uses[node.name];
    }
    std::vector<OrderedJson> references;
    for (usize index = 0; index < prefab.nodes.size(); ++index) {
        const std::string &name = prefab.nodes[index].name;
        references.push_back(!name.empty() && uses[name] == 1 ? OrderedJson(name) : OrderedJson(index));
    }
    return references;
}

void putPlace(OrderedJson &json, const PrefabAsset::Place &place, const std::vector<OrderedJson> &nodes,
              const char *node_key, const char *bone_key) {
    if (const auto *node = std::get_if<usize>(&place)) {
        json[node_key] = nodes[*node];
    } else {
        putBone(json, std::get<PrefabAsset::Bone>(place), bone_key);
    }
}

} // namespace

Result<nlohmann::ordered_json, std::string> prefabJson(const asset::AssetId &id, const PrefabAsset &prefab,
                                                       const PrefabInlines &inlines) {
    if (auto valid = prefab.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const std::vector<OrderedJson> nodes = nodeReferences(prefab);
    std::string failure;
    OrderedJson json = {{"schema_version", prefab_document_version}, {"type", "prefab"}, {"id", id.string()}};
    const auto list = [&](const char *key, const auto &values, const auto &write) {
        if (!values.empty()) {
            OrderedJson out = OrderedJson::array();
            for (const auto &value : values) {
                out.push_back(write(value));
            }
            json[key] = std::move(out);
        }
    };
    list("skeletons", prefab.skeletons, [&](const PrefabAsset::Skeleton &skeleton) {
        OrderedJson out = {{"skeleton", skeleton.skeleton.string()}};
        if (skeleton.node) {
            out["node"] = nodes[*skeleton.node];
        }
        if (skeleton.self_collision) {
            out["self_collision"] = true;
        }
        return out;
    });
    list("animations", prefab.animations, [](const asset::AssetId &animation) { return animation.string(); });
    list("nodes", prefab.nodes, [&](const PrefabAsset::Node &node) {
        OrderedJson out = {{"name", node.name}};
        if (const auto *parent = std::get_if<usize>(&node.parent)) {
            out["parent"] = nodes[*parent];
        } else if (const auto *bone = std::get_if<PrefabAsset::Bone>(&node.parent)) {
            putBone(out, *bone, "bone");
        }
        writeTransform(out, node.parent_from_local);
        OrderedJson renderers = OrderedJson::array();
        for (const PrefabAsset::Renderer &renderer : node.renderers) {
            OrderedJson entry = {{"name", renderer.name}, {"mesh", renderer.mesh.string()}};
            if (!renderer.materials.empty()) {
                entry["materials"] = materialsJson(renderer.materials);
            }
            if (renderer.skeleton) {
                entry["skeleton"] = *renderer.skeleton;
            }
            renderers.push_back(std::move(entry));
        }
        if (!renderers.empty()) {
            out["renderers"] = std::move(renderers);
        }
        return out;
    });
    list("collisions", prefab.collisions, [&](const PrefabAsset::Collision &collision) {
        OrderedJson out = {{"name", collision.name}};
        putPlace(out, collision.at, nodes, "node", "bone");
        if (const auto inlined = inlines.colliders.find(collision.collider.string());
            inlined != inlines.colliders.end()) {
            auto shapes = colliderJson(inlined->second);
            if (!shapes) {
                failure = "collision '" + collision.name + "': " + shapes.unwrap_err();
            } else {
                out["collider"] = std::move(shapes).unwrap();
            }
        } else {
            out["collider"] = collision.collider.string();
        }
        const physics::CollisionFilter defaults;
        if (collision.filter.groups != defaults.groups) {
            out["groups"] = collision.filter.groups;
        }
        if (collision.filter.mask != defaults.mask) {
            out["mask"] = collision.filter.mask;
        }
        return out;
    });
    list("bodies", prefab.bodies, [&](const PrefabAsset::Body &body) {
        OrderedJson out = OrderedJson::object();
        putPlace(out, body.at, nodes, "node", "bone");
        if (const auto inlined = body.body ? inlines.bodies.find(body.body->string()) : inlines.bodies.end();
            inlined != inlines.bodies.end()) {
            const physics::BodyInertia &inertia = inlined->second.inertia;
            OrderedJson rotational = OrderedJson::array();
            for (Eigen::Index row = 0; row < 3; ++row) {
                rotational.push_back(array(Eigen::Vector3d(inertia.rotational.row(row).transpose())));
            }
            out["inertia"] = {{"mass", inertia.mass}, {"center", array(inertia.center)}, {"rotational", rotational}};
        } else if (body.body) {
            out["body"] = body.body->string();
        }
        return out;
    });
    list("actuators", prefab.actuators, [&](const PrefabAsset::Actuator &actuator) {
        OrderedJson out = {{"name", actuator.name}};
        putBone(out, {actuator.skeleton, actuator.joint}, "joint");
        out["motor"] = actuator.motor.string();
        if (actuator.gear != 1.0) {
            out["gear"] = actuator.gear;
        }
        if (actuator.control_range) {
            out["control_range"] = intervalJson(*actuator.control_range);
        }
        return out;
    });
    const auto kindKey = [](PrefabAsset::SimulationMesh kind) {
        return kind == PrefabAsset::SimulationMesh::Triangles ? "triangles"
               : kind == PrefabAsset::SimulationMesh::Tets    ? "tets"
                                                              : "polyline";
    };
    list("deformables", prefab.deformables, [&](const PrefabAsset::Deformable &deformable) {
        OrderedJson out = {{"name", deformable.name},
                           {"node", nodes[deformable.node]},
                           {"material", deformable.material.string()},
                           {"mesh", {{kindKey(deformable.kind), deformable.mesh.string()}}}};
        if (deformable.mass) {
            out["mass"] = *deformable.mass;
        }
        if (deformable.drag != 0.0) {
            out["drag"] = deformable.drag;
        }
        if (deformable.self_contact) {
            out["self_contact"] = true;
        }
        return out;
    });
    list("attachments", prefab.attachments, [&](const PrefabAsset::Attachment &attachment) {
        OrderedJson out = {{"name", attachment.name},
                           {"deformable", prefab.deformables[attachment.deformable].name},
                           {"low", array(attachment.low)},
                           {"high", array(attachment.high)}};
        if (attachment.to) {
            putPlace(out, *attachment.to, nodes, "to", "to_bone");
        }
        if (attachment.stiffness != 0.0) {
            out["stiffness"] = attachment.stiffness;
        }
        return out;
    });
    list("continua", prefab.continua, [&](const PrefabAsset::Continuum &continuum) {
        OrderedJson out = {
            {"name", continuum.name}, {"node", nodes[continuum.node]}, {"material", continuum.material.string()}};
        out.update(primitiveJson(continuum.region));
        if (!continuum.velocity.isZero(0.0)) {
            out["velocity"] = array(continuum.velocity);
        }
        if (continuum.bed) {
            out["bed"] = true;
        }
        return out;
    });
    if (!failure.empty()) {
        return Err(std::move(failure));
    }
    return Ok(std::move(json));
}

} // namespace vernon
