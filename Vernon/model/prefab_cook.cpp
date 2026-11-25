#include "model/prefab_cook.h"

#include "asset/asset_document.h"
#include "asset/asset_service.h"
#include "geometry/algorithm/tetrahedralize.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/mesh_build.h"
#include "model/model_artifact.h"
#include "physics/deformable_derivation.h"
#include "render/scene/mesh_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <type_traits>
#include <utility>

namespace vernon {
namespace {

using Json = nlohmann::json;

constexpr i64 prefab_document_version = 1;

Result<Unit, std::string> onlyKeys(const Json &json, std::initializer_list<std::string_view> keys,
                                   const std::string &what) {
    if (!json.is_object()) {
        return Err(what + " must be an object");
    }
    for (const auto &[key, value] : json.items()) {
        if (std::find(keys.begin(), keys.end(), key) == keys.end()) {
            return Err(what + " has an unknown key '" + key + "'");
        }
    }
    return Ok(unit);
}

/// The entries of the optional array `json[key]`.
Result<std::vector<Json>, std::string> entries(const Json &json, std::string_view key) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(std::vector<Json>{});
    }
    if (!found->is_array()) {
        return Err(std::string(key) + " must be an array");
    }
    return Ok(std::vector<Json>(found->begin(), found->end()));
}

Result<std::string, std::string> text(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    if (found == json.end() || !found->is_string() || found->get<std::string>().empty()) {
        return Err(what + " needs a " + std::string(key) + " that is a nonempty string");
    }
    return Ok(found->get<std::string>());
}

Result<asset::AssetId, std::string> idAt(const Json &json, std::string_view key, const std::string &what) {
    auto parsed = asset::parseAssetId(json, key);
    if (!parsed) {
        return Err(what + ": " + parsed.unwrap_err());
    }
    return parsed;
}

Result<f64, std::string> number(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    if (found == json.end() || !found->is_number() || !std::isfinite(found->get<f64>())) {
        return Err(what + " needs a finite number " + std::string(key));
    }
    return Ok(found->get<f64>());
}

template <int N>
Result<Eigen::Matrix<f64, N, 1>, std::string> numbers(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    const auto fail = [&] {
        return Err(what + " needs " + std::string(key) + " of " + std::to_string(N) + " numbers");
    };
    if (found == json.end() || !found->is_array() || found->size() != static_cast<usize>(N)) {
        return fail();
    }
    Eigen::Matrix<f64, N, 1> out;
    for (int k = 0; k < N; ++k) {
        const Json &value = (*found)[static_cast<usize>(k)];
        if (!value.is_number() || !std::isfinite(value.get<f64>())) {
            return fail();
        }
        out[k] = value.get<f64>();
    }
    return Ok(out);
}

bool positiveCount(const Json &value) {
    return value.is_number_integer() && value.get<i64>() > 0 && value.get<i64>() <= 0xFFFFFFFFLL;
}

template <usize N>
Result<std::array<u32, N>, std::string> counts(const Json &json, std::string_view key, const std::string &what) {
    const auto found = json.find(key);
    const auto fail = [&] {
        return Err(what + " needs " + std::string(key) + " of " + std::to_string(N) + " positive integers");
    };
    if (found == json.end() || !found->is_array() || found->size() != N) {
        return fail();
    }
    std::array<u32, N> out{};
    for (usize k = 0; k < N; ++k) {
        const Json &value = (*found)[k];
        if (!positiveCount(value)) {
            return fail();
        }
        out[k] = static_cast<u32>(value.get<i64>());
    }
    return Ok(out);
}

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

/// The index of the node `json[key]` names.
Result<usize, std::string> node(const std::map<std::string, usize> &nodes, const Json &json, std::string_view key,
                                const std::string &what) {
    auto name = text(json, key, what);
    if (!name) {
        return Err(std::move(name).unwrap_err());
    }
    const auto found = nodes.find(name.unwrap());
    if (found == nodes.end()) {
        return Err(what + " names node '" + name.unwrap() + "', which is not an earlier node");
    }
    return Ok(found->second);
}

/// The optional `translation` and `rotation` (a quaternion `[w, x, y, z]`) of `json`.
Result<utils::RigidTransform<f64, 3>, std::string> parsePlace(const Json &json, const std::string &what) {
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    if (json.contains("translation")) {
        auto parsed = numbers<3>(json, "translation", what);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        translation = parsed.unwrap();
    }
    utils::Rotation<f64, 3> rotation;
    if (json.contains("rotation")) {
        auto parsed = numbers<4>(json, "rotation", what);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        const Eigen::Quaterniond turn(parsed.unwrap()[0], parsed.unwrap()[1], parsed.unwrap()[2], parsed.unwrap()[3]);
        if (!(turn.norm() > 0.0)) {
            return Err(what + " needs a nonzero rotation quaternion");
        }
        auto made = utils::Rotation<f64, 3>::from(turn.normalized().toRotationMatrix());
        if (!made) {
            return Err(what + " has a rotation that is not one");
        }
        rotation = made.unwrap();
    }
    auto place = utils::RigidTransform<f64, 3>::from(rotation, translation);
    if (!place) {
        return Err(what + " has a transform that is not rigid");
    }
    return Ok(place.unwrap());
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

Result<physics::ColliderAsset, std::string> parseShapes(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"shapes"}, what + " collider"); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    auto shapes = entries(json, "shapes");
    if (!shapes) {
        return Err(what + ": " + shapes.unwrap_err());
    }
    physics::ColliderAsset collider;
    for (usize index = 0; index < shapes.unwrap().size(); ++index) {
        const Json &entry = shapes.unwrap()[index];
        const std::string shape = what + " shape " + std::to_string(index);
        if (auto keys =
                onlyKeys(entry, {"box", "sphere", "capsule", "plane", "translation", "rotation", "material"}, shape);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto pose = parsePlace(entry, shape);
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        Option<physics::ColliderShape> held;
        if (entry.contains("plane")) {
            // A plane is the solid below its frame's xy-plane; it has no size and no renderer mesh.
            for (const std::string_view key : primitive_keys) {
                if (entry.contains(key)) {
                    return Err(shape + " gives both a plane and a " + std::string(key));
                }
            }
            if (!entry.at("plane").is_object() || !entry.at("plane").empty()) {
                return Err(shape + " plane takes no keys");
            }
            held = physics::ColliderShape(geometry::PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()));
        } else {
            auto key = primitiveKey(entry, shape);
            if (!key) {
                return Err(std::move(key).unwrap_err());
            }
            auto primitive = parsePrimitive(key.unwrap(), entry.at(key.unwrap()), shape);
            if (!primitive) {
                return Err(std::move(primitive).unwrap_err());
            }
            held = std::visit([](const auto &value) { return physics::ColliderShape(value); }, primitive.unwrap());
        }
        Option<asset::AssetId> material;
        if (entry.contains("material")) {
            auto parsed = idAt(entry, "material", shape);
            if (!parsed) {
                return Err(std::move(parsed).unwrap_err());
            }
            material = parsed.unwrap();
        }
        collider.shapes.push_back({std::move(*held), pose.unwrap(), std::move(material)});
    }
    if (auto valid = collider.validate(); !valid) {
        return Err(what + ": " + valid.unwrap_err());
    }
    return Ok(std::move(collider));
}

/// The node `json` describes as the `index`th, the primitives its renderers draw recorded by renderer index.
Result<PrefabAsset::Node, std::string> parseNode(const Json &json, const std::map<std::string, usize> &nodes,
                                                 usize index,
                                                 std::map<std::pair<usize, usize>, Primitive> &primitives) {
    auto name = text(json, "name", "a node");
    if (!name) {
        return Err(std::move(name).unwrap_err());
    }
    const std::string what = "node '" + name.unwrap() + "'";
    if (auto keys = onlyKeys(json, {"name", "parent", "translation", "rotation", "renderers"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    PrefabAsset::Node out;
    out.name = name.unwrap();
    if (json.contains("parent")) {
        auto parent = node(nodes, json, "parent", what);
        if (!parent) {
            return Err(std::move(parent).unwrap_err());
        }
        out.parent = parent.unwrap();
    }
    auto place = parsePlace(json, what);
    if (!place) {
        return Err(std::move(place).unwrap_err());
    }
    out.parent_from_local = place.unwrap();
    auto renderers = entries(json, "renderers");
    if (!renderers) {
        return Err(what + ": " + renderers.unwrap_err());
    }
    for (const Json &entry : renderers.unwrap()) {
        auto renderer_name = text(entry, "name", what + " renderer");
        if (!renderer_name) {
            return Err(std::move(renderer_name).unwrap_err());
        }
        const std::string renderer = what + " renderer '" + renderer_name.unwrap() + "'";
        if (auto keys = onlyKeys(entry, {"name", "mesh", "materials"}, renderer); !keys) {
            return Err(std::move(keys).unwrap_err());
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
        out.renderers.push_back({renderer_name.unwrap(), std::move(mesh), slots.unwrap(), none});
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
            auto mesh = load<MeshAsset>(*named);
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
    auto mesh = load<MeshAsset>(carved.mesh);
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
            auto loaded = load<MeshAsset>(renderer.mesh);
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
    if (auto header = asset::checkDocument(json, "prefab", prefab_document_version,
                                           {"schema_version", "type", "id", "nodes", "collisions", "bodies",
                                            "deformables", "attachments", "continua"});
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
    std::map<std::string, usize> nodes;
    auto node_entries = entries(json, "nodes");
    if (!node_entries) {
        return Err(std::move(node_entries).unwrap_err());
    }
    for (const Json &entry : node_entries.unwrap()) {
        auto parsed = parseNode(entry, nodes, prefab.nodes.size(), document.primitives);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        if (!nodes.emplace(parsed.unwrap().name, prefab.nodes.size()).second) {
            return Err("node '" + parsed.unwrap().name + "' is named as another");
        }
        prefab.nodes.push_back(std::move(parsed).unwrap());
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
        if (auto keys = onlyKeys(entry, {"name", "node", "collider", "groups", "mask"}, what); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto at = node(nodes, entry, "node", what);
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
        prefab.collisions.push_back({name.unwrap(), PrefabAsset::Place(at.unwrap()), std::move(collider), filter});
    }

    auto bodies = entries(json, "bodies");
    if (!bodies) {
        return Err(std::move(bodies).unwrap_err());
    }
    for (const Json &entry : bodies.unwrap()) {
        if (auto keys = onlyKeys(entry, {"node", "body"}, "a body"); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto at = node(nodes, entry, "node", "a body");
        if (!at) {
            return Err(std::move(at).unwrap_err());
        }
        PrefabAsset::Body body{PrefabAsset::Place(at.unwrap()), none};
        if (entry.contains("body")) {
            auto explicit_mass = idAt(entry, "body", "a body");
            if (!explicit_mass) {
                return Err(std::move(explicit_mass).unwrap_err());
            }
            body.body = explicit_mass.unwrap();
        }
        prefab.bodies.push_back(std::move(body));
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
        if (auto keys = onlyKeys(entry, {"name", "deformable", "low", "high", "to", "stiffness"}, what); !keys) {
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
        if (entry.contains("to")) {
            auto to = node(nodes, entry, "to", what);
            if (!to) {
                return Err(std::move(to).unwrap_err());
            }
            attachment.to = PrefabAsset::Place(to.unwrap());
        }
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

Result<Unit, std::string> cookPrefab(const PrefabDocument &document, CookWriter &writer) {
    PrefabAsset prefab = document.prefab;
    LeafNames mesh_leaves;
    LeafNames collider_leaves;
    LeafNames derived_leaves;
    for (const auto &[index, collider] : document.colliders) {
        PrefabAsset::Collision &collision = prefab.collisions[index];
        collision.collider = writer.part("colliders", collider_leaves.take(collision.name, "collision"));
        if (auto written = writer.write(collision.collider, collider); !written) {
            return Err(document.id.string() + ": collision '" + collision.name + "': " + written.unwrap_err());
        }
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
        {ArtifactType<TetMeshAsset>::extension, readArtifactHash<TetMeshAsset>},
        {ArtifactType<PolylineAsset>::extension, readArtifactHash<PolylineAsset>},
        {ArtifactType<physics::DerivedDeformableAsset>::extension, readArtifactHash<physics::DerivedDeformableAsset>}};
    kind.parse = [](const std::filesystem::path &manifest_path) -> Result<CookJob, std::string> {
        auto document = PrefabDocument::read(manifest_path);
        if (!document) {
            return Err(std::move(document).unwrap_err());
        }
        CookJob job;
        job.id = document.unwrap().id;
        job.manifest_path = manifest_path;
        job.cook = [document = document.unwrap()](CookWriter &writer) { return cookPrefab(document, writer); };
        return Ok(std::move(job));
    };
    return kind;
}

} // namespace vernon
