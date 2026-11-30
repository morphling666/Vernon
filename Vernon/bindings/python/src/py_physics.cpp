#include "py_physics.h"

#include "api/scene_batch.h"
#include "app/ui/application.h"
#include "asset/asset_service.h"
#include "backends/device_buffer.h"
#include "backends/runtime.h"
#include "physics/articulation.h"
#include "physics/physics_components.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"
#include "py_gui.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

#include <VernonHal.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace nb = nanobind;
using vernon::f64;
using vernon::u32;
using vernon::usize;
namespace physics = vernon::physics;
namespace world = vernon::world;

namespace {

template <typename T> T checked(vernon::Result<T, std::string> result) {
    if (!result) {
        throw nb::value_error(result.unwrap_err().c_str());
    }
    return std::move(result).unwrap();
}

void checked(vernon::Result<vernon::Unit, std::string> result) {
    if (!result) {
        throw nb::value_error(result.unwrap_err().c_str());
    }
}

nb::dlpack::dtype dtypeOf(VernonDataType type) {
    switch (type) {
    case VERNON_DATA_F32:
        return nb::dtype<float>();
    case VERNON_DATA_F64:
        return nb::dtype<double>();
    case VERNON_DATA_I32:
        return nb::dtype<int32_t>();
    case VERNON_DATA_U32:
        return nb::dtype<uint32_t>();
    default:
        throw nb::type_error("the storage's cells are no scalar DLPack carries");
    }
}

/// A numpy array of `shape` owning `values`.
template <typename T> nb::ndarray<nb::numpy, T> owned(std::vector<T> values, std::vector<size_t> shape) {
    auto *held = new std::vector<T>(std::move(values));
    nb::capsule owner(held, [](void *pointer) noexcept { delete static_cast<std::vector<T> *>(pointer); });
    return nb::ndarray<nb::numpy, T>(held->data(), shape.size(), shape.data(), owner);
}

/// The role of the application's device `device` names (`backend::selectDevice`): cpu and cuda are the process's,
/// and a graphics API must be the application's graphics device.
vernon::backend::DeviceRole roleOf(const std::string &device) {
    vernon::backend::DevicePreference preference;
    checked(vernon::backend::selectDevice(preference, device));
    const vernon::backend::DeviceRole role = vernon::backend::deviceRole(preference.backend);
    if (role != vernon::backend::DeviceRole::Graphics) {
        return role;
    }
    if (!vernon::backend::Runtime::initialized()) {
        throw nb::value_error(
            ("the application has no graphics device to step on " + device + "; create it with --device " + device)
                .c_str());
    }
    if (vernon::backend::Runtime::graphicsBackend() != preference.backend) {
        throw nb::value_error(("the application's graphics device is not " + device).c_str());
    }
    return role;
}

/// Mounts the cooked Programs under `root` into the application's assets, as a cook into a live root
/// (`training_tier.py`) adds them.
void mount(const VernonEngineApplication &app, const std::string &root) {
    vernon::applicationOf(app);
    auto provider = checked(vernon::asset::AssetService::provider<vernon::program::ProgramProvider>());
    checked(provider.get().mount(root));
}

/// A scene loaded as the template of `worlds` worlds, its physics System, and the storages it holds them in, stepped
/// on the application's device `device` names, whose destruction it holds off.
class Worlds {
public:
    Worlds(const VernonEngineApplication &app, const std::string &scene, u32 worlds, const std::string &device)
        : hold_(vernon::applicationOf(app)) {
        const vernon::backend::DeviceRole role = roleOf(device);
        world_ = std::make_unique<world::World>(world::WorldOptions{1});
        world_->addDerivation<vernon::TransformHierarchy>();
        batch_ = checked(vernon::api::readSceneBatch(*world_, scene, worlds));
        options_.device = role;
        options_.deformable_device = role;
        options_.continuum_device = role;
        system_ = std::make_unique<physics::PhysicsSystem>(*world_, options_);
    }

    Worlds(const Worlds &) = delete;
    Worlds &operator=(const Worlds &) = delete;

    nb::dict measure() {
        physics::PhysicsSystem::Context access(*world_);
        const physics::PhysicsSystem::Measure measured = checked(system_->measure(access));
        nb::dict out;
        out["bodies"] = measured.bodies;
        out["shapes"] = measured.shapes;
        out["static_shapes"] = measured.static_shapes;
        out["sdf_shapes"] = measured.sdf_shapes;
        out["world_shapes"] = measured.world_shapes;
        out["cone"] = measured.cone;
        out["worlds"] = measured.worlds;
        std::vector<u32> lanes;
        for (const auto &[root, width] : measured.articulations) {
            lanes.push_back(width);
        }
        out["articulation_lanes"] = lanes;
        return out;
    }

    void useTiers(const std::string &tier_file) { checked(system_->useTiers(tier_file)); }

    void hold(f64 time_step, u32 pairs) {
        physics::PhysicsSystem::Context access(*world_);
        checked(system_->hold(access, time_step, pairs));
    }

    void step(u32 count) {
        nb::gil_scoped_release released;
        physics::PhysicsSystem::Context access(*world_);
        for (u32 i = 0; i < count; ++i) {
            checked(system_->advance(access));
        }
        // A host view is a raw pointer torch reads at once, with no queue to order it after the step; a CUDA view's
        // reads are ordered on the stream the step shares with torch.
        if (host_viewed_ && system_->held()) {
            checked(system_->heldBatch()->finish());
        }
    }

    void release() {
        physics::PhysicsSystem::Context access(*world_);
        checked(system_->release(access));
    }

    bool held() const { return system_->held(); }
    u32 worldCount() const { return static_cast<u32>(batch_.worlds.size()); }

    /// Gives every articulation with a link named `link` a height scan of `rays` (k, 3) about that link
    /// (`physics::HeightScan`), from the next hold or step on; held, its heights are `sensors.heights` at the
    /// articulation's row.
    void heightScan(const std::string &link,
                    nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> rays) {
        if (system_->held()) {
            throw nb::value_error("a height scan is placed before holding the physics worlds");
        }
        std::vector<Eigen::Vector3d> offsets(rays.shape(0));
        for (usize k = 0; k < offsets.size(); ++k) {
            offsets[k] = Eigen::Vector3d(rays(k, 0), rays(k, 1), rays(k, 2));
        }
        std::vector<std::pair<world::Entity, world::Entity>> scanned;
        world_->each<physics::Articulation>([&](world::Entity root, const physics::Articulation &articulation) {
            for (const world::Entity entity : articulation.links) {
                const auto name = world_->get<world::Name>(entity);
                if (name && name->get().value == link) {
                    scanned.emplace_back(root, entity);
                }
            }
        });
        if (scanned.empty()) {
            throw nb::value_error(("no articulation has a link named " + link).c_str());
        }
        for (const auto &[root, entity] : scanned) {
            checked(world_->set(root, physics::HeightScan{entity, offsets, {}}));
        }
    }

    /// Places a static heightmap collider named `name` in every world: `heights` (rows along y, columns along x, as
    /// `geometry::Heightmap`) over cells of `cell` (x, y) meters, centered at `center`, whose friction is `friction`.
    /// A generated terrain enters the worlds this way rather than through an asset, since a trainer draws it.
    void addHeightmap(const std::string &name,
                      nb::ndarray<const float, nb::ndim<2>, nb::c_contig, nb::device::cpu> heights,
                      const std::array<f64, 2> &cell, const std::array<f64, 3> &center, f64 friction) {
        if (system_->held()) {
            throw nb::value_error("a heightmap is placed before holding the physics worlds");
        }
        const auto rows = static_cast<Eigen::Index>(heights.shape(0));
        const auto cols = static_cast<Eigen::Index>(heights.shape(1));
        Eigen::MatrixXf grid(rows, cols);
        for (Eigen::Index row = 0; row < rows; ++row) {
            for (Eigen::Index col = 0; col < cols; ++col) {
                grid(row, col) = heights(row, col);
            }
        }
        const Eigen::Vector2f cells(static_cast<float>(cell[0]), static_cast<float>(cell[1]));
        if (rows < 2 || cols < 2 || !grid.allFinite() || !(cells.array() > 0.0F).all() || !(friction >= 0.0)) {
            throw nb::value_error("a heightmap has at least 2 by 2 finite heights, positive cells and a friction");
        }
        const auto pose = vernon::utils::RigidTransform<f64, 3>::from(vernon::utils::Rotation<f64, 3>{},
                                                                      Eigen::Vector3d(center[0], center[1], center[2]));
        if (!pose) {
            throw nb::value_error("a heightmap's center is finite");
        }
        physics::ContactMaterial material;
        material.static_friction = friction;
        material.dynamic_friction = friction;
        const world::Entity entity = world_->create();
        checked(world_->set(entity, world::Name{name}));
        checked(world_->set(entity, vernon::ParentFromLocal{world::Entity{}, pose.unwrap()}));
        checked(world_->set(entity, physics::Collider{vernon::geometry::Heightmapf(std::move(grid), cells), material}));
    }

    /// Places static axis-aligned box colliders in every world, `boxes` (k, 6) giving each one's center and full size
    /// along x, y and z, whose friction is `friction`; box k is named `name` and k. Stair steps enter the worlds this
    /// way, as a heightmap cannot hold a vertical riser.
    void addBoxes(const std::string &name,
                  nb::ndarray<const double, nb::shape<-1, 6>, nb::c_contig, nb::device::cpu> boxes, f64 friction) {
        if (system_->held()) {
            throw nb::value_error("boxes are placed before holding the physics worlds");
        }
        if (!(friction >= 0.0)) {
            throw nb::value_error("a box's friction is nonnegative");
        }
        physics::ContactMaterial material;
        material.static_friction = friction;
        material.dynamic_friction = friction;
        for (usize k = 0; k < boxes.shape(0); ++k) {
            const Eigen::Vector3d center(boxes(k, 0), boxes(k, 1), boxes(k, 2));
            const Eigen::Vector3f size(static_cast<float>(boxes(k, 3)), static_cast<float>(boxes(k, 4)),
                                       static_cast<float>(boxes(k, 5)));
            if (!(size.array() > 0.0F).all() || !size.allFinite()) {
                throw nb::value_error("a box's size is positive and finite");
            }
            const auto pose = vernon::utils::RigidTransform<f64, 3>::from(vernon::utils::Rotation<f64, 3>{}, center);
            if (!pose) {
                throw nb::value_error("a box's center is finite");
            }
            const world::Entity entity = world_->create();
            checked(world_->set(entity, world::Name{name + std::to_string(k)}));
            checked(world_->set(entity, vernon::ParentFromLocal{world::Entity{}, pose.unwrap()}));
            physics::Collider collider{vernon::geometry::Box3f(size), material, {}};
            checked(world_->set(entity, std::move(collider)));
        }
    }

    /// Answers scene queries (`physics::SceneQuery`) against the worlds as they stand, n of each: per query its kind
    /// (-1 ray, 0 sphere, 1 capsule, 2 box), world, size, origin, rotation (w, x, y, z), direction, distance and the
    /// collision groups it sees. Returns per query whether it hit, the distance, point and normal, its collider's name
    /// and, for a mesh, the triangle (-1 for none).
    nb::dict query(nb::ndarray<const int32_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> kinds,
                   nb::ndarray<const uint32_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> worlds,
                   nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> sizes,
                   nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> origins,
                   nb::ndarray<const double, nb::shape<-1, 4>, nb::c_contig, nb::device::cpu> rotations,
                   nb::ndarray<const double, nb::shape<-1, 3>, nb::c_contig, nb::device::cpu> directions,
                   nb::ndarray<const double, nb::ndim<1>, nb::c_contig, nb::device::cpu> distances,
                   nb::ndarray<const int32_t, nb::ndim<1>, nb::c_contig, nb::device::cpu> masks) {
        const usize n = kinds.shape(0);
        if (worlds.shape(0) != n || sizes.shape(0) != n || origins.shape(0) != n || rotations.shape(0) != n ||
            directions.shape(0) != n || distances.shape(0) != n || masks.shape(0) != n) {
            throw nb::value_error("the query columns differ in length");
        }
        std::vector<physics::SceneQuery> queries(n);
        for (usize i = 0; i < n; ++i) {
            physics::SceneQuery &query = queries[i];
            if (kinds(i) < -1 || kinds(i) > 2) {
                throw nb::value_error("a scene query is a ray (-1), a sphere (0), a capsule (1) or a box (2)");
            }
            query.kind = static_cast<physics::SceneQuery::Kind>(kinds(i));
            query.world = worlds(i);
            query.size = Eigen::Vector3d(sizes(i, 0), sizes(i, 1), sizes(i, 2));
            query.origin = Eigen::Vector3d(origins(i, 0), origins(i, 1), origins(i, 2));
            query.rotation = Eigen::Quaterniond(rotations(i, 0), rotations(i, 1), rotations(i, 2), rotations(i, 3));
            query.direction = Eigen::Vector3d(directions(i, 0), directions(i, 1), directions(i, 2));
            query.distance = distances(i);
            query.mask = masks(i);
        }
        std::vector<physics::SceneHit> hits;
        {
            nb::gil_scoped_release released;
            hits = checked(system_->query(queries));
        }
        std::vector<uint8_t> hit(n);
        std::vector<double> distance(n);
        std::vector<double> points(n * 3);
        std::vector<double> normals(n * 3);
        std::vector<int32_t> triangles(n, -1);
        nb::list colliders;
        for (usize i = 0; i < n; ++i) {
            const physics::SceneHit &found = hits[i];
            hit[i] = found.collider ? 1 : 0;
            distance[i] = found.distance;
            std::copy_n(found.point.data(), 3, points.begin() + static_cast<std::ptrdiff_t>(i * 3));
            std::copy_n(found.normal.data(), 3, normals.begin() + static_cast<std::ptrdiff_t>(i * 3));
            triangles[i] = found.triangle ? static_cast<int32_t>(*found.triangle) : -1;
            std::string name;
            if (found.collider) {
                if (const auto named = world_->get<world::Name>(*found.collider)) {
                    name = named->get().value;
                }
            }
            colliders.append(found.collider ? nb::cast(name) : nb::none());
        }
        nb::dict out;
        out["hit"] = owned(std::move(hit), {n});
        out["distance"] = owned(std::move(distance), {n});
        out["point"] = owned(std::move(points), {n, 3});
        out["normal"] = owned(std::move(normals), {n, 3});
        out["triangle"] = owned(std::move(triangles), {n});
        out["collider"] = colliders;
        return out;
    }

    /// The storage's own memory, host or CUDA, for `torch.from_dlpack` or `numpy.from_dlpack`. It stays valid while
    /// the worlds are held and the storage keeps its shape. Once a host view was given, each step is done when it
    /// returns (`step`).
    nb::ndarray<nb::array_api> storage(const std::string &name) {
        checked(batch()->finish());
        const physics::BatchStorage &found = storageNamed(name);
        void *data = nullptr;
        int32_t device_type = nb::device::cpu::value;
        if (const auto *host = std::get_if<std::shared_ptr<std::vector<std::max_align_t>>>(&found.memory)) {
            data = (*host)->data();
        } else {
            const auto &buffer = std::get<std::shared_ptr<vernon::backend::DeviceBuffer>>(found.memory);
            if (const vernon::Option<void *> mapped = buffer->hostAddress()) {
                data = *mapped;
            } else if (const vernon::Option<void *> address = buffer->deviceAddress();
                       address &&
                       vernonHalDeviceGetBackend(vernonHalBufferGetDevice(buffer->handle())) == VERNON_RUNTIME_CUDA) {
                // The engine's CUDA runtime takes the default device.
                data = *address;
                device_type = nb::device::cuda::value;
            } else {
                throw nb::buffer_error("the storage's device gives its buffers no address; read and write it instead");
            }
        }
        host_viewed_ = host_viewed_ || device_type == nb::device::cpu::value;
        std::vector<size_t> shape(found.shape.begin(), found.shape.end());
        return nb::ndarray<nb::array_api>(data, shape.size(), shape.data(), nb::handle(), nullptr, dtypeOf(found.dtype),
                                          device_type, 0);
    }

    nb::ndarray<nb::numpy> read(const std::string &name) const {
        const physics::BatchStorage &found = storageNamed(name);
        auto *bytes = new std::vector<uint8_t>(found.bytes);
        nb::capsule owner(bytes, [](void *pointer) noexcept { delete static_cast<std::vector<uint8_t> *>(pointer); });
        checked(batch()->read(name, bytes->data(), bytes->size()));
        std::vector<size_t> shape(found.shape.begin(), found.shape.end());
        return nb::ndarray<nb::numpy>(bytes->data(), shape.size(), shape.data(), owner, nullptr, dtypeOf(found.dtype));
    }

    void write(const std::string &name, nb::ndarray<nb::c_contig, nb::device::cpu> values) {
        const physics::BatchStorage &found = storageNamed(name);
        if (values.nbytes() != found.bytes || values.dtype() != dtypeOf(found.dtype)) {
            throw nb::value_error(("the values do not fill storage " + name).c_str());
        }
        checked(batch()->write(name, values.data(), values.nbytes()));
    }

    std::vector<std::string> storageNames() const {
        std::vector<std::string> names;
        for (const physics::BatchStorage &storage : batch()->storages()) {
            names.push_back(storage.name);
        }
        return names;
    }

    /// Per articulation its world, its row in the held tier, the extents of its row's state and per link (in the
    /// row's depth-first order) its name, its joint's name, the joint type, where its coordinates start in the row and
    /// its body row. A link's inertia is in both `parameters.inertia` (its row and link) and `model.inertia` (its body
    /// row), and a write to one must go to the other.
    nb::list articulations() const {
        if (!system_->held()) {
            throw nb::value_error("the physics worlds are not held");
        }
        nb::list out;
        world_->each<physics::Articulation>([&](world::Entity root, const physics::Articulation &articulation) {
            const physics::TreeRow *row = system_->treeRow(root);
            const auto held = system_->heldRow(root);
            if (row == nullptr || !held) {
                return;
            }
            const auto named = [&](world::Entity entity) -> std::string {
                if (!entity.valid()) {
                    return {};
                }
                const auto name = world_->get<world::Name>(entity);
                return name ? name->get().value : std::string();
            };
            nb::list links;
            for (usize i = 0; i < row->links.size(); ++i) {
                const physics::TreeRow::Link &link = row->links[i];
                nb::dict entry;
                entry["name"] = named(row->entities[i]);
                entry["joint"] = named(articulation.joints.at(static_cast<usize>(link.bone)));
                entry["type"] = link.type;
                entry["config"] = link.config;
                entry["dof"] = link.dof;
                entry["actuated"] = link.actuator.valid();
                const auto body = system_->heldBody(row->entities[i]);
                entry["body"] = body ? nb::cast(*body) : nb::none();
                links.append(entry);
            }
            const auto placed = world_->get<physics::PhysicsWorld>(root);
            nb::dict entry;
            entry["world"] = placed ? placed->get().index : 0U;
            entry["row"] = *held;
            entry["configs"] = row->configs;
            entry["dofs"] = row->dofs;
            entry["links"] = links;
            out.append(entry);
        });
        return out;
    }

private:
    physics::BatchPhysics *batch() const {
        physics::BatchPhysics *held = system_->heldBatch();
        if (held == nullptr) {
            throw nb::value_error("the physics worlds are not held");
        }
        return held;
    }

    const physics::BatchStorage &storageNamed(const std::string &name) const {
        const physics::BatchStorage *found = batch()->find(name);
        if (found == nullptr) {
            throw nb::key_error(("the held step has no storage " + name).c_str());
        }
        return *found;
    }

    // First, so that it is destroyed last: the System's device objects go before the application can be destroyed.
    vernon::Application::DeviceHold hold_;
    physics::PhysicsOptions options_;
    bool host_viewed_{false};
    std::unique_ptr<world::World> world_;
    vernon::api::SceneBatch batch_;
    std::unique_ptr<physics::PhysicsSystem> system_;
};

} // namespace

namespace vernon {

void bindPhysics(nb::module_ m) {
    m.def("mount", &mount, nb::arg("app"), nb::arg("root"));
    nb::class_<Worlds>(m, "Worlds")
        .def(nb::init<const VernonEngineApplication &, const std::string &, u32, const std::string &>(), nb::arg("app"),
             nb::arg("scene"), nb::arg("worlds"), nb::arg("device") = "cpu", nb::keep_alive<1, 2>())
        .def("measure", &Worlds::measure)
        .def("use_tiers", &Worlds::useTiers, nb::arg("tier_file"))
        .def("hold", &Worlds::hold, nb::arg("time_step"), nb::arg("pairs") = 0)
        .def("step", &Worlds::step, nb::arg("count") = 1)
        .def("release", &Worlds::release)
        .def_prop_ro("held", &Worlds::held)
        .def_prop_ro("worlds", &Worlds::worldCount)
        .def("height_scan", &Worlds::heightScan, nb::arg("link"), nb::arg("rays"))
        .def("add_heightmap", &Worlds::addHeightmap, nb::arg("name"), nb::arg("heights"), nb::arg("cell"),
             nb::arg("center"), nb::arg("friction"))
        .def("add_boxes", &Worlds::addBoxes, nb::arg("name"), nb::arg("boxes"), nb::arg("friction"))
        .def("query", &Worlds::query, nb::arg("kinds"), nb::arg("worlds"), nb::arg("sizes"), nb::arg("origins"),
             nb::arg("rotations"), nb::arg("directions"), nb::arg("distances"), nb::arg("masks"))
        .def("storage", &Worlds::storage, nb::arg("name"), nb::rv_policy::reference_internal)
        .def("read", &Worlds::read, nb::arg("name"))
        .def("write", &Worlds::write, nb::arg("name"), nb::arg("values"))
        .def("storage_names", &Worlds::storageNames)
        .def("articulations", &Worlds::articulations);
}

} // namespace vernon
