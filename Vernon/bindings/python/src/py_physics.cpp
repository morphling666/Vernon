#include "py_physics.h"

#include "api/scene_batch.h"
#include "app/asset_bootstrap.h"
#include "asset/asset_service.h"
#include "physics/articulation.h"
#include "physics/physics_components.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"
#include "world/name.h"
#include "world/transform_hierarchy.h"

#include <VernonHal.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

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

vernon::program::DeviceRole roleOf(const std::string &device) {
    if (device == "cpu") {
        return vernon::program::DeviceRole::Host;
    }
    if (device == "cuda") {
        return vernon::program::DeviceRole::Compute;
    }
    throw nb::value_error("held physics worlds step on \"cpu\" or \"cuda\"");
}

/// A scene loaded as the template of `worlds` worlds, its physics System, and the storages it holds them in.
class Worlds {
public:
    Worlds(const std::string &scene, u32 worlds, const std::string &device) : device_(device) {
        const vernon::program::DeviceRole role = roleOf(device);
        if (!vernon::asset::AssetService::initialized()) {
            checked(vernon::asset::AssetService::init(checked(vernon::createSimulationAssetConfig())));
        }
        world_ = std::make_unique<world::World>(world::WorldOptions{1});
        world_->addDerivation<vernon::TransformHierarchy>();
        batch_ = checked(vernon::api::readSceneBatch(*world_, scene, worlds));
        physics::PhysicsOptions options;
        options.device = role;
        options.deformable_device = role;
        options.continuum_device = role;
        system_ = std::make_unique<physics::PhysicsSystem>(*world_, options);
    }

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

    void mount(const std::string &root) {
        auto provider = checked(vernon::asset::AssetService::provider<vernon::program::ProgramProvider>());
        checked(provider.get().mount(root));
    }

    void useTiers(const std::string &tier_file) { checked(system_->useTiers(tier_file)); }

    void hold(f64 time_step) {
        physics::PhysicsSystem::Context access(*world_);
        checked(system_->hold(access, time_step));
    }

    void step(u32 count) {
        nb::gil_scoped_release released;
        for (u32 i = 0; i < count; ++i) {
            checked(system_->advance());
        }
    }

    void release() {
        physics::PhysicsSystem::Context access(*world_);
        checked(system_->release(access));
    }

    bool held() const { return system_->held(); }
    u32 worldCount() const { return static_cast<u32>(batch_.worlds.size()); }

    /// The storage's own memory, host or CUDA, for `torch.from_dlpack` or `numpy.from_dlpack`. It stays valid while
    /// the worlds are held and the storage keeps its shape.
    nb::ndarray<nb::array_api> storage(const std::string &name) {
        const physics::BatchStorage &found = storageNamed(name);
        void *data = nullptr;
        int32_t device_type = nb::device::cpu::value;
        if (const auto *host = std::get_if<std::shared_ptr<std::vector<std::max_align_t>>>(&found.memory)) {
            data = (*host)->data();
        } else {
            const auto &buffer = std::get<std::shared_ptr<vernon::backend::DeviceBuffer>>(found.memory);
            if (vernonHalBufferGetAddress(buffer->handle(), &data) != VERNON_HAL_OK || data == nullptr) {
                throw nb::buffer_error("the storage's device gives its buffers no address; read and write it instead");
            }
            // The engine's CUDA runtime takes the default device.
            device_type = nb::device::cuda::value;
        }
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

    std::string device_;
    std::unique_ptr<world::World> world_;
    vernon::api::SceneBatch batch_;
    std::unique_ptr<physics::PhysicsSystem> system_;
};

} // namespace

namespace vernon {

void bindPhysics(nb::module_ m) {
    nb::class_<Worlds>(m, "Worlds")
        .def(nb::init<const std::string &, u32, const std::string &>(), nb::arg("scene"), nb::arg("worlds"),
             nb::arg("device"))
        .def("measure", &Worlds::measure)
        .def("mount", &Worlds::mount, nb::arg("root"))
        .def("use_tiers", &Worlds::useTiers, nb::arg("tier_file"))
        .def("hold", &Worlds::hold, nb::arg("time_step"))
        .def("step", &Worlds::step, nb::arg("count") = 1)
        .def("release", &Worlds::release)
        .def_prop_ro("held", &Worlds::held)
        .def_prop_ro("worlds", &Worlds::worldCount)
        .def("storage", &Worlds::storage, nb::arg("name"), nb::rv_policy::reference_internal)
        .def("read", &Worlds::read, nb::arg("name"))
        .def("write", &Worlds::write, nb::arg("name"), nb::arg("values"))
        .def("storage_names", &Worlds::storageNames)
        .def("articulations", &Worlds::articulations);
}

} // namespace vernon
