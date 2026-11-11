#ifndef VERNON_PHYSICS_ASSETS_H
#define VERNON_PHYSICS_ASSETS_H

#include "asset/artifact_provider.h"
#include "asset/asset_service.h"
#include "asset/document_provider.h"
#include "kinematics/kinematic_graph.h"
#include "motor.h"
#include "physics_components.h"

#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace vernon {
namespace physics {

/// A surface's contact response, authored as a `*.physics_material.json` document.
struct PhysicsMaterialAsset {
    ContactMaterial material;

    Result<Unit, std::string> validate() const;
};

/// Shapes in the space of the node or bone a prefab puts them at, cooked as `.vcollider`; a shape without a material
/// uses the default `ContactMaterial`.
struct ColliderAsset {
    struct Shape {
        ColliderShape shape;
        kinematics::JointPose pose;
        Option<asset::AssetId> material;
    };
    std::vector<Shape> shapes;

    /// There is a shape, and every shape is finite with positive extents, and a hull, mesh or heightmap well formed.
    Result<Unit, std::string> validate() const;
};

/// A rigid body's mass, cooked as `.vbody`: its inertia in the space of the node or bone a prefab puts it at, or a
/// density filling the colliders the prefab puts there.
struct BodyAsset {
    /// Mass per cubic meter.
    struct Density {
        f64 value{0.0};
    };
    std::variant<BodyInertia, Density> mass;

    /// The inertia is finite and symmetric with a mass that is not negative, or the density is finite and positive.
    Result<Unit, std::string> validate() const;
};

/// The inertia of `density` filling `shapes`, each where its pose puts it; where shapes overlap, both count. A shape
/// that bounds no volume is an error.
Result<BodyInertia, std::string> fillInertia(f64 density, const std::vector<ColliderAsset::Shape> &shapes);

inline constexpr u16 physics_artifact_version = 3;

Result<Unit, std::string> encode(BinarySerializer &out, const ColliderAsset &collider);
void decode(ArtifactDecoder &in, ColliderAsset &collider);
Result<Unit, std::string> encode(BinarySerializer &out, const BodyAsset &body);
void decode(ArtifactDecoder &in, BodyAsset &body);

/// `{schema_version, type: "physics_material", id}` with any of `ContactMaterial`'s fields, the combine modes named
/// "average", "min", "max" or "multiply"; absent fields keep their defaults.
Result<std::pair<asset::AssetId, PhysicsMaterialAsset>, std::string> parsePhysicsMaterial(const nlohmann::json &json);
/// `{schema_version, type: "motor", id, control: "torque" | "position" | "velocity"}` with any of `kp`, `kv`,
/// `effort_limit`, `rotor_inertia`, and `dc: {saturation_effort, velocity_limit}`.
Result<std::pair<asset::AssetId, MotorAsset>, std::string> parseMotor(const nlohmann::json &json);
/// The document `parseMotor` reads as `motor`; an infinite effort limit is left out, as JSON has no infinity.
nlohmann::ordered_json motorJson(const asset::AssetId &id, const MotorAsset &motor);

using PhysicsMaterialProvider = DocumentAssetProvider<PhysicsMaterialAsset>;
using MotorProvider = DocumentAssetProvider<MotorAsset>;
using ColliderProvider = ArtifactAssetProvider<ColliderAsset>;
using BodyProvider = ArtifactAssetProvider<BodyAsset>;

Result<Unit, std::string> addPhysicsAssetProviders(asset::AssetServiceConfig &config);

} // namespace physics

template <> struct ArtifactType<physics::ColliderAsset> {
    static constexpr std::string_view extension = ".vcollider";
    static constexpr u32 magic = 0x4C4F4356; // "VCOL"
    static constexpr u16 version = physics::physics_artifact_version;
};
template <> struct ArtifactType<physics::BodyAsset> {
    static constexpr std::string_view extension = ".vbody";
    static constexpr u32 magic = 0x59444256; // "VBDY"
    static constexpr u16 version = physics::physics_artifact_version;
};
template <> struct DocumentType<physics::PhysicsMaterialAsset> {
    static constexpr std::string_view suffix = ".physics_material.json";
    static Result<std::pair<asset::AssetId, physics::PhysicsMaterialAsset>, std::string>
    parse(const nlohmann::json &json) {
        return physics::parsePhysicsMaterial(json);
    }
};
template <> struct DocumentType<physics::MotorAsset> {
    static constexpr std::string_view suffix = ".motor.json";
    static Result<std::pair<asset::AssetId, physics::MotorAsset>, std::string> parse(const nlohmann::json &json) {
        return physics::parseMotor(json);
    }
};

} // namespace vernon

#endif
