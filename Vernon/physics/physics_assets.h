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

/// A material's elastic response: Young's modulus (Pa), Poisson ratio and a Rayleigh stiffness time (s), each
/// element's force gaining `-(damping / h)` times its gradient's change over a substep.
struct ElasticSection {
    f64 young{};
    f64 poisson{};
    f64 damping{};
};

/// A sheet of the material: its thickness (m) and its bending stiffness over an interior edge (N m), given rather
/// than derived, as a cloth's bending owes more to its weave than to its modulus.
struct ShellSection {
    f64 thickness{};
    f64 bending{};
};

/// A rod of the material: its round section's radius (m) and its bending stiffness (N m^2), given rather than derived,
/// as a cable's strands bend far more easily than a solid section of its modulus.
struct RodSection {
    f64 radius{};
    f64 bending{};
};

/// A granular material's internal friction angle (degrees), at which cohesionless Mohr-Coulomb sand on its elastic
/// section yields and flows.
struct GranularSection {
    f64 friction_angle{};
};

/// A material, authored as a `*.physics_material.json` document: its contact response and the sections the solvers
/// that simulate it read, each present only where it is given. An entry using the material checks it has the sections
/// its kind needs.
struct PhysicsMaterialAsset {
    /// The defaults where the document gives no contact section.
    ContactMaterial contact;
    /// Mass per cubic meter, which fills a rigid body without a `.cooked.vbody` and gives a deformable its mass.
    Option<f64> density;
    Option<ElasticSection> elastic;
    Option<ShellSection> shell;
    Option<RodSection> rod;
    Option<GranularSection> granular;

    Result<Unit, std::string> validate() const;
};

/// Shapes in the space of the node or bone a prefab puts them at, cooked as `.cooked.vcollider`; a shape without a
/// material uses the default `ContactMaterial`.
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

/// A rigid body's explicit mass, cooked as `.cooked.vbody`: its inertia in the space of the node or bone a prefab puts
/// it at. It overrides the densities of the colliders' materials, as USD's `MassAPI` does.
struct BodyAsset {
    BodyInertia inertia;

    /// The inertia is finite and symmetric with a mass that is not negative.
    Result<Unit, std::string> validate() const;
};

/// A collider shape filled with matter of `density` (kg/m^3).
struct FilledShape {
    ColliderAsset::Shape shape;
    f64 density{};
};

/// The inertia of `shapes` filled each with its density, where its pose puts it; where shapes overlap, both count. A
/// shape that bounds no volume is an error.
Result<BodyInertia, std::string> fillInertia(const std::vector<FilledShape> &shapes);

inline constexpr u16 physics_artifact_version = 4;

Result<Unit, std::string> encode(BinarySerializer &out, const ColliderAsset &collider);
void decode(ArtifactDecoder &in, ColliderAsset &collider);
Result<Unit, std::string> encode(BinarySerializer &out, const BodyAsset &body);
void decode(ArtifactDecoder &in, BodyAsset &body);

/// `{schema_version, type: "physics_material", id}` with any of the sections `contact` (any of `ContactMaterial`'s
/// fields, the combine modes named "average", "min", "max" or "multiply", absent fields keeping their defaults),
/// `density`, `elastic: {young, poisson, damping}` (damping optional), `shell: {thickness, bending}`,
/// `rod: {radius, bending}` and `granular: {friction_angle}`.
Result<std::pair<asset::AssetId, PhysicsMaterialAsset>, std::string> parsePhysicsMaterial(const nlohmann::json &json);
/// The document `parsePhysicsMaterial` reads as `material`, every contact field written.
nlohmann::ordered_json physicsMaterialJson(const asset::AssetId &id, const PhysicsMaterialAsset &material);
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
    static constexpr std::string_view extension = ".cooked.vcollider";
    static constexpr u32 magic = 0x4C4F4356; // "VCOL"
    static constexpr u16 version = physics::physics_artifact_version;
};
template <> struct ArtifactType<physics::BodyAsset> {
    static constexpr std::string_view extension = ".cooked.vbody";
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
