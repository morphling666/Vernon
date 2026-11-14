#ifndef VERNON_PHYSICS_DEFORMABLE_STEP_H
#define VERNON_PHYSICS_DEFORMABLE_STEP_H

#include "physics/batch_physics.h"
#include "physics/deformable_colliders.h"
#include "physics/physics_components.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/typed_transform.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace vernon::physics {

/// A collider's motion over a frame step (deformable_contact.py `POSE_*`): its rotation and origin where the step
/// starts and the constant velocities that take it to where the step ends, all in the world.
struct ColliderMotion {
    Eigen::Matrix3d rotation{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular{Eigen::Vector3d::Zero()};
};

/// A body responding to its colliders' reactions within the step (vbd.py `BODY_*`): its inverse mass and world
/// inverse inertia, none for one held to its motion; its center of mass where the step starts and the center's
/// velocity along the colliders' motion; then the change of angular and linear velocity its response took up.
struct RespondingBody {
    f64 inverse_mass{};
    Eigen::Matrix3d inverse_inertia{Eigen::Matrix3d::Zero()};
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
    Eigen::Vector3d turned{Eigen::Vector3d::Zero()};
    Eigen::Vector3d pushed{Eigen::Vector3d::Zero()};
};

/// The deformables' ground, the points x with `normal . x <= offset` solid; `normal` is unit.
struct DeformableGround {
    Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
    f64 offset{};

    bool operator==(const DeformableGround &other) const { return normal == other.normal && offset == other.offset; }
};

/// A cooked deformable (frontend/python/engine/physics/deformable_assets.py): the Program of one block descent
/// substep bound to the storages of its world file, which also gives its simulation mesh, checked on load, its render
/// mesh and its collider capacity. The colliders are run-time data within the capacity (`setColliders`); a step moves
/// each and starts each responding body. The Program runs one substep; a step runs the fewest substeps none of which
/// is longer than the cooked substep, which the cooked stiffness and iterations hold stable. While a body with mass
/// responds within the step, none is longer than `longest_coupled_substep` either: its response lags a substep
/// (vbd.py `respond_colliders`), which gains energy from a stiff deformable at longer substeps. A body held to its
/// motion, as a link is, takes its reactions after the step and leaves the cooked substep.
class DeformableStep {
public:
    /// The longest substep at which the hammock's and the jelly cube's responding bodies stay stable; at 1 ms they
    /// gain energy until the step diverges.
    static constexpr f64 longest_coupled_substep = 5e-4;

    DeformableStep(const DeformableStep &) = delete;
    DeformableStep &operator=(const DeformableStep &) = delete;

    /// Loads the deformable of `world_file`, whose Program the asset service holds under the file's id.
    static Result<std::unique_ptr<DeformableStep>, std::string> load(const std::filesystem::path &world_file);

    u32 particles() const { return particles_; }
    const ColliderCapacity &capacity() const { return capacity_; }
    /// The live colliders and responding bodies the last `setColliders` wrote.
    u32 colliders() const { return colliders_; }
    u32 bodies() const { return bodies_; }
    /// Whether a step sums its colliders' reactions and moves its responding bodies by them.
    bool reacting() const { return reacting_; }
    /// The contact query radius: a particle meets what lies within it of where the substep starts.
    f64 query() const;
    const std::shared_ptr<const DeformableRender> &render() const { return render_; }

    /// Moves the rest mesh by `pose`, every particle still.
    Result<Unit, std::string> place(const utils::RigidTransform<f64, 3> &pose);
    /// Replaces the colliders and responding bodies with `tables`, built for this step's capacity.
    Result<Unit, std::string> setColliders(const ColliderTables &tables);
    /// One frame step of `time_step`: each live collider moves by its `motion`, each responding body starts from its
    /// row in `bodies`, and the particles meet `ground` when there is one.
    Result<Unit, std::string> step(f64 time_step, const std::vector<ColliderMotion> &motion,
                                   const std::vector<RespondingBody> &bodies, const Option<DeformableGround> &ground);

    Result<std::vector<Eigen::Vector3d>, std::string> positions() const;
    Result<std::vector<Eigen::Vector3d>, std::string> velocities() const;
    /// Per live collider its impulse from the particles over the last step: the torque about its origin where the
    /// step ended, then the force.
    Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> reactions() const;
    /// Per responding body its row after the last step.
    Result<std::vector<RespondingBody>, std::string> respondingBodies() const;
    /// Per live collider its frame where the last step ended, as the rotation and origin of its motion.
    Result<std::vector<ColliderMotion>, std::string> ends() const;

private:
    DeformableStep() = default;

    Result<std::vector<Eigen::Vector3d>, std::string> points(const std::string &name) const;

    std::unique_ptr<BatchPhysics> batch_;
    u32 particles_{};
    /// The cooked substep, which the cooked stiffness and iterations hold stable.
    f64 longest_substep_{};
    ColliderCapacity capacity_;
    u32 colliders_{};
    u32 bodies_{};
    bool reacting_{false};
    f64 drag_{};
    std::shared_ptr<const DeformableRender> render_;
    /// The settings row as the device holds it, and the substep and the ground it was written for.
    std::vector<f64> settings_;
    f64 substep_{};
    Option<DeformableGround> ground_;
};

} // namespace vernon::physics

#endif
