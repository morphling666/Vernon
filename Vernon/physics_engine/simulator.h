#include "geometry/common/spatial_hashing.h"
#include "multibody.h"

namespace Vernon {

namespace PhysicsEngine {

struct PhysicsObject {
    PhysicsMaterial *material;
    // std::vector<const Geometry::Colliders3f *> colliders;
    std::unordered_set<Object *> objects;
};

struct ObjectCollision {
    Object *obj_a;
    Object *obj_b;
    std::vector<Geometry::CollisionResult3f> results;
};

struct ConstraintSystem {
    struct StateRange {
        int start;
        int size;
    };
    void findConstraints();
    void updateCurrentState();
    [[nodiscard]] Eigen::MatrixXd calcInertiaTerm(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q) const;
    // [[nodiscard]] MotionVectord getSpatialVelocity(Object *obj, PhysicsMaterial *material) const;
    // [[nodiscard]] Eigen::MatrixXd getJacobian(Object *obj, PhysicsMaterial *material) const;
    // [[nodiscard]] Eigen::MatrixXd getInertiaTerm(PhysicsMaterial *material) const;
    // [[nodiscard]] Eigen::VectorXd getCTerm(PhysicsMaterial *material) const;

    void step(double delta_t);
    // rigid/multibody/particles
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;

    std::unordered_map<Geometry::Primitive *, StateRange> state_ranges;

    std::unordered_map<Object *, MotionVectord> spatial_velocity;

    std::unordered_map<Object *, Eigen::MatrixXd> Jacobi;

    Eigen::MatrixXd inertia_term;
    Eigen::VectorXd C_term;

    // q
    Eigen::VectorXd generalized_position;
    // q_dot
    Eigen::VectorXd generalized_velocity;
    // q_dot_dot
    // Eigen::VectorXd generalized_accelerate;

    // tau
    Eigen::VectorXd generalized_force;

    int dof{0};
    // nonsmoothNewton method functions
    // siggraph 19: Non-smooth Newton Methods for Deformable Multi-body Dynamics
    Eigen::VectorXd nonsmoothNewton(double delta_t);

    std::vector<ObjectCollision> collision_pairs;
    // constrains
    Constraints<ContactFrictionConstraint, JointLimitConstraint> constraints;
};

/// \brief objects with constraints between each other should put into a Simulation Cluster
class SimulationCluster {
public:
    void addObject(Geometry::Primitive *prim, const PhysicsObject &object);
    void addCollision(const ObjectCollision &collision);
    bool exist(Geometry::Primitive *prim) const;
    void step(double delta_t);

private:
    // rigid/multibody/particles
    ConstraintSystem system;
    // materials which can not be sim together (cloth, elastic, fluid)
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;
};

class PhysicsSimulator : public Utils::EventBundle {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);
    void addObject(Object *obj);
    void addObjectGroup(ObjectGroup *obj_group);

    void advance(float total_time = -1);
    void update();
    void collisionDetection();

protected:
    void broadPhase();
    void narrowPhase();

    std::vector<SimulationCluster> clusters;
    std::vector<PhysicsMaterial *> physics_materials;
    SpatialHashing3f<Geometry::Primitive> spatial_hashing;
    std::vector<std::pair<Geometry::Primitive *, Geometry::Primitive *>> potential_pairs;
    std::unordered_map<Object *, ObjectGroup *> obj_in_groups;
    // std::vector<Object *> objects;
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;

    float _time_step;
    float _time_stamp;
};

} // namespace PhysicsEngine
} // namespace Vernon