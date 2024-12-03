#include "geometry/common/spatial_hashing.h"
#include "multibody.h"

namespace Vernon {

namespace PhysicsEngine {

struct PhysicsObject {
    PhysicsMaterial *material;
    std::vector<const Geometry::Colliders3f *> colliders;
};

struct ConstraintSystem {
    struct StateRange {
        int start;
        int size;
    };

    void step(double delta_t);
    // rigid/multibody/particles
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;

    std::unordered_map<Geometry::Primitive *, StateRange> state_ranges;
    // q
    Eigen::VectorXd generalized_position;
    // q_dot
    Eigen::VectorXd generalized_velocity;
    // q_dot_dot
    Eigen::VectorXd generalized_accelerate;

    int degree_of_freedom{0};
    // nonsmoothNewton method functions
    // siggraph 19: Non-smooth Newton Methods for Deformable Multi-body Dynamics
    Eigen::VectorXd nonsmoothNewton(double delta_t);
    // constrains
    Constraints<ContactFrictionConstraint, JointLimitConstraint> constraints;
};

/// \brief objects with constraints between each other should put into a Simulation Cluster
class SimulationCluster {
public:
    void addObject(Geometry::Primitive *prim, const PhysicsObject &object);
    bool exist(Geometry::Primitive *prim) const;
    void step(double delta_t);

private:
    // rigid/multibody/particles
    ConstraintSystem system;
    // materials which can not be sim together (cloth, elastic, fluid)
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;
};

class PhysicsSimulator {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);

    void addMultibody(MultiBody *multibody);
    void advance(float total_time = -1);
    void update();
    void collisionDetection();
    void step();

protected:
    void broadPhase();
    void narrowPhase();

    // tmp member
    std::vector<MultiBody *> multibodys;

    std::vector<SimulationCluster> clusters;
    std::vector<PhysicsMaterial *> physics_materials;
    SpatialHashing3f<Geometry::Primitive> spatial_hashing;
    std::vector<std::pair<Geometry::Primitive *, Geometry::Primitive *>> potential_pairs;
    std::unordered_set<Object *> obj_in_groups;
    // std::vector<Object *> objects;
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;

    float _time_step;
    float _time_stamp;
};

} // namespace PhysicsEngine
} // namespace Vernon