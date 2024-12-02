#include "geometry/common/spatial_hashing.h"
#include "multibody.h"

namespace Vernon {

namespace PhysicsEngine {

struct CollsionInfo {
    Eigen::Vector3f contact_point;
    Eigen::Vector3f contact_normal;
    std::optional<Eigen::Vector3f> edge_a; // edge from A
    std::optional<Eigen::Vector3f> edge_b; // edge from B
    bool vfcontact;                        // true if vertex-face, false if edge-edge
};

struct ConstraintSystem {
    // rigid/multibody/particles
    std::vector<Object *> objects;
    // q
    Eigen::VectorXd generalized_position;
    // q_dot
    Eigen::VectorXd generalized_velocity;
    // q_dot_dot
    Eigen::VectorXd generalized_accelerate;
};

/// \brief objects with constraints between each other should put into a Simulation Cluster
class SimulationCluster {
public:
    void addObject(Object *object);
    void step(double delta_t);

private:
    // rigid/multibody/particles
    ConstraintSystem system;
    // materials which can not be sim together (cloth, elastic, fluid)
    std::vector<Object *> remain_objects;
};

struct PhysicsObject {
    PhysicsMaterial *material;
    std::vector<const Geometry::Colliders3f *> colliders;
};

class PhysicsSimulator {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);

    void addMultibody(MultiBody *multibody);
    void addObject(Object *object);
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