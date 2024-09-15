#include "arch/ecs/entity_manager.h"
#include "multibody.h"
//#include "utils/spatial_hashing.h"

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
    std::vector<Geometry::Object *> objects;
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
    void addObject(Geometry::Object *object);
    void step(double delta_t);

private:
    // rigid/multibody/particles
    ConstraintSystem system;
    // materials which can not be sim together (cloth, elastic, fluid)
    std::vector<Geometry::Object *> remain_objects;
};
class PhysicsSimulator {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);

    void addMultibody(MultiBody *multibody);
    void addObject(Geometry::Object *object);
    void advance(float total_time = -1);
    void update();
    void collisionDetection();
    void step();

protected:
    void broadPhase();
    void narrowPhase();
    // std::queue<CollisionEvent> collision_events;
    // SpatialHashing<float, Kinematics::VernonLink, 3> sph;
    std::vector<MultiBody *> multibodys;
    std::vector<Geometry::Object *> leader_object;
    std::vector<Geometry::Object *> leaf_objects;
    std::vector<SimulationCluster> clusters;

    float _time_step;
    float _time_stamp;
};

} // namespace PhysicsEngine
} // namespace Vernon