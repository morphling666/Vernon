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

template <typename T> struct PairHash {
    size_t operator()(const std::pair<T, T> &p) const { return std::hash<T>()(p.first) ^ std::hash<T>()(p.second); }
};
// struct CollisionEvent {
//     std::vector<ECS::Entity> collisions;
//     std::unordered_map<std::pair<ECS::Entity, ECS::Entity>, CollsionInfo, PairHash<ECS::Entity>> contact_info;
// };

class PhysicsSimulator {
public:
    PhysicsSimulator(float time_step = 20.0) : _time_step(time_step) {}
    void setScene(Scene *sc);
    void addMultibody(MultiBody *multibody);
    void advance(float total_time = -1);
    void update();
    void handleCollision();
    // void addEntity(ECS::Entity entity);
    // void removeEntity(ECS::Entity entity);
    void collisionDetection();
    void collisionResponse(CollisionEvent &event);

protected:
    // std::queue<CollisionEvent> collision_events;
    // SpatialHashing<float, Kinematics::VernonLink, 3> sph;
    std::vector<MultiBody *> multibodys;
    // std::unordered_set<ECS::Entity> entities;
    Scene *scene;
    float _time_step;
    float _time_stamp;
};

} // namespace PhysicsEngine
} // namespace Vernon