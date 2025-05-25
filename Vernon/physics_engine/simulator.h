#ifndef SIMULATOR_H
#define SIMULATOR_H
#include "multibody.h"
#include "scene/collision_system.h"
#include "utils/common.hpp"

namespace vernon {

namespace physics {

struct ContactParam {
    Object *obj_a{nullptr};
    Object *obj_b{nullptr};
    geometry::ColliderPair3f collider_pair;
    Eigen::Vector3d normal;
    Eigen::Vector3d tangent;
    Eigen::Vector3d bitangent;
};

struct LimitParam {
    Object *link{nullptr};
    kinematics::JointLimit limit;
};

struct PhysicsObject {
    PhysicsMaterial *material{nullptr};
    std::unordered_set<Object *> objects;
    bool freeze{false};
};

struct ConstraintSystem {
    struct StateRange {
        int start;
        int size;
    };
    void findConstraints();
    void updateCurrentState();
    void step(double delta_t);

    [[nodiscard]] Eigen::MatrixXd calcInertiaTerm(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q) const;
    /// \brief nonsmoothNewton method solver, Siggraph 19: Non-smooth Newton Methods for Deformable Multi-body Dynamics
    /// \param: delta_t: time step of simulation
    /// \return: q and q_dot after step
    [[nodiscard]] std::pair<Eigen::VectorXd, Eigen::VectorXd> nonsmoothNewton(double delta_t);
    /// \brief get next gv and q
    std::pair<Eigen::VectorXd, Eigen::VectorXd> integration(const Eigen::VectorXd &q_minus,
                                                            const Eigen::VectorXd &gv_minus,
                                                            const Eigen::VectorXd &next_step_gv, double delta_t);
    void updateConfiguration(const Eigen::VectorXd &gv, const Eigen::VectorXd &q);

    std::tuple<double, Eigen::MatrixXd, Eigen::MatrixXd> getContactParam(const ContactParam &param);
    std::tuple<double, Eigen::MatrixXd> getLimitParam(double h, const Eigen::VectorXd &q_minus,
                                                      const LimitParam &param);

    int dof{0};
    int config_length{0};
    // rigid/multibody/particles
    std::unordered_map<geometry::Primitive *, PhysicsObject> objects;
    // state range of generalized velocity
    std::unordered_map<geometry::Primitive *, StateRange> state_ranges;
    // state range of q
    std::unordered_map<geometry::Primitive *, StateRange> config_state_ranges;

    std::unordered_map<Object *, Eigen::MatrixXd> Jacobi;

    Eigen::MatrixXd inertia_term;
    Eigen::VectorXd C_term;

    // q
    Eigen::VectorXd configuration;
    // gv
    Eigen::VectorXd generalized_velocity;
    // tau
    Eigen::VectorXd generalized_force;

    std::vector<ObjectCollision> collision_pairs;
    // constrains param
    std::vector<ContactParam> contact_params;
    std::vector<LimitParam> limit_params;
    Constraints<ContactFrictionConstraint, JointLimitConstraint> constraints;
};

/// \brief objects with constraints between each other should put into a Simulation Cluster
class SimulationCluster {
public:
    void addObject(geometry::Primitive *prim, const PhysicsObject &object);
    void addCollision(const ObjectCollision &collision);
    bool exist(geometry::Primitive *prim) const;
    void step(double delta_t);

private:
    // rigid/multibody/particles
    ConstraintSystem system;
    // materials which can not be sim together (cloth, elastic, fluid)
    std::unordered_map<geometry::Primitive *, PhysicsObject> objects;
};

class PhysicsSimulator : public utils::EventBundle {
public:
    PhysicsSimulator(Duration time_step = 20ms) : time_step_(time_step) {}
    void bindScene(Scene *scene);
    void unbindScene(Scene *scene);
    void addObject(Object *obj);
    void addObjectGroup(ObjectGroup *obj_group);

    void update(const std::vector<ObjectCollision> &collisions);
    std::vector<ObjectCollision> collisionDetection();

private:
    void clustersGenerate(const std::vector<ObjectCollision> &collisions);

    std::vector<SimulationCluster> clusters_;
    std::unordered_map<geometry::Primitive *, PhysicsObject> phyx_object_map_;
    CollisionSystem collision_system_;

    Duration time_step_;
};

} // namespace physics
} // namespace vernon

#endif
