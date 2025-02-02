#ifndef SIMULATOR_H
#define SIMULATOR_H
#include "multibody.h"
#include "scene/collision_system.h"

namespace Vernon {

namespace PhysicsEngine {

struct ContactParam {
    Object *obj_a{nullptr};
    Object *obj_b{nullptr};
    Geometry::ColliderPair3f collider_pair;
    Eigen::Vector3d normal;
    Eigen::Vector3d tangent;
    Eigen::Vector3d bitangent;
};

struct LimitParam {
    Object *link{nullptr};
    Kinematics::JointLimit limit;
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

    void updateTransform(const Eigen::VectorXd &origin_q, const Eigen::VectorXd &q);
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
    std::unordered_map<Geometry::Primitive *, PhysicsObject> objects;
    // state range of generalized velocity
    std::unordered_map<Geometry::Primitive *, StateRange> state_ranges;
    // state range of q
    std::unordered_map<Geometry::Primitive *, StateRange> config_state_ranges;

    std::unordered_map<Object *, Eigen::MatrixXd> Jacobi;

    Eigen::MatrixXd inertia_term;
    Eigen::VectorXd C_term;

    // [dofxdof] from local to rest
    Eigen::MatrixXd transform;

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
    std::vector<SimulationCluster> clusters;
    std::unordered_map<Geometry::Primitive *, PhysicsObject> phyx_object_map;
    CollisionSystem collision_system;

    float _time_step;
    float _time_stamp;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif