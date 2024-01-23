#ifndef LIQUID_H
#define LIQUID_H

#include "geometry/mesh/mesh.h"
#include "geometry/object.h"
#include "physics_material.h"

namespace Vernon {
namespace PhysicsEngine {

// reference: Water Wave Packets, siggraph17

struct WaveRectangle {
    WaveRectangle();
    WaveRectangle(const Eigen::Vector3f &bottom_left_, const Eigen::Vector3f &top_right_,
                  const Eigen::Vector3f &ref_dir);
    float width;
    float height;
    Eigen::Vector3f bottom_center;
    Eigen::Vector3f bottom_left;
    Eigen::Vector3f top_right;
    Eigen::Vector3f height_dir;
};

struct WavePacket {
    enum WavePacketEvent { No_WaveEvent, Reflection, Dispresion, Viscosity, Surface_Contamination, Dissipation };
    WavePacket();
    WavePacket(const WaveRectangle &rec, const Eigen::Vector3f &v1, const Eigen::Vector3f &v2, float a, float k_min,
               float k_max, float delta, float g = 9.8, float rou = 1.0);
    float angularFrequency(float h);
    float groupVelocity(float h);
    float phaseVelocity(float h);
    float angularFrequency(float k, float h);
    float groupVelocity(float k, float h);
    float phaseVelocity(float k, float h);
    float vertexDistance();
    float groupVelocityDistance(float h);
    float groupVelocityAngle();
    float lambda();
    float steepness(float h);
    std::pair<WavePacket, WavePacket> dispersiveSubdivision();
    std::pair<WavePacket, WavePacket> geometricSubdivision();
    Eigen::Vector3f mapToLocalCoord(Eigen::Vector3f &pos);
    void updatePacket(float delta_t, float new_height, int N, WavePacketEvent event = No_WaveEvent);
    float amplitude;
    float wavenumber;
    float min_wavenumber;
    float max_wavenumber;
    float surface_tension;
    float gravity;
    float water_density;
    WaveRectangle extent;
    Eigen::Vector3f p1;
    Eigen::Vector3f p2;
    float Xpg;
    float Xg;
    float wave_length;
};

class Liquid : public PhysicsMaterial {
public:
    Liquid();
    std::shared_ptr<PhysicsMaterial> clone() const override { return std::make_shared<Liquid>(*this); }
    float evalPhi(float u, float v);
    float evalPhi(Eigen::Vector3f &x);
    void subdividePacket(float delta_t);
    void emitWavePacket(int num, float v, float delta_t);
    int allocatePacketID();
    void prepare() override;
    void reset() override;
    void update(float delta_t) override;
    void collide(const CollisionEvent &event, PhysicsMaterial &physics_material) override;
    void collide(const CollisionEvent &event, RigidBody &rigid_body) override;
    void collide(const CollisionEvent &event, Cloth &cloth) override;
    void postprocessStatus();
    ~Liquid() {}

protected:
    std::unordered_map<int, Eigen::Vector3f> particle;
    std::unordered_map<int, Eigen::Vector3f> init_particle;
    size_t M;
    size_t N;
    std::unordered_map<int, WavePacket> packets;
    std::unordered_set<int> packet_id_usage;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
