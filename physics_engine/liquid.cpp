#include "liquid.h"
#include "geometry/plane.h"
#include "utils/utils.h"

namespace Vernon {
namespace PhysicsEngine {

WaveRectangle::WaveRectangle() {}

WaveRectangle::WaveRectangle(const Eigen::Vector3f &bottom_left_, const Eigen::Vector3f &top_right_,
                             const Eigen::Vector3f &ref_dir) {
    bottom_left = bottom_left_;
    top_right = top_right_;
    Eigen::Vector3f cross_dir = top_right_ - bottom_left_;
    Eigen::Vector3f width_dir = Utils::projection(ref_dir, cross_dir);
    height_dir = cross_dir - width_dir;
    height = height_dir.norm();
    width = width_dir.norm();
    Eigen::Vector3f bottom_right = bottom_left_ + width_dir;
    bottom_center = (bottom_left_ + bottom_right) / 2.0;
}

WaveRectangle::WaveRectangle(const WaveRectangle &rec) {
    width = rec.width;
    height = rec.height;
    bottom_center = rec.bottom_center;
    bottom_left = rec.bottom_left;
    top_right = rec.top_right;
    height_dir = rec.height_dir;
}

WaveRectangle &WaveRectangle::operator=(const WaveRectangle &rec) {
    width = rec.width;
    height = rec.height;
    bottom_center = rec.bottom_center;
    bottom_left = rec.bottom_left;
    top_right = rec.top_right;
    height_dir = rec.height_dir;
    return *this;
}

WavePacket::WavePacket() {}

WavePacket::WavePacket(const WaveRectangle &rec, const Eigen::Vector3f &v1, const Eigen::Vector3f &v2, float a,
                       float k_min, float k_max, float delta, float g, float rou)
    : amplitude(a), min_wavenumber(k_min), max_wavenumber(k_max), surface_tension(delta), gravity(g),
      water_density(rou), extent(rec), p1(v1), p2(v2) {
    wavenumber = (k_min + k_max) / 2.0;
    Xpg = 0.0;
    Xg = 0.0;
    wave_length = 3.0 * lambda();
}

WavePacket::WavePacket(const WavePacket &wave) {
    amplitude = wave.amplitude;
    min_wavenumber = wave.min_wavenumber;
    max_wavenumber = wave.max_wavenumber;
    wavenumber = wave.wavenumber;
    surface_tension = wave.surface_tension;
    gravity = wave.gravity;
    water_density = wave.water_density;
    extent = wave.extent;
    p1 = wave.p1;
    p2 = wave.p2;
    Xpg = wave.Xpg;
    wave_length = wave.wave_length;
}

WavePacket &WavePacket::operator=(const WavePacket &wave) {
    amplitude = wave.amplitude;
    min_wavenumber = wave.min_wavenumber;
    max_wavenumber = wave.max_wavenumber;
    wavenumber = wave.wavenumber;
    surface_tension = wave.surface_tension;
    gravity = wave.gravity;
    water_density = wave.water_density;
    extent = wave.extent;
    p1 = wave.p1;
    p2 = wave.p2;
    Xpg = wave.Xpg;
    wave_length = wave.wave_length;
    return *this;
}

float WavePacket::lambda() { return 2.0 * PI / wavenumber; }

float WavePacket::steepness(float h) { return h * wavenumber / (2.0 * PI); }

float WavePacket::vertexDistance() { return (p1 - p2).norm(); }

float WavePacket::groupVelocityDistance(float h) {
    return groupVelocity(max_wavenumber, h) - groupVelocity(min_wavenumber, h);
}

float WavePacket::angularFrequency(float k, float h) {
    return std::sqrt((gravity * k + surface_tension * pow(k, 3.0) / water_density) * std::tanh(k * h));
}

float WavePacket::groupVelocity(float k, float h) {
    float tmp1 = h * (gravity * k + surface_tension * pow(k, 3.0) / water_density) / pow(std::cosh(k * h), 2.0);
    float tmp2 = (gravity + 3.0 * surface_tension * pow(k, 2.0) / water_density) * std::tanh(k * h);
    return (tmp1 + tmp2) / (2.0 * angularFrequency(k, h));
}

float WavePacket::phaseVelocity(float k, float h) {
    return std::sqrt((gravity / k + surface_tension * k / water_density) * std::tanh(k * h));
}

float WavePacket::angularFrequency(float h) { return angularFrequency(wavenumber, h); }

float WavePacket::groupVelocity(float h) { return groupVelocity(wavenumber, h); }

float WavePacket::phaseVelocity(float h) { return phaseVelocity(wavenumber, h); }

float WavePacket::groupVelocityAngle() {
    Eigen::Vector3f p1_dir = (p1 - extent.bottom_center).normalized();
    Eigen::Vector3f p2_dir = (p2 - extent.bottom_center).normalized();
    return std::acos(p1_dir.dot(p2_dir));
}

std::pair<WavePacket, WavePacket> WavePacket::dispersiveSubdivision() {
    float sub_k = (max_wavenumber + min_wavenumber) / 2.0;
    float k1 = (min_wavenumber + sub_k) / 2.0;
    float k2 = (sub_k + max_wavenumber) / 2.0;
    float am1 = amplitude * k2 *
                std::sqrt((water_density * gravity + surface_tension * wavenumber * wavenumber) /
                          (water_density * gravity * (k1 * k1 + k2 * k2) + 2.0 * surface_tension * k1 * k1 * k2 * k2));
    float am2 = am1 * k1 / k2;
    WavePacket left(extent, p1, p2, am1, min_wavenumber, sub_k, surface_tension);
    WavePacket right(extent, p1, p2, am2, sub_k, max_wavenumber, surface_tension);
    left.wave_length = (wave_length - 3 * lambda()) / 2.0;
    right.wave_length = left.wave_length;
    return {left, right};
}

std::pair<WavePacket, WavePacket> WavePacket::geometricSubdivision() {
    Eigen::Vector3f sub_p = (p1 + p2) / 2.0;
    float am = amplitude / std::sqrt(2);
    WavePacket left(extent, p1, sub_p, am, min_wavenumber, max_wavenumber, surface_tension);
    WavePacket right(extent, sub_p, p2, am, min_wavenumber, max_wavenumber, surface_tension);
    left.wave_length = right.wave_length = wave_length;
    return {left, right};
}

Eigen::Vector3f WavePacket::mapToLocalCoord(Eigen::Vector3f &pos) {
    float dist = (pos - extent.bottom_center).norm();
    Eigen::Vector3f top_center = (p1 + p2) / 2.0;
    Eigen::Vector3f center_dir = top_center - extent.bottom_center;
    Eigen::Vector3f p_map = extent.bottom_center + dist * center_dir.normalized();
    // cout<<"coord="<<p_map - top_center<<endl;
    return p_map - top_center;
    // return p_map - (Xg * center_dir.normalized() + extent.bottom_center);
}

void WavePacket::updatePacket(float delta_t, float new_height, int N, WavePacketEvent event) {
    Xpg += delta_t * (phaseVelocity(new_height) - groupVelocity(new_height));
    Xg += delta_t * groupVelocity(new_height);
    float A_origin = (p1 - p2).norm() * wave_length;
    // wave_length += delta_t * std::abs(groupVelocityDistance(new_height));
    wave_length += delta_t * groupVelocityDistance(new_height);
    float prev_k = wavenumber;
    float tmp_wavennumber = wavenumber;
    // wavenumber = angularFrequency(new_height) / phaseVelocity(new_height);
    do {
        tmp_wavennumber = wavenumber;
        wavenumber = angularFrequency(new_height) / phaseVelocity(new_height);
        // cout<<"error="<<std::abs(tmp_wavennumber- wavenumber)<<endl;
    } while (std::abs(tmp_wavennumber - wavenumber) > 1e-5);
    p1 += delta_t * groupVelocity(new_height) * (p1 - extent.bottom_center).normalized();
    p2 += delta_t * groupVelocity(new_height) * (p2 - extent.bottom_center).normalized();
    float A_next = (p1 - p2).norm() * wave_length;
    amplitude = amplitude * std::sqrt((water_density * gravity + surface_tension * prev_k * prev_k) * A_origin /
                                      ((water_density * gravity + surface_tension * wavenumber * wavenumber) * A_next));
    float viscosity = 1e-6;
    float beta = 100;
    float N_target = 50;
    float alpha = 1.0 + beta * std::pow(std::max(0.0f, N / N_target - 1.0f), 2.0);

    switch (event) {
    case Viscosity:
        amplitude += delta_t * (-2.0 * viscosity * wavenumber * wavenumber * amplitude);
        break;
    case Surface_Contamination:
        amplitude += delta_t * (-viscosity * wavenumber * amplitude *
                                std::pow(angularFrequency(new_height) / (2.0 * viscosity), 0.5) / 2.0);
        break;
    case Dissipation:
        amplitude =
            amplitude *
            std::exp(-(2.0 * viscosity * wavenumber * wavenumber +
                       viscosity * wavenumber * std::pow(angularFrequency(new_height) / (2.0 * viscosity), 0.5)) *
                     alpha * delta_t);
        break;
    case Reflection:
        break;
    default:
        break;
    }
}

Liquid::Liquid(Utils::BoundBoxType type) {
    trait = FLUID;
    box_type = type;
}

Liquid::Liquid(Geometry::Object *o) {
    trait = FLUID;
    obj = dynamic_cast<Geometry::Plane *>(o);
}

void Liquid::initStatus() {
    Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    plane->getVertices(particle);
    init_particle = particle;
    int id = allocatePacketID();
    WaveRectangle rec(Eigen::Vector3f(-1, 0, -1), Eigen::Vector3f(1, 0, 1), Eigen::Vector3f(0, 0, 1));
    packets[id] = WavePacket(rec, Eigen::Vector3f(-0.1, 0, 1), Eigen::Vector3f(0.1, 0, 1), 2.0, 0.02, 0.08, 0.072);
    //    id = allocatePacketID();
    //    cout<<"id2="<<id<<endl;
    //    WaveRectangle rec1(Vector3f(-30, 0, -1), Vector3f(-28, 0, 1), Vector3f(0, 0, 1));
    //    packets[id] = WavePacket(rec1, Vector3f(-29.1, 0, 1), Vector3f(-28.9, 0, 1), 6.0, 0.02, 0.08, 0.072);
}

void Liquid::resetStatus() {
    particle = init_particle;
    packet_id_usage.clear();
    packets.clear();
    dynamic_cast<Geometry::PolygonMesh *>(obj)->updateVertex(particle);
}

float Liquid::evalPhi(float u, float v) {
    u = u > 1.0 ? 1.0 : u;
    v = v > 1.0 ? 1.0 : v;
    return (1.0 - std::cos(2.0 * PI * u)) * (1.0 - std::cos(2.0 * PI * v)) / 4.0;
}

float Liquid::evalPhi(Eigen::Vector3f &x) {
    // cout<<"phi="<<exp(-x.squaredNorm())<<endl;
    return std::exp(-x.squaredNorm());
}

int Liquid::allocatePacketID() {
    int size = packet_id_usage.size();
    int id = -1;
    for (int i = 0; i < size; ++i) {
        if (packet_id_usage.find(i) == packet_id_usage.end()) {
            id = i;
            break;
        }
    }
    if (id == -1)
        id = size;
    packet_id_usage.insert(id);
    return id;
}

void Liquid::subdividePacket(float delta_t) {
    std::vector<int> packets_to_erase;
    std::vector<WavePacket> packets_to_subdivide;
    for (auto it = packets.begin(); it != packets.end(); ++it) {
        int i = it->first;
        if (packets[i].amplitude < 1e-6)
            packets_to_erase.emplace_back(i);
        if (packets[i].vertexDistance() > 3.0 * packets[i].lambda() ||
            packets[i].groupVelocityAngle() > PI / 5.0) { // dist > 3 * lambda or angle > 18
            std::pair<WavePacket, WavePacket> sub_wave = packets[i].geometricSubdivision();
            packets_to_subdivide.emplace_back(sub_wave.first);
            packets_to_subdivide.emplace_back(sub_wave.second);
            packets_to_erase.emplace_back(i);
        } else if (packets[i].wave_length > 1.3 * 3.0 * packets[i].lambda()) { // l > 1.3 * l0
            std::pair<WavePacket, WavePacket> sub_wave = packets[i].dispersiveSubdivision();
            packets_to_subdivide.emplace_back(sub_wave.first);
            packets_to_subdivide.emplace_back(sub_wave.second);
            packets_to_erase.emplace_back(i);
        }
    }
    for (auto it = packets_to_erase.begin(); it != packets_to_erase.end(); ++it) {
        packets.erase(*it);
        packet_id_usage.erase(*it);
    }
    for (auto it = packets_to_subdivide.begin(); it != packets_to_subdivide.end(); ++it) {
        int packet_id = allocatePacketID();
        packets[packet_id] = *it;
    }
}

float prev_x = -30;
void Liquid::emitWavePacket(int num, float v, float delta_t) {
    srand((unsigned)time(NULL));
    float gravity = 9.8;
    for (int i = 0; i < num; ++i) {
        float theta = 2 * PI * (rand() % 40) / 180.0;
        float k = gravity / (v * v * std::pow(std::cos(theta), 2.0));
        int id = allocatePacketID();
        float left = prev_x + v * delta_t;
        WaveRectangle rec1(Eigen::Vector3f(left, 0, -1), Eigen::Vector3f(left + 2.0, 0, 1), Eigen::Vector3f(0, 0, 1));
        packets[id] = WavePacket(rec1, Eigen::Vector3f(left + 0.9, 0, 1), Eigen::Vector3f(left + 1.1, 0, 1), 2.0,
                                 k * 0.5, k * 1.5, 0.072);
    }
    prev_x = prev_x + v * delta_t;
}

void Liquid::preprocessStatus(float delta_t) {
    // cout<<"times="<<delta_t<<endl;
    emitWavePacket(1, 100.0, delta_t);
    int size = packets.size();
    for (auto vert = particle.begin(); vert != particle.end(); ++vert) {
        float height = 0.0;
        for (auto it = packets.begin(); it != packets.end(); ++it) {
            int i = it->first;
            Eigen::Vector3f coord = packets[i].mapToLocalCoord(vert->second);
            height += packets[i].amplitude * evalPhi(coord) *
                      std::cos(it->second.wavenumber * (coord.norm() - packets[i].Xpg));
        }
        vert->second.y() = height;
    }
    for (auto it = packets.begin(); it != packets.end(); ++it) {
        int i = it->first;
        packets[i].updatePacket(delta_t, 100.0, size, WavePacket::Dissipation);
    }
    subdividePacket(delta_t);
}

void Liquid::collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t) {}

void Liquid::postprocessStatus() {
    Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    plane->updateVertex(particle);
}

} // namespace PhysicsEngine
} // namespace Vernon
