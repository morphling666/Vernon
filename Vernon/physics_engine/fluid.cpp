#include "fluid.h"
#include "geometry/plane.h"
#include "utils/utils.h"

namespace Vernon {
namespace PhysicsEngine {

Fluid::Fluid() : PhysicsMaterial(PhysicsMaterialType::Fluid), solver_type(SHALLOW_WAVE) {}

void Fluid::prepare() {
    // Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    // plane->getVertices(particle);
    // init_particle = particle;
    // height.resize(plane->MLevel() + 1);
    // velocity.resize(plane->MLevel() + 1);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     std::vector<float> tmp_height;
    //     std::vector<float> tmp_v;
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         tmp_height.emplace_back(particle[i * (plane->NLevel() + 1) + j].y() + 1.0f);
    //         tmp_v.emplace_back(0.0f);
    //     }
    //     height[i] = tmp_height;
    //     velocity[i] = tmp_v;
    // }
    // old_height = height;
    // new_height = height;
}

int tt = 0;

void Fluid::reset() {
    // particle = init_particle;
    // Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    // plane->updateVertex(particle);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         height[i][j] = particle[i * (plane->NLevel() + 1) + j].y() + 1.0f;
    //         velocity[i][j] = 0.0f;
    //     }
    // }
    // old_height = height;
    // tt = 0;
}

void Fluid::update(float delta_t) {
    switch (solver_type) {
    case SHALLOW_WAVE:
        ShallowWaveSolver(delta_t);
        break;
    case SPH:
    default:
        throw std::runtime_error("Unsupported simlation model");
    }
}

void Fluid::PCGSolver(Eigen::MatrixXf &b, std::vector<std::vector<bool>> &tags) {
    // Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    // Eigen::MatrixXf A(plane->MLevel() + 1, plane->MLevel() + 1);
    // Eigen::MatrixXf v(plane->MLevel() + 1, plane->NLevel() + 1);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->MLevel(); ++j) {
    //         if (i == j && (i == 0 || i == plane->MLevel()))
    //             A(i, j) = 1.0f;
    //         else if (i == j && i > 0 & i < plane->MLevel())
    //             A(i, j) = 2.0f;
    //         else if ((i - 1 == j || i == j - 1) && i > 0 & i < plane->MLevel())
    //             A(i, j) = -1.0f;
    //         else
    //             A(i, j) = 0.0f;
    //     }
    // }
    // Utils::LinearEquationSolver(A, v, b);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         velocity[i][j] = v(i, j);
    //     }
    // }
}

void Fluid::ShallowWaveSolver(float delta_t) {
    // float dampling = 0.996;
    // float rate = 0.005;
    // float gamma = 0.1;
    // Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    // // srand((unsigned)time(NULL));
    // std::vector<std::vector<bool>> tags(plane->MLevel() + 1, std::vector<bool>(plane->NLevel() + 1, false));
    // std::vector<std::vector<float>> low_height = height;
    // if (tt == 0)
    //     low_height[5][5] = 0.8f;
    // Eigen::MatrixXf b(plane->MLevel() + 1, plane->NLevel() + 1);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         new_height[i][j] = height[i][j] + dampling * (height[i][j] - old_height[i][j]);
    //         if (i > 0)
    //             new_height[i][j] += rate * (height[i - 1][j] - height[i][j]);
    //         if (i < plane->MLevel())
    //             new_height[i][j] += rate * (height[i + 1][j] - height[i][j]);
    //         if (j > 0)
    //             new_height[i][j] += rate * (height[i][j - 1] - height[i][j]);
    //         if (j < plane->NLevel())
    //             new_height[i][j] += rate * (height[i][j + 1] - height[i][j]);
    //         // low_height[i][j] = static_cast<float>(rand()) /
    //         // static_cast<float>(RAND_MAX);
    //     }
    // }
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         b(i, j) = 0.0f; //(new_height[i][j] - low_height[i][j]) / rate;
    //     }
    // }
    // b(5, 5) = (new_height[5][5] - low_height[5][5]) / rate;
    // tt++;
    // PCGSolver(b, tags);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         if (i > 0)
    //             new_height[i][j] += rate * gamma * (velocity[i - 1][j] - velocity[i][j]);
    //         if (i < plane->MLevel())
    //             new_height[i][j] += rate * gamma * (velocity[i + 1][j] - velocity[i][j]);
    //         if (j > 0)
    //             new_height[i][j] += rate * gamma * (velocity[i][j - 1] - velocity[i][j]);
    //         if (j < plane->NLevel())
    //             new_height[i][j] += rate * gamma * (velocity[i][j + 1] - velocity[i][j]);
    //         old_height[i][j] = height[i][j];
    //         height[i][j] = new_height[i][j];
    //     }
    // }
}

void Fluid::collide(const CollisionEvent &event, PhysicsMaterial &physics_material) {
    physics_material.collide(event, *this);
}

void Fluid::collide(const CollisionEvent &event, RigidBody &rigid_body) {}

void Fluid::collide(const CollisionEvent &event, Cloth &cloth) {}

void Fluid::postprocessStatus() {
    // Geometry::Plane *plane = dynamic_cast<Geometry::Plane *>(obj);
    // for (int i = 0; i <= plane->MLevel(); ++i) {
    //     for (int j = 0; j <= plane->NLevel(); ++j) {
    //         particle[i * (plane->NLevel() + 1) + j].y() = new_height[i][j] - 1.0f;
    //     }
    // }
    // plane->updateVertex(particle);
}

} // namespace PhysicsEngine
} // namespace Vernon
