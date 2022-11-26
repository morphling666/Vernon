#include "fluid.h"
#include "geometry/plane.h"
#include "utils/utils.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Fluid::Fluid(BoundBoxType type) {
    trait = FLUID;
    box_type = type;
}

Fluid::Fluid(Object *o, FluidSolver st) {
    solver_type = st;
    trait = FLUID;
    obj = dynamic_cast<Plane *>(o);
}

void Fluid::initStatus() {
    Plane *plane = dynamic_cast<Plane *>(obj);
    plane->getVertices(particle);
    init_particle = particle;
    height.resize(plane->M + 1);
    velocity.resize(plane->M + 1);
    for (size_t i = 0; i <= plane->M; ++i) {
        vector<float> tmp_height;
        vector<float> tmp_v;
        for (size_t j = 0; j <= plane->N; ++j) {
            tmp_height.emplace_back(particle[i * (plane->N + 1) + j].y() + 1.0f);
            tmp_v.emplace_back(0.0f);
        }
        height[i] = tmp_height;
        velocity[i] = tmp_v;
    }
    old_height = height;
    new_height = height;
}

int tt = 0;

void Fluid::resetStatus() {
    particle = init_particle;
    Plane *plane = dynamic_cast<Plane *>(obj);
    plane->updateVertex(particle);
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->N; ++j) {
            height[i][j] = particle[i * (plane->N + 1) + j].y() + 1.0f;
            velocity[i][j] = 0.0f;
        }
    }
    old_height = height;
    tt = 0;
}

void Fluid::preprocessStatus(float delta_t) {
    switch (solver_type) {
    case SHALLOW_WAVE:
        ShallowWaveSolver(delta_t);
        break;
    case SPH:
    default:
        throw std::runtime_error("Unsupported simlation model");
    }
}

void Fluid::PCGSolver(MatrixXf &b, vector<vector<bool>> &tags) {
    Plane *plane = dynamic_cast<Plane *>(obj);
    MatrixXf A(plane->M + 1, plane->M + 1);
    MatrixXf v(plane->M + 1, plane->N + 1);
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->M; ++j) {
            if (i == j && (i == 0 || i == plane->M))
                A(i, j) = 1.0f;
            else if (i == j && i > 0 & i < plane->M)
                A(i, j) = 2.0f;
            else if ((i - 1 == j || i == j - 1) && i > 0 & i < plane->M)
                A(i, j) = -1.0f;
            else
                A(i, j) = 0.0f;
        }
    }
    // cout<<A<<endl;
    LinearEquationSolver(A, v, b);
    cout << v << endl;
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->N; ++j) {
            velocity[i][j] = v(i, j);
        }
    }
}

void Fluid::ShallowWaveSolver(float delta_t) {
    float dampling = 0.996;
    float rate = 0.005;
    float gamma = 0.1;
    Plane *plane = dynamic_cast<Plane *>(obj);
    // srand((unsigned)time(NULL));
    vector<vector<bool>> tags(plane->M + 1, vector<bool>(plane->N + 1, false));
    vector<vector<float>> low_height = height;
    if (tt == 0)
        low_height[5][5] = 0.8f;
    MatrixXf b(plane->M + 1, plane->N + 1);
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->N; ++j) {
            new_height[i][j] =
                height[i][j] + dampling * (height[i][j] - old_height[i][j]);
            if (i > 0)
                new_height[i][j] += rate * (height[i - 1][j] - height[i][j]);
            if (i < plane->M)
                new_height[i][j] += rate * (height[i + 1][j] - height[i][j]);
            if (j > 0)
                new_height[i][j] += rate * (height[i][j - 1] - height[i][j]);
            if (j < plane->N)
                new_height[i][j] += rate * (height[i][j + 1] - height[i][j]);
            // low_height[i][j] = static_cast<float>(rand()) /
            // static_cast<float>(RAND_MAX);
        }
    }
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->N; ++j) {
            b(i, j) = 0.0f; //(new_height[i][j] - low_height[i][j]) / rate;
        }
    }
    b(5, 5) = (new_height[5][5] - low_height[5][5]) / rate;
    tt++;
    PCGSolver(b, tags);
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->N; ++j) {
            if (i > 0)
                new_height[i][j] +=
                    rate * gamma * (velocity[i - 1][j] - velocity[i][j]);
            if (i < plane->M)
                new_height[i][j] +=
                    rate * gamma * (velocity[i + 1][j] - velocity[i][j]);
            if (j > 0)
                new_height[i][j] +=
                    rate * gamma * (velocity[i][j - 1] - velocity[i][j]);
            if (j < plane->N)
                new_height[i][j] +=
                    rate * gamma * (velocity[i][j + 1] - velocity[i][j]);
            old_height[i][j] = height[i][j];
            height[i][j] = new_height[i][j];
        }
    }
}

void Fluid::collisionHandle(shared_ptr<PhysicalElement> &pe, float delta_t) {}

void Fluid::postprocessStatus() {
    Plane *plane = dynamic_cast<Plane *>(obj);
    for (size_t i = 0; i <= plane->M; ++i) {
        for (size_t j = 0; j <= plane->N; ++j) {
            particle[i * (plane->N + 1) + j].y() = new_height[i][j] - 1.0f;
        }
    }
    plane->updateVertex(particle);
}

}
