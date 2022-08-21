#ifndef UTILS_H
#define UTILS_H

#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace Vernon {

Eigen::MatrixXf pinv(Eigen::MatrixXf &A);
void LinearEquationSolver(Eigen::MatrixXf &A, Eigen::MatrixXf &X, Eigen::MatrixXf &b);
float sign_utils(float x);

template<int row, int col>
void printMatrix(glm::mat<row, col, float> &mat) {
    for (int i = 0; i < row; ++i) {
        for (int j = 0; j < col; ++j) {
            printf("%f ", mat[i][j]);
        }
        printf("\n");
    }
}

template<typename T>
void downSampling(std::vector<T> &data, float freq) {
    assert(freq > 0);
    std::vector<T> tmp;
    int data_size = data.size();
    int stride = std::max(1, static_cast<int>(data_size * freq));
    for(int i = 0; i < data_size; i += stride) {
        tmp.emplace_back(data[i]);
    }
    data = tmp;
}

template<typename T>
T lerp(T a, T b, T t) {
    return a + t * (b - a);
}

}

#endif
