#include "utils.h"
#include <iostream>
using namespace std;
using namespace Eigen;

namespace Vernon {

MatrixXf pinv(MatrixXf &A)
{
    /*
    A = U * S * V.transpose()
    A.pinv() = V * S.inv * U.transpose()
    A.pinv() * A = I
    */
    Eigen::JacobiSVD<Eigen::MatrixXf> svd(A, Eigen::ComputeFullU | Eigen::ComputeFullV);
    int row = A.rows();
    int col = A.cols();
    int k = min(row,col);
    MatrixXf A_inv = Eigen::MatrixXf::Zero(col,row);
    MatrixXf singularValues = svd.singularValues();
    MatrixXf singularValues_inv = Eigen::MatrixXf::Zero(col, row);
    for (int i = 0; i < k; ++i)
    {
        singularValues_inv(i, i) = 1.0f / singularValues(i);
    }
    A_inv = svd.matrixV() * singularValues_inv * svd.matrixU().transpose();

    return A_inv;

}

void LinearEquationSolver(Eigen::MatrixXf &A, Eigen::MatrixXf &X, Eigen::MatrixXf &b) {
    X = pinv(A) * b;
    //X = A.inverse() * b;
}

float sign(float x) {
    if (x == 0.0)
        return 0.0f;
    else if (x > 0.0)
        return 1.0;
    else
        return -1.0;
}

Eigen::Vector3f rotateWithAxis(Eigen::Vector3f &vec, Eigen::Vector3f &axis, float sin_theta, float cos_theta) {
    // Rodrigues’ Rotation Formula
    // v′ = v cosθ + u × v * sinθ + (u . v) u (1 − cosθ)
    return vec * cos_theta + axis.cross(vec) * sin_theta + axis.dot(vec) * (1.0 - cos_theta) * axis;
}

Eigen::Vector3f projection(Eigen::Vector3f &normal, Eigen::Vector3f &dir) {
    float cos_theta = normal.dot(dir) / (normal.norm() * dir.norm());
    Vector3f orth = (cos_theta * dir.norm()) * normal;
    return dir - orth;
}

void dumpPixelToFile(const std::string &filename, int width, int height, void *pixels) {
    cv::Mat img(height, width, CV_8UC4, pixels);
    for (int i = 0; i < height / 2; ++i) {
        cv::Mat tmp = img.row(i).clone();
        img.row(i) = img.row(height - 1 - i) + 0;
        img.row(height - 1 - i) = tmp + 0;
    }
    cv::imwrite(filename, img);
}

int firstMissingPositive(vector<int> &nums) {
    int n = nums.size();
    for (int i = 0; i < n; ++i) {
        while (nums[i] > 0 && nums[i] <= n && nums[nums[i] - 1] != nums[i]) {
            swap(nums[nums[i] - 1], nums[i]);
        }
    }
    for (int i = 0; i < n; ++i) {
        if (nums[i] != i + 1) {
            return i + 1;
        }
    }
    return n + 1;
}

bool lineSegmentIntersect2D(double x1, double y1, double x2, double y2,
                            double x3, double y3, double x4, double y4,
                            double *x, double *y) {
    double mua,mub;
    double denom,numera,numerb;
    float eps = 1e-6;
    denom  = (y4-y3) * (x2-x1) - (x4-x3) * (y2-y1);
    numera = (x4-x3) * (y1-y3) - (y4-y3) * (x1-x3);
    numerb = (x2-x1) * (y1-y3) - (y2-y1) * (x1-x3);

    /* Are the line coincident? */
    if (abs(numera) < eps && abs(numerb) < eps && abs(denom) < eps) {
    *x = (x1 + x2) / 2;
    *y = (y1 + y2) / 2;
    return true;
    }

    /* Are the line parallel */
    if (abs(denom) < eps) {
    *x = 0;
    *y = 0;
    return false;
    }

    /* Is the intersection along the the segments */
    mua = numera / denom;
    mub = numerb / denom;
    if (mua < 0 || mua > 1 || mub < 0 || mub > 1) {
    *x = 0;
    *y = 0;
    return false;
    }
    *x = x1 + mua * (x2 - x1);
    *y = y1 + mua * (y2 - y1);
    return true;
}

bool lineSegmentIntersectWithTriangle2D(const Vector2f &x1, const Vector2f &x2, const Vector2f &x3,
                                        const Vector2f &p1, const Vector2f &p2) {
//    Vector2f e1 = x2 - x1;
//    Vector2f e2 = x3 - x1;
//    Vector2f e3 = x3 - x2;
//    Vector2f e4 = p2 - p1;
//    vector<Vector2f> dir_vector;
//    dir_vector.emplace_back(Vector2f(e1.y(), -e1.x()));
//    dir_vector.emplace_back(Vector2f(e2.y(), -e2.x()));
//    dir_vector.emplace_back(Vector2f(e3.y(), -e3.x()));
//    dir_vector.emplace_back(Vector2f(e4.y(), -e4.x()));
//    bool intersect = true;
//    for (size_t i = 0; i < dir_vector.size(); ++i) {
//        pair<float, float> x_range{numeric_limits<float>::max(), numeric_limits<float>::min()};
//        pair<float, float> p_range{numeric_limits<float>::max(), numeric_limits<float>::min()};
//        float scalar_x1 = x1.dot(dir_vector[i]);
//        x_range.first = scalar_x1 < x_range.first? scalar_x1: x_range.first;
//        x_range.second = scalar_x1 > x_range.second? scalar_x1: x_range.second;
//        float scalar_x2 = x2.dot(dir_vector[i]);
//        x_range.first = scalar_x2 < x_range.first? scalar_x2: x_range.first;
//        x_range.second = scalar_x2 > x_range.second? scalar_x2: x_range.second;
//        float scalar_x3 = x3.dot(dir_vector[i]);
//        x_range.first = scalar_x3 < x_range.first? scalar_x3: x_range.first;
//        x_range.second = scalar_x3 > x_range.second? scalar_x3: x_range.second;
//        float scalar_p1 = p1.dot(dir_vector[i]);
//        p_range.first = scalar_p1 < p_range.first? scalar_p1: p_range.first;
//        p_range.second = scalar_p1 > p_range.second? scalar_p1: p_range.second;
//        float scalar_p2 = p2.dot(dir_vector[i]);
//        p_range.first = scalar_p2 < p_range.first? scalar_p2: p_range.first;
//        p_range.second = scalar_p2 > p_range.second? scalar_p2: p_range.second;
//        cout<<"x_range="<<x_range.first<<", "<<x_range.second<<endl;
//        cout<<"p_range="<<p_range.first<<", "<<p_range.second<<endl;
//        if (std::max(x_range.first, p_range.first) > std::min(x_range.second, p_range.second)) {
//            intersect = false;
//            break;
//        }
//    }
//    return intersect;
    double x,y;
    bool intersect1 = lineSegmentIntersect2D((double)x1.x(), (double)x1.y(), (double)x2.x(), (double)x2.y(), (double)p1.x(),
                                             (double)p1.y(), (double)p2.x(), (double)p2.y(), &x, &y);
    bool intersect2 = lineSegmentIntersect2D((double)x1.x(), (double)x1.y(), (double)x3.x(), (double)x3.y(), (double)p1.x(),
                                             (double)p1.y(), (double)p2.x(), (double)p2.y(), &x, &y);
    bool intersect3 = lineSegmentIntersect2D((double)x2.x(), (double)x2.y(), (double)x3.x(), (double)x3.y(), (double)p1.x(),
                                             (double)p1.y(), (double)p2.x(), (double)p2.y(), &x, &y);
    return intersect1 || intersect2 || intersect3;
}


}
