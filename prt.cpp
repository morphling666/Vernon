#include "prt.h"
#include "iostream"
#include <random>
using namespace std;
using namespace Eigen;

PrecomputedRadianceTransfer::PrecomputedRadianceTransfer() {}

PrecomputedRadianceTransfer::PrecomputedRadianceTransfer(int &width, int &height, int order) {
    cubemapDirs.reserve(6 * width * height);
    for (int i = 0; i < 6; i++)
    {
        Eigen::Vector3f faceDirX = cubemapFaceDirections[i][0];
        Eigen::Vector3f faceDirY = cubemapFaceDirections[i][1];
        Eigen::Vector3f faceDirZ = cubemapFaceDirections[i][2];
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                float u = 2 * ((x + 0.5) / width) - 1;
                float v = 2 * ((y + 0.5) / height) - 1;
                Eigen::Vector3f dir = (faceDirX * u + faceDirY * v + faceDirZ).normalized();
                int index = i * width * height + y * width + x;
                cubemapDirs[index] = dir;
            }
        }
    }
    SHOrder = order;
}

vector<float> &PrecomputedRadianceTransfer::PrecomputeCubemapSHStage1(const int &width, const int &height,
                                                      vector<Vector3f> &pixels) {
    //cout<<pixels.size()<<endl;
    light_coeff.resize(3 * SHOrder * SHOrder, 0.0f);
    //cout<<"co="<<coeff_index<<endl;
    for (int i = 0; i < 6; i++)
    {
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                int coeff_index = 0;
                int index = i * width * height + y * width + x;
                float dw = CalcArea(x, y, width, height);
                for(int l = 0; l < SHOrder; ++l) {
                    for(int m = -l; m <= l; ++m){
                        //cout<<"idx="<<index<<endl;
                        Vector3d dir(cubemapDirs[index].x(), cubemapDirs[index].y(), cubemapDirs[index].z());
                        double coeff = sh.EvalSH(l, m, dir) * dw;
                        //cout<<"sh="<<sh.EvalSH(l, m, dir)<<",area="<<dw<<endl;
                        light_coeff[coeff_index] += coeff * pixels[index].x();
                        light_coeff[coeff_index + 1] += coeff * pixels[index].y();
                        light_coeff[coeff_index + 2] += coeff * pixels[index].z();
                        coeff_index += 3;
                    }
                }
            }
        }
    }
//    for (int i = 0; i < 6; i++)
//    {
//        for (int y = 0; y < height; y++)
//        {
//            for (int x = 0; x < width; x++)
//            {
//                int coeff_index = 0;
//                float r = 0.0f;
//                float g = 0.0f;
//                float b = 0.0f;
//                int index = i * width * height + y * width + x;
//                for(int l = 0; l < SHOrder; ++l) {
//                    for(int m = -l; m <= l; ++m) {
//                        Vector3d dir(cubemapDirs[index].x(), cubemapDirs[index].y(), cubemapDirs[index].z());
//                        double coeff = sh.EvalSH(l, m, dir);
//                        r += coeff * light_coeff[coeff_index];
//                        g += coeff * light_coeff[coeff_index + 1];
//                        b += coeff * light_coeff[coeff_index + 2];
//                        coeff_index += 3;
//                    }
//                }
//                cout<<"r="<<r <<", r=" << pixels[index].x()<<endl;
//                cout<<"g="<<g <<",g=" << pixels[index].y()<<endl;
//                cout<<"b="<<b <<",b=" << pixels[index].z()<<endl;
//                cout<<endl;
//            }
//        }
//    }
    return light_coeff;
}

vector<vector<float>> &PrecomputedRadianceTransfer::PrecomputeCubemapSHStage2(const int &width, const int &height,
                                                                        vector<Vector3f> &normals) {
    transport_coeff.resize(normals.size());
    //cout<<"normal size="<<normals.size()<<endl;
    for(size_t k = 0; k < normals.size(); ++k) {
        vector<float> coeff(SHOrder * SHOrder, 0.0f);
        for (int i = 0; i < 6; i++)
        {
            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    int index = i * width * height + y * width + x;
                    Vector3d dir(cubemapDirs[index].x(), cubemapDirs[index].y(), cubemapDirs[index].z());
                    float diffuse = max(0.0f, cubemapDirs[index].dot(normals[k]));
                    float dw = CalcArea(x, y, width, height);
                    int coeff_index = 0;
                    for(int l = 0; l < SHOrder; ++l) {
                        for(int m = -l; m <= l; ++m) {
                            coeff[coeff_index] += sh.EvalSH(l, m, dir) * diffuse * dw;
                            ++coeff_index;
                        }
                    }
                }
            }
        }
        for (unsigned int j = 0; j < coeff.size(); j++) {
            coeff[j] /= M_PI;
        }
        transport_coeff[k] = coeff;
    }
    return transport_coeff;
}

double PrecomputedRadianceTransfer::compute(double phi, double theta, Vector3f &normal) {
    Vector3d d = sh.ToVector(phi, theta);
    Vector3f w(d.x(), d.y(), d.z());
    double diffuse = max(0.0f, w.dot(normal));
    return diffuse;
}

vector<vector<float>> &PrecomputedRadianceTransfer::ProjectionCubemapSH(vector<Vector3f> &normals) {
    const int sample_side = static_cast<int>(floor(sqrt(samples)));
    coeff.resize(normals.size());
    for(size_t i = 0; i < normals.size(); ++i){
        vector<float> tmp_coeff(SHOrder * SHOrder, 0.0);
        // generate sample_side^2 uniformly and stratified samples over the sphere
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> rng(0.0, 1.0);
        for (int t = 0; t < sample_side; t++) {
            for (int p = 0; p < sample_side; p++) {
                double alpha = (t + rng(gen)) / sample_side;
                double beta = (p + rng(gen)) / sample_side;
                // See http://www.bogotobogo.com/Algorithms/uniform_distribution_sphere.php
                double phi = 2.0 * M_PI * beta;
                double theta = acos(2.0 * alpha - 1.0);

                // evaluate the analytic function for the current spherical coords
                double func_value = compute(phi, theta, normals[i]);
                // evaluate the SH basis functions up to band O, scale them by the
                // function's value and accumulate them over all generated samples
                int index = 0;
                for (int l = 0; l < SHOrder; l++) {
                    for (int m = -l; m <= l; m++) {
                        tmp_coeff[index] += func_value * sh.EvalSH(l, m, phi, theta);
                        ++index;
                    }
                }
            }
        }
        // scale by the probability of a particular sample, which is
        // 4pi/sample_side^2. 4pi for the surface area of a unit sphere, and
        // 1/sample_side^2 for the number of samples drawn uniformly.
        double weight = 4.0 / (sample_side * sample_side);
        for (unsigned int j = 0; j < tmp_coeff.size(); j++) {
            tmp_coeff[j] *= weight;
        }
        coeff[i] = tmp_coeff;
    }
    return coeff;
}

vector<vector<float>> &PrecomputedRadianceTransfer::ProjectionCubemapSHGlossy(vector<Vector3f> &normals,
                                                 vector<Vector3f> &vertex,
                                                 Vector3f &view) {
    const int sample_side = static_cast<int>(floor(sqrt(samples)));
    coeff.resize(normals.size());
    for(size_t i = 0; i < normals.size(); ++i){
        vector<float> tmp_coeff(SHOrder * SHOrder, 0.0);
        // generate sample_side^2 uniformly and stratified samples over the sphere
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> rng(0.0, 1.0);
        for (int t = 0; t < sample_side; t++) {
            for (int p = 0; p < sample_side; p++) {
                double alpha = (t + rng(gen)) / sample_side;
                double beta = (p + rng(gen)) / sample_side;
                // See http://www.bogotobogo.com/Algorithms/uniform_distribution_sphere.php
                double phi = 2.0 * M_PI * beta;
                double theta = acos(2.0 * alpha - 1.0);

                // evaluate the analytic function for the current spherical coords
                double func_value = compute(phi, theta, normals[i]);
                Vector3d d = sh.ToVector(phi, theta);
                Vector3f w(d.x(), d.y(), d.z());
                Vector3f view_to_pos = (view - vertex[i]).normalized();
                Vector3f middle = (view_to_pos + w.normalized()).normalized();
                float specular = max(0.0, pow(middle.dot(normals[i]), 10.0));
                // evaluate the SH basis functions up to band O, scale them by the
                // function's value and accumulate them over all generated samples
                int index = 0;
                for (int l = 0; l < SHOrder; l++) {
                    for (int m = -l; m <= l; m++) {
                        tmp_coeff[index] += func_value * specular* sh.EvalSH(l, m, phi, theta);
                        ++index;
                    }
                }
            }
        }
        // scale by the probability of a particular sample, which is
        // 4pi/sample_side^2. 4pi for the surface area of a unit sphere, and
        // 1/sample_side^2 for the number of samples drawn uniformly.
        double weight = 4.0 * M_PI / (sample_side * sample_side);
        for (unsigned int j = 0; j < tmp_coeff.size(); j++) {
            tmp_coeff[j] *= weight;
        }
        coeff[i] = tmp_coeff;
    }
    return coeff;
}


