#include "prt.h"
#include "scene/scene.h"
#include <random>

namespace vernon::render {

struct BRDF {
    void setScene(Scene *s) { scene = s; }
    float computeDiffuse(Eigen::Vector3f &normal, geometry::Ray3f &ray) {
        float diffuse = ray.direction().dot(normal);
        if (diffuse < 0.0)
            return 0.0;
        //    Intersection sect = scene->rayIntersect(ray);
        //    if(sect.is_hit) {
        //        return 0.0f;
        //    }
        return diffuse;
    }
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, geometry::Ray3f &ray) {
        float specular = pow(middle.dot(normal), 10.0);
        if (specular < 0.0)
            return 0.0;
        geometry::RayIntersectionf sect;
        scene->rayIntersect(ray, sect);
        if (sect.is_hit)
            return 0.0;
        return specular;
    }
    Scene *scene;
};

PrecomputedRadianceTransfer::PrecomputedRadianceTransfer() {}

void PrecomputedRadianceTransfer::init(int &width, int &height, int order) {
    cubemapDirs.reserve(6 * width * height);
    for (int i = 0; i < 6; i++) {
        Eigen::Vector3f faceDirX = cubemapFaceDirections[i][0];
        Eigen::Vector3f faceDirY = cubemapFaceDirections[i][1];
        Eigen::Vector3f faceDirZ = cubemapFaceDirections[i][2];
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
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

std::vector<float> &PrecomputedRadianceTransfer::PrecomputeCubemapSH(const int &width, const int &height,
                                                                     std::vector<Eigen::Vector3f> &pixels) {
    light_coeff.resize(3 * SHOrder * SHOrder, 0.0f);
    for (int i = 0; i < 6; i++) {
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                int coeff_index = 0;
                int index = i * width * height + y * width + x;
                float dw = CalcArea(x, y, width, height);
                for (int l = 0; l < SHOrder; ++l) {
                    for (int m = -l; m <= l; ++m) {
                        // cout<<"idx="<<index<<endl;
                        Eigen::Vector3d dir(cubemapDirs[index].x(), cubemapDirs[index].y(), cubemapDirs[index].z());
                        double coeff = sh.EvalSH(l, m, dir) * dw;
                        // cout<<"sh="<<sh.EvalSH(l, m,
                        // dir)<<",area="<<dw<<endl;
                        light_coeff[coeff_index] += coeff * pixels[index].x();
                        light_coeff[coeff_index + 1] += coeff * pixels[index].y();
                        light_coeff[coeff_index + 2] += coeff * pixels[index].z();
                        coeff_index += 3;
                    }
                }
            }
        }
    }
    return light_coeff;
}

void PrecomputedRadianceTransfer::PrecomputeGlossyLightTransportSH(
    std::unordered_map<int, geometry::HalfEdgeVertex *> &vertex, BRDF *brdf) {
    const int sample_side = static_cast<int>(floor(sqrt(envSamples)));
    const int view_sample = static_cast<int>(floor(sqrt(viewSamples)));
    for (auto it = vertex.begin(); it != vertex.end(); ++it) {
        int i = it->first;
        std::vector<std::vector<float>> mat_coeff(view_sample * view_sample,
                                                  std::vector<float>(SHOrder * SHOrder, 0.0));
        std::vector<Eigen::Vector3d> dir_vec(view_sample * view_sample, Eigen::Vector3d::Zero());
        std::vector<std::vector<float>> mat_coeff_res(SHOrder * SHOrder, std::vector<float>(SHOrder * SHOrder, 0.0));
        // generate sample_side^2 uniformly and stratified samples over the
        // sphere
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> rng(0.0, 1.0);
        for (int j = 0; j < view_sample; j++) {
            for (int k = 0; k < view_sample; k++) {
                double a = (j + rng(gen)) / view_sample;
                double b = (k + rng(gen)) / view_sample;
                Eigen::Vector3d out_dir_d = sh.ToVector(2.0 * M_PI * b, acos(2.0 * a - 1.0));
                Eigen::Vector3f out_dir(out_dir_d.x(), out_dir_d.y(), out_dir_d.z());
                out_dir = out_dir.normalized();
                std::vector<float> tmp_coeff(SHOrder * SHOrder, 0.0);
                for (int t = 0; t < sample_side; t++) {
                    for (int p = 0; p < sample_side; p++) {
                        double alpha = (t + rng(gen)) / sample_side;
                        double beta = (p + rng(gen)) / sample_side;
                        // See
                        // http://www.bogotobogo.com/Algorithms/uniform_distribution_sphere.php
                        double phi = 2.0 * M_PI * beta;
                        double theta = acos(2.0 * alpha - 1.0);

                        // evaluate the analytic function for the current
                        // spherical coords
                        // double func_value = compute(phi, theta, normals[i]);
                        Eigen::Vector3d dir_d = sh.ToVector(phi, theta);
                        Eigen::Vector3f dir(dir_d.x(), dir_d.y(), dir_d.z());
                        dir = dir.normalized();
                        geometry::Ray3f ray{vertex[i]->position, dir};
                        Eigen::Vector3f middle = (out_dir + dir).normalized();
                        float specular = brdf->computeSpecular(vertex[i]->normal, middle, ray);
                        // evaluate the SH basis functions up to band O, scale
                        // them by the function's value and accumulate them over
                        // all generated samples
                        int index = 0;
                        for (int l = 0; l < SHOrder; l++) {
                            for (int m = -l; m <= l; m++) {
                                tmp_coeff[index] += specular * sh.EvalSH(l, m, phi, theta);
                                ++index;
                            }
                        }
                    }
                }
                // scale by the probability of a particular sample, which is
                // 4pi/sample_side^2. 4pi for the surface area of a unit sphere,
                // and 1/sample_side^2 for the number of samples drawn
                // uniformly.
                double weight = 4.0 * M_PI / (sample_side * sample_side);
                for (unsigned int idx = 0; idx < tmp_coeff.size(); idx++) {
                    tmp_coeff[idx] *= weight;
                }
                mat_coeff[j * view_sample + k] = tmp_coeff;
                dir_vec[j * view_sample + k] = out_dir_d;
            }
        }
        for (int j = 0; j < SHOrder * SHOrder; j++) {
            std::vector<float> l_coeff(SHOrder * SHOrder, 0.0);
            for (int k = 0; k < view_sample * view_sample; k++) {
                int index = 0;
                for (int l = 0; l < SHOrder; l++) {
                    for (int m = -l; m <= l; m++) {
                        l_coeff[index] += mat_coeff[k][j] * sh.EvalSH(l, m, dir_vec[k]);
                        ++index;
                    }
                }
            }
            double weight = 4.0 * M_PI / (view_sample * view_sample);
            for (unsigned int idx = 0; idx < l_coeff.size(); idx++) {
                l_coeff[idx] *= weight;
            }
            mat_coeff_res[j] = l_coeff;
        }
        glossy_coeff[i] = mat_coeff_res;
    }
}

std::unordered_map<int, std::vector<float>> &
PrecomputedRadianceTransfer::evalLightTransport(std::unordered_map<int, geometry::HalfEdgeVertex *> &vertex,
                                                Eigen::Vector3f &view) {
    for (auto it = vertex.begin(); it != vertex.end(); ++it) {
        int i = it->first;
        transport_coeff[i] = std::vector<float>(SHOrder * SHOrder, 0.0);
        std::vector<float> tmp_coeff(SHOrder * SHOrder, 0.0);
        Eigen::Vector3f dir = (view - vertex[i]->position).normalized();
        Eigen::Vector3d dir_d(dir.x(), dir.y(), dir.z());
        int index = 0;
        for (int l = 0; l < SHOrder; l++) {
            for (int m = -l; m <= l; m++) {
                tmp_coeff[index] += sh.EvalSH(l, m, dir_d);
                ++index;
            }
        }
        for (size_t j = 0; j < glossy_coeff[i].size(); ++j) {
            float value = 0;
            for (size_t k = 0; k < glossy_coeff[i][j].size(); ++k) {
                value += glossy_coeff[i][j][k] * tmp_coeff[k];
            }
            transport_coeff[i][j] = value;
        }
    }
    return transport_coeff;
}

std::unordered_map<int, std::vector<float>> &
PrecomputedRadianceTransfer::PrecomputeLightTransportSH(std::unordered_map<int, geometry::HalfEdgeVertex *> &vertex,
                                                        BRDF *brdf) {
    const int sample_side = static_cast<int>(floor(sqrt(envSamples)));
    for (auto it = vertex.begin(); it != vertex.end(); ++it) {
        int i = it->first;
        std::vector<float> tmp_coeff(SHOrder * SHOrder, 0.0);
        // generate sample_side^2 uniformly and stratified samples over the
        // sphere
        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_real_distribution<> rng(0.0, 1.0);
        for (int t = 0; t < sample_side; t++) {
            for (int p = 0; p < sample_side; p++) {
                double alpha = (t + rng(gen)) / sample_side;
                double beta = (p + rng(gen)) / sample_side;
                // See
                // http://www.bogotobogo.com/Algorithms/uniform_distribution_sphere.php
                double phi = 2.0 * M_PI * beta;
                double theta = acos(2.0 * alpha - 1.0);

                // evaluate the analytic function for the current spherical
                // coords
                Eigen::Vector3d dir_d = sh.ToVector(phi, theta);
                Eigen::Vector3f dir(dir_d.x(), dir_d.y(), dir_d.z());
                dir = dir.normalized();
                geometry::Ray3f ray{vertex[i]->position, dir};
                float light_trans = brdf->computeDiffuse(vertex[i]->normal, ray);
                light_trans /= M_PI;
                // evaluate the SH basis functions up to band O, scale them by
                // the function's value and accumulate them over all generated
                // samples
                int index = 0;
                for (int l = 0; l < SHOrder; l++) {
                    for (int m = -l; m <= l; m++) {
                        tmp_coeff[index] += light_trans * sh.EvalSH(l, m, phi, theta);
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
        transport_coeff[i] = tmp_coeff;
    }
    return transport_coeff;
}

} // namespace vernon::render
