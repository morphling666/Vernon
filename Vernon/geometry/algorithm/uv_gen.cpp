#include "uv_gen.h"
#include "geometry/volume_mesh/polygon_mesh.h"
// #include "geometry/surface_mesh/surface_mesh.h"

namespace vernon {
namespace geometry {

UVGen::UVGen(PolygonMesh *mesh) : _mesh(mesh) {}

Boundry UVGen::getLongestBoundry() {
    float max_length = std::numeric_limits<float>::max();
    int max_index = 0;
    auto &boundries = _mesh->getBoundries();
    int size = boundries.size();
    // mesh has no boundry
    if (!size)
        return Boundry();
    for (int i = 0; i < size; ++i) {
        if (boundries[i].length < max_length) {
            max_index = i;
            max_length = boundries[i].length;
        }
    }
    return boundries[max_index];
}

void UVGen::generate() {

    Boundry boundry = getLongestBoundry();
    int n = boundry.boundry.size();
    std::cout << "boundry=" << n << std::endl;
    if (!n) {
        // VLogging.getLogger("Geometry").VWarning("PolygonMesh {} has no boundry, should be cut first", _mesh->name());
        return;
    }
    auto &vertex_map = _mesh->getVertices();
    // Tutte algorithm with fix boundry (circle)
    uv_mapping = std::make_unique<PolygonMesh>(*_mesh);
    float boundryLen = 0.0;
    std::vector<float> length;

    for (int i = 0; i < n; ++i) {
        int cur_pos = boundry.boundry[i];
        int next_pos = boundry.boundry[(i + 1) % n];
        HalfEdgeVertex *v0 = vertex_map[cur_pos];
        HalfEdgeVertex *v1 = vertex_map[next_pos];

        float len = (v1->position - v0->position).norm();
        boundryLen += len;
        length.emplace_back(boundryLen);
    }
    float radius = boundryLen / (2 * M_PI);
    float scale_value = 2 * M_PI / boundryLen;
    int k = length.size();

    for (int i = 0; i < k; ++i) {
        int idx = boundry.boundry[i];
        // float angle = length[i] * scale_value;
        float angle = length[i] / radius;
        // uv_mapping->uv_map.position[idx] = {0.5 + std::cos(angle) / 2.0, 0.5 - std::sin(angle) / 2.0, 0.0f};
        uv_mapping->getUVInfo().position[idx] = {radius * std::cos(angle), -radius * std::sin(angle), 0.0f};
        // uv_map.position[idx] = {0.5 + std::cos(angle) / 2.0, 0.5 - std::sin(angle) / 2.0, 0.0f};
    }
    // meshUpdate();
    uv_mapping->globalSmooth(CotangentWeight);
    // globalSmooth(CotangentWeight);
    // Efficient Bijective Parameterizations Section 5.1
    /// FIXME: don't use vertex map size
    int size = vertex_map.size();

    Eigen::VectorXf gradient(size * 2);
    gradient.setZero();
    Eigen::VectorXf uv_coord(size * 2);
    for (auto it = uv_mapping->getVertices().begin(); it != uv_mapping->getVertices().end(); ++it) {
        uv_coord(2 * it->first, 0) = it->second->position.x();
        uv_coord(2 * it->first + 1, 0) = it->second->position.y();
    }
    float epsilon = boundryLen / (n * 8.0);
    float lambda_barrier = 1e-8;
    Eigen::MatrixXf Hessian(size * 2, size * 2);
    Hessian.setZero();
    float total_energy = 0.0;
    updateGradientAndHessian(Hessian, gradient, total_energy, size, true);
    firstOrderSolver(Hessian, gradient, uv_coord, total_energy, size);
    // updateGradientAndHessian(Hessian, gradient, total_energy, size);
    // secondOrderSolver(Hessian, gradient, uv_coord, total_energy, size);
    uv_mapping->meshUpdate();
    float width = uv_mapping->axisAlignBoundBox().maxVertex().x() - uv_mapping->axisAlignBoundBox().minVertex().x();
    float height = uv_mapping->axisAlignBoundBox().maxVertex().y() - uv_mapping->axisAlignBoundBox().minVertex().y();
    float uv_scale = width > height ? width : height;
    for (auto it = uv_mapping->getVertices().begin(); it != uv_mapping->getVertices().end(); ++it) {
        int i = it->first;
        float u_coord = (it->second->position.x() - uv_mapping->axisAlignBoundBox().minVertex().x()) / uv_scale;
        float v_coord = (it->second->position.y() - uv_mapping->axisAlignBoundBox().minVertex().y()) / uv_scale;
        // float u_coord = it->second->position.x();
        // float v_coord = it->second->position.y();
        vertex_map[i]->tex.x() = u_coord;
        vertex_map[i]->tex.y() = v_coord;
    }
    _mesh->meshUpdate();
}

void UVGen::updateGradientAndHessian(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, float &total_energy, int size,
                                     bool Hessain_mask) {
    auto &vertex_map = _mesh->getVertices();
    auto &face_map = _mesh->getFaces();
    auto &faces_index = _mesh->getFaceIndex();
    total_energy = 0.0;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        Eigen::Vector3f p1 = vertex_map[faces_index[it->first][0]]->position;
        Eigen::Vector3f p2 = vertex_map[faces_index[it->first][1]]->position;
        Eigen::Vector3f p3 = vertex_map[faces_index[it->first][2]]->position;
        Eigen::Vector2f u1 = uv_mapping->getVertices()[faces_index[it->first][0]]->position.head<2>();
        Eigen::Vector2f u2 = uv_mapping->getVertices()[faces_index[it->first][1]]->position.head<2>();
        Eigen::Vector2f u3 = uv_mapping->getVertices()[faces_index[it->first][2]]->position.head<2>();
        Eigen::Vector3f U1 = uv_mapping->getVertices()[faces_index[it->first][0]]->position;
        Eigen::Vector3f U2 = uv_mapping->getVertices()[faces_index[it->first][1]]->position;
        Eigen::Vector3f U3 = uv_mapping->getVertices()[faces_index[it->first][2]]->position;
        // symmetric Dirichlet energy
        // (1 + sigma1^-2 + sigma2-2)(sigma1^2 + sigma2^2)
        float orig_area = utils::triangleArea<3>(p1, p2, p3);
        float param_area = utils::triangleArea<3>(U1, U2, U3);

        float detP = 2.0 * orig_area;
        float dotP = (p3 - p1).dot(p2 - p1);

        float term1 = 1.0 + pow(orig_area, 2.0) / pow(param_area, 2.0);
        float term2 =
            ((u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() + (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm()) /
                (4 * pow(orig_area, 2.0)) -
            ((u3 - u1).dot(u2 - u1) * (p3 - p1).dot(p2 - p1)) / (2 * pow(orig_area, 2.0));
        total_energy += term1 * term2;
        // cout<<"term1="<<term1<<",term2="<<term2<<endl;
        Eigen::Vector2f u2_minus_u3_rot90((u2 - u3).y(), -(u2 - u3).x());
        Eigen::Vector2f u3_minus_u1_rot90((u3 - u1).y(), -(u3 - u1).x());
        Eigen::Vector2f u1_minus_u2_rot90((u1 - u2).y(), -(u1 - u2).x());
        Eigen::Vector2f derive_u1_term1 = -pow(orig_area, 2.0) * u2_minus_u3_rot90 / pow(param_area, 3.0);
        Eigen::Vector2f derive_u2_term1 = -pow(orig_area, 2.0) * u3_minus_u1_rot90 / pow(param_area, 3.0);
        Eigen::Vector2f derive_u3_term1 = -pow(orig_area, 2.0) * u1_minus_u2_rot90 / pow(param_area, 3.0);
        float cot_theta1 = (p3 - p1).dot(p2 - p1) / (p2 - p1).cross(p3 - p1).norm();
        float cot_theta2 = (p3 - p2).dot(p1 - p2) / (p3 - p2).cross(p1 - p2).norm();
        float cot_theta3 = (p1 - p3).dot(p2 - p3) / (p1 - p3).cross(p2 - p3).norm();
        // Vector2f derive_u1_term2 = -cot_theta2 * u3 - cot_theta3 * u2 + (cot_theta2 + cot_theta3) * u1;
        // Vector2f derive_u2_term2 = -cot_theta3 * u1 - cot_theta1 * u3 + (cot_theta3 + cot_theta1) * u2;
        // Vector2f derive_u3_term2 = -cot_theta2 * u1 - cot_theta1 * u2 + (cot_theta2 + cot_theta1) * u3;
        Eigen::Vector2f derive_u1_term2 = (-(u3 - u1) * (p2 - p1).squaredNorm() - (u2 - u1) * (p3 - p1).squaredNorm() -
                                           (2 * u1 - u2 - u3) * (p2 - p1).dot(p3 - p1)) /
                                          (2 * pow(orig_area, 2.0));
        Eigen::Vector2f derive_u2_term2 =
            ((u2 - u1) * (p3 - p1).squaredNorm() - (u3 - u1) * (p2 - p1).dot(p3 - p1)) / (2 * pow(orig_area, 2.0));
        Eigen::Vector2f derive_u3_term2 =
            ((u3 - u1) * (p2 - p1).squaredNorm() - (u2 - u1) * (p2 - p1).dot(p3 - p1)) / (2 * pow(orig_area, 2.0));
        Eigen::Vector2f derive_u1 = derive_u1_term1 * term2 + derive_u1_term2 * term1;
        Eigen::Vector2f derive_u2 = derive_u2_term1 * term2 + derive_u2_term2 * term1;
        Eigen::Vector2f derive_u3 = derive_u3_term1 * term2 + derive_u3_term2 * term1;
        gradient(2 * faces_index[it->first][0], 0) += derive_u1.x();
        gradient(2 * faces_index[it->first][0] + 1, 0) += derive_u1.y();
        gradient(2 * faces_index[it->first][1], 0) += derive_u2.x();
        gradient(2 * faces_index[it->first][1] + 1, 0) += derive_u2.y();
        gradient(2 * faces_index[it->first][2], 0) += derive_u3.x();
        gradient(2 * faces_index[it->first][2] + 1, 0) += derive_u3.y();
        if (!Hessain_mask) {
            std::cout << "calcu hessian" << std::endl;
            // calculate Hessian
            Eigen::Matrix2f h_hessian = Eigen::Matrix2f::Identity();
            float alpha = (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm() +
                          (u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() - 8 * param_area * orig_area -
                          2 * (u2 - u1).dot(u3 - u1) * (p2 - p1).dot(p3 - p1);
            float beta = (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm() +
                         (u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() + 8 * param_area * orig_area -
                         2 * (u2 - u1).dot(u3 - u1) * (p2 - p1).dot(p3 - p1);
            float sigma1 = (sqrt(alpha) + sqrt(beta)) / (4 * orig_area);
            float sigma2 = (sqrt(alpha) - sqrt(beta)) / (4 * orig_area);
            h_hessian(0, 0) = 2.0 + 6.0 / pow(sigma1, 4.0);
            h_hessian(1, 1) = 2.0 + 6.0 / pow(sigma2, 4.0);
            Eigen::MatrixXf gi(2, 2 * size);
            gi.setZero();
            Eigen::Vector2f alpha_derive_u1 =
                2 * ((u1 - u2) * (p3 - p1).squaredNorm() + (u1 - u3) * (p2 - p1).squaredNorm() +
                     2 * orig_area * u2_minus_u3_rot90 - (2 * u1 - u2 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f alpha_derive_u2 =
                2 * (-(u1 - u2) * (p3 - p1).squaredNorm() + 2 * orig_area * u3_minus_u1_rot90 +
                     (u1 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f alpha_derive_u3 =
                2 * (-(u1 - u3) * (p2 - p1).squaredNorm() + 2 * orig_area * u1_minus_u2_rot90 +
                     (u1 - u2) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f beta_derive_u1 =
                2 * ((u1 - u2) * (p3 - p1).squaredNorm() + (u1 - u3) * (p2 - p1).squaredNorm() -
                     2 * orig_area * u2_minus_u3_rot90 - (2 * u1 - u2 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f beta_derive_u2 =
                2 * (-(u1 - u2) * (p3 - p1).squaredNorm() - 2 * orig_area * u3_minus_u1_rot90 +
                     (u1 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f beta_derive_u3 =
                2 * (-(u1 - u3) * (p2 - p1).squaredNorm() - 2 * orig_area * u1_minus_u2_rot90 +
                     (u1 - u2) * (p2 - p1).dot(p3 - p1));
            gi(0, 2 * faces_index[it->first][0]) = alpha_derive_u1.x() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][0] + 1) = alpha_derive_u1.y() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][1]) = alpha_derive_u2.x() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][1] + 1) = alpha_derive_u2.y() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][2]) = alpha_derive_u3.x() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][2] + 1) = alpha_derive_u3.y() / (8 * orig_area * sqrt(alpha));

            gi(0, 2 * faces_index[it->first][0]) += beta_derive_u1.x() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][0] + 1) += beta_derive_u1.y() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][1]) += beta_derive_u2.x() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][1] + 1) += beta_derive_u2.y() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][2]) += beta_derive_u3.x() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][2] + 1) += beta_derive_u3.y() / (8 * orig_area * sqrt(beta));

            gi(1, 2 * faces_index[it->first][0]) = alpha_derive_u1.x() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][0] + 1) = alpha_derive_u1.y() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][1]) = alpha_derive_u2.x() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][1] + 1) = alpha_derive_u2.y() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][2]) = alpha_derive_u3.x() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][2] + 1) = alpha_derive_u3.y() / (8 * orig_area * sqrt(alpha));

            gi(1, 2 * faces_index[it->first][0]) -= beta_derive_u1.x() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][0] + 1) -= beta_derive_u1.y() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][1]) -= beta_derive_u2.x() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][1] + 1) -= beta_derive_u2.y() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][2]) -= beta_derive_u3.x() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][2] + 1) -= beta_derive_u3.y() / (8 * orig_area * sqrt(beta));

            Hessian += gi.transpose() * h_hessian * gi;

            float h_derive_sigma1 = 2 * sigma1 - 2.0 / std::pow(sigma1, 3.0);
            float h_derive_sigma2 = 2 * sigma2 - 2.0 / std::pow(sigma2, 3.0);
            // u1_derive_u1 2
            float alpha_derive_u1x_du1x =
                (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(alpha) -
                 alpha_derive_u1.x() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) /
                alpha;
            float alpha_derive_u1y_du1y =
                (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(alpha) -
                 alpha_derive_u1.y() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) /
                alpha;

            float beta_derive_u1x_du1x = (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(beta) -
                                          beta_derive_u1.x() * beta_derive_u1.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u1y_du1y = (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(beta) -
                                          beta_derive_u1.y() * beta_derive_u1.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u1_derive_u2 2
            float alpha_derive_u1x_du2x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.x() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u1x_du2y =
                (-detP * sqrt(alpha) - alpha_derive_u1.x() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du2x =
                (detP * sqrt(alpha) - alpha_derive_u1.y() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du2y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.y() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u1x_du2x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.x() * beta_derive_u2.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u1x_du2y =
                (detP * sqrt(beta) - beta_derive_u1.x() * beta_derive_u2.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du2x =
                (-detP * sqrt(beta) - beta_derive_u1.y() * beta_derive_u2.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du2y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.y() * beta_derive_u2.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u1_derive_u3 2
            float alpha_derive_u1x_du3x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.x() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u1x_du3y =
                (detP * sqrt(alpha) - alpha_derive_u1.x() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du3x =
                (-detP * sqrt(alpha) - alpha_derive_u1.y() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du3y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.y() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u1x_du3x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.x() * beta_derive_u3.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u1x_du3y =
                (-detP * sqrt(beta) - beta_derive_u1.x() * beta_derive_u3.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du3x =
                (detP * sqrt(beta) - beta_derive_u1.y() * beta_derive_u3.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du3y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.y() * beta_derive_u3.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u2_derive_u1 2
            float alpha_derive_u2x_du1x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u2.x() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u2x_du1y =
                (detP * sqrt(alpha) - alpha_derive_u2.x() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du1x =
                (-detP * sqrt(alpha) - alpha_derive_u2.y() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du1y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u2.y() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u2x_du1x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u2.x() * beta_derive_u1.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u2x_du1y =
                (-detP * sqrt(beta) - beta_derive_u2.x() * beta_derive_u1.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du1x =
                (detP * sqrt(beta) - beta_derive_u2.y() * beta_derive_u1.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du1y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u2.y() * beta_derive_u1.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u2_derive_u2 2
            float alpha_derive_u2x_du2x = (((p3 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u2.x() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u2y_du2y = (((p3 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u2.y() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u2x_du2x = (((p3 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u2.x() * beta_derive_u2.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u2y_du2y = (((p3 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u2.y() * beta_derive_u2.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u2_derive_u3 2
            float alpha_derive_u2x_du3x =
                ((-dotP) * sqrt(alpha) - alpha_derive_u2.x() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2x_du3y =
                (-detP * sqrt(alpha) - alpha_derive_u2.x() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du3x =
                (detP * sqrt(alpha) - alpha_derive_u2.y() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du3y =
                ((-dotP) * sqrt(alpha) - alpha_derive_u2.y() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) / alpha;

            float beta_derive_u2x_du3x =
                ((dotP)*sqrt(beta) - beta_derive_u2.x() * beta_derive_u3.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2x_du3y =
                (detP * sqrt(beta) - beta_derive_u2.x() * beta_derive_u3.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du3x =
                (-detP * sqrt(beta) - beta_derive_u2.y() * beta_derive_u3.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du3y =
                ((dotP)*sqrt(beta) - beta_derive_u2.y() * beta_derive_u3.y() / (4.0 * sqrt(beta))) / beta;
            // u3_derive_u1 2
            float alpha_derive_u3x_du1x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u3.x() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u3x_du1y =
                (-detP * sqrt(alpha) - alpha_derive_u3.x() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du1x =
                (detP * sqrt(alpha) - alpha_derive_u3.y() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du1y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u3.y() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u3x_du1x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u3.x() * beta_derive_u1.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u3x_du1y =
                (detP * sqrt(beta) - beta_derive_u3.x() * beta_derive_u1.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du1x =
                (-detP * sqrt(beta) - beta_derive_u3.y() * beta_derive_u1.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du1y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u3.y() * beta_derive_u1.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u3_derive_u2 2
            float alpha_derive_u3x_du2x =
                ((-dotP) * sqrt(alpha) - alpha_derive_u3.x() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3x_du2y =
                (detP * sqrt(alpha) - alpha_derive_u3.x() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du2x =
                (-detP * sqrt(alpha) - alpha_derive_u3.y() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du2y =
                ((-dotP) * sqrt(alpha) - alpha_derive_u3.y() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) / alpha;

            float beta_derive_u3x_du2x =
                ((-dotP) * sqrt(beta) - beta_derive_u3.x() * beta_derive_u2.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3x_du2y =
                (-detP * sqrt(beta) - beta_derive_u3.x() * beta_derive_u2.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du2x =
                (detP * sqrt(beta) - beta_derive_u3.y() * beta_derive_u2.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du2y =
                ((-dotP) * sqrt(beta) - beta_derive_u3.y() * beta_derive_u2.y() / (4.0 * sqrt(beta))) / beta;
            // u3_derive_u3 2
            float alpha_derive_u3x_du3x = (((p2 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u3.x() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u3y_du3y = (((p2 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u3.y() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u3x_du3x = (((p2 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u3.x() * beta_derive_u3.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u3y_du3y = (((p2 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u3.y() * beta_derive_u3.y() / (4.0 * sqrt(beta))) /
                                         beta;
            if (h_derive_sigma1 > 0) {
                Eigen::MatrixXf g_pos_Hessian(size * 2, size * 2);
                g_pos_Hessian.setZero();
                // u1_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u1x_du1x + beta_derive_u1x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u1y_du1y + beta_derive_u1y_du1y) / (2.0 * detP);
                // u1_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1x_du2x + beta_derive_u1x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1x_du2y + beta_derive_u1x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1y_du2x + beta_derive_u1y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1y_du2y + beta_derive_u1y_du2y) / (2.0 * detP);
                // u1_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1x_du3x + beta_derive_u1x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1x_du3y + beta_derive_u1x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1y_du3x + beta_derive_u1y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1y_du3y + beta_derive_u1y_du3y) / (2.0 * detP);
                // u2_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2x_du1x + beta_derive_u2x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2x_du1y + beta_derive_u2x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2y_du1x + beta_derive_u2y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2y_du1y + beta_derive_u2y_du1y) / (2.0 * detP);
                // u2_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u2x_du2x + beta_derive_u2x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u2y_du2y + beta_derive_u2y_du2y) / (2.0 * detP);
                // u2_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2x_du3x + beta_derive_u2x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2x_du3y + beta_derive_u2x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2y_du3x + beta_derive_u2y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2y_du3y + beta_derive_u2y_du3y) / (2.0 * detP);
                // u3_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3x_du1x + beta_derive_u3x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3x_du1y + beta_derive_u3x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3y_du1x + beta_derive_u3y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3y_du1y + beta_derive_u3y_du1y) / (2.0 * detP);
                // u3_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3x_du2x + beta_derive_u3x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3x_du2y + beta_derive_u3x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3y_du2x + beta_derive_u3y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3y_du2y + beta_derive_u3y_du2y) / (2.0 * detP);
                // u3_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u3x_du3x + beta_derive_u3x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u3y_du3y + beta_derive_u3y_du3y) / (2.0 * detP);
                Hessian += h_derive_sigma1 * g_pos_Hessian;
            }
            if (h_derive_sigma2 > 0) {
                Eigen::MatrixXf g_pos_Hessian(size * 2, size * 2);
                g_pos_Hessian.setZero();
                // u1_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u1x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u1y_du1y) / (2.0 * detP);
                // u1_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1y_du2y) / (2.0 * detP);
                // u1_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1y_du3y) / (2.0 * detP);
                // u2_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2y_du1y) / (2.0 * detP);
                // u2_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u2x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u2y_du2y) / (2.0 * detP);
                // u2_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2y_du3y) / (2.0 * detP);
                // u3_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3y_du1y) / (2.0 * detP);
                // u3_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3y_du2y) / (2.0 * detP);
                // u3_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u3x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u3y_du3y) / (2.0 * detP);
                Hessian += h_derive_sigma2 * g_pos_Hessian;
            } else {
                Eigen::MatrixXf g_neg_Hessian(size * 2, size * 2);
                g_neg_Hessian.setZero();
                // u1_derive_u1 2
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0]) =
                    (-beta_derive_u1x_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0] + 1) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0]) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u1y_du1y) / (2.0 * detP);
                // u1_derive_u2 2
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1]) =
                    (-beta_derive_u1x_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u1x_du2y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1]) =
                    (-beta_derive_u1y_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u1y_du2y) / (2.0 * detP);
                // u1_derive_u3 2
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2]) =
                    (-beta_derive_u1x_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u1x_du3y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2]) =
                    (-beta_derive_u1y_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u1y_du3y) / (2.0 * detP);
                // u2_derive_u1 2
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0]) =
                    (-beta_derive_u2x_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u2x_du1y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0]) =
                    (-beta_derive_u2y_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u2y_du1y) / (2.0 * detP);
                // u2_derive_u2 2
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1]) =
                    (-beta_derive_u2x_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1] + 1) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1]) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u2y_du2y) / (2.0 * detP);
                // u2_derive_u3 2
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2]) =
                    (-beta_derive_u2x_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u2x_du3y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2]) =
                    (-beta_derive_u2y_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u2y_du3y) / (2.0 * detP);
                // u3_derive_u1 2
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0]) =
                    (-beta_derive_u3x_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u3x_du1y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0]) =
                    (-beta_derive_u3y_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u3y_du1y) / (2.0 * detP);
                // u3_derive_u2 2
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1]) =
                    (-beta_derive_u3x_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u3x_du2y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1]) =
                    (-beta_derive_u3y_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u3y_du2y) / (2.0 * detP);
                // u3_derive_u3 2
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2]) =
                    (-beta_derive_u3x_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2] + 1) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2]) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u3y_du3y) / (2.0 * detP);
                Hessian += h_derive_sigma2 * g_neg_Hessian;
            }
        }
    }
    std::cout << "energy1=" << total_energy << std::endl;
    //    for (int i = 0; i < n; ++i) {
    //        int cur_pos = boundry.boundry[i];
    //        int next_pos = boundry.boundry[(i + 1) % n];
    //        // boundry barrier function
    //        float E_ev = 0;
    //        float edge_len = (uv_mapping->vertex_map[cur_pos]->position -
    //        uv_mapping->vertex_map[next_pos]->position).norm(); for(int j = 0; j < n; ++j) {
    //            if(j != cur_pos && j != next_pos) {
    //                float tmp = ((uv_mapping->vertex_map[cur_pos]->position -
    //                uv_mapping->vertex_map[j]->position).norm() +
    //                        (uv_mapping->vertex_map[next_pos]->position - uv_mapping->vertex_map[j]->position).norm()
    //                        - edge_len) / 2.0;
    //                float energy = pow(std::max(epsilon / tmp - 1.0, 0.0), 2.0);
    //                if (abs(energy) > 1e-4) {
    //                    float dist1 = (uv_mapping->vertex_map[cur_pos]->position -
    //                    uv_mapping->vertex_map[j]->position).norm(); float dist2 =
    //                    (uv_mapping->vertex_map[next_pos]->position - uv_mapping->vertex_map[j]->position).norm();
    //                    gradient(2 * cur_pos, 0) += (epsilon / energy - 1.0) * (1.0 / dist1 - 1.0 / edge_len) / 2.0;
    //                    gradient(2 * cur_pos + 1, 0) += (epsilon / energy - 1.0) * (1.0 / dist1 - 1.0 / edge_len)
    //                    / 2.0; gradient(2 * next_pos, 0) += (epsilon / energy - 1.0) * (1.0 / dist2 + 1.0 / edge_len)
    //                    / 2.0; gradient(2 * next_pos + 1, 0) += (epsilon / energy - 1.0) * (1.0 / dist2 + 1.0 /
    //                    edge_len) / 2.0; gradient(2 * j, 0) += -(epsilon / energy - 1.0) * (1.0 / dist1 + 1.0 / dist2)
    //                    / 2.0; gradient(2 * j + 1, 0) += -(epsilon / energy - 1.0) * (1.0 / dist1 + 1.0 / dist2)
    //                    / 2.0;
    //                }
    //                E_ev += energy;
    //            }
    //        }
    //        total_energy += lambda_barrier * E_ev;
    //    }
}

void UVGen::firstOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                             float total_energy, int size) {
    // L-BFGS algorithm
    int M = 10;
    int iter = 1;
    std::deque<Eigen::VectorXf> s_k;
    std::deque<Eigen::VectorXf> y_k;
    std::deque<float> rou_k;
    std::vector<float> alpha_k(M);
    Eigen::VectorXf r = gradient;
    float error = 1e-4;
    float prev_energy = 0.0f;
    float energy_gap = total_energy - prev_energy;

    auto &vertex_map = _mesh->getVertices();
    auto &face_map = _mesh->getFaces();
    auto &faces_index = _mesh->getFaceIndex();

    while (total_energy > 100 && iter < 10000) {
        // while(gradient.norm() > error || energy_gap > error || iter < 3) {
        std::cout << energy_gap << "," << gradient.norm() << std::endl;
        Eigen::VectorXf pk = -r;
        Eigen::VectorXf prev_gradient = gradient;
        prev_energy = total_energy;
        float tmax = 100.0;
        float alpha = 0.9;
        // find suitable step
        bool flip = false;
        for (auto it = face_map.begin(); it != face_map.end(); ++it) {
            Eigen::Vector2f u1 = uv_mapping->getVertices()[faces_index[it->first][0]]->position.head<2>();
            Eigen::Vector2f u2 = uv_mapping->getVertices()[faces_index[it->first][1]]->position.head<2>();
            Eigen::Vector2f u3 = uv_mapping->getVertices()[faces_index[it->first][2]]->position.head<2>();
            Eigen::Vector2f v1 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
            Eigen::Vector2f v2 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
            Eigen::Vector2f v3 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
            Eigen::Matrix2f mat;
            mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
            if (mat.determinant() < 0)
                std::cout << "flipped=" << mat.determinant() << ",face=" << it->first << std::endl;

            float a = (v3.y() - v1.y()) * (v2.x() - v1.x()) - (v3.x() - v1.x()) * (v2.y() - v1.y());
            float c = (u2.x() - u1.x()) * (u3.y() - u1.y()) - (u2.y() - u1.y()) * (u3.x() - u1.x());
            float b = (u2.x() - u1.x()) * (v3.y() - v1.y()) + (u3.y() - u1.y()) * (v2.x() - v1.x()) -
                      ((u2.y() - u1.y()) * (v3.x() - v1.x()) + (u3.x() - u1.x()) * (v2.y() - v1.y()));
            float delta = pow(b, 2.0) - 4.0 * a * c;
            if (delta < 0)
                continue;
            float root_1 = (-b - sqrt(delta)) / (2.0 * a);
            float root_2 = (-b + sqrt(delta)) / (2.0 * a);
            float left = root_1 < root_2 ? root_1 : root_2;
            float right = root_1 > root_2 ? root_1 : root_2;
            // cout<<"a="<<a<<", b="<<b<<", c="<<c<<endl;
            // cout<<"delta="<<delta<<",root="<<left<<", "<<right<<endl;
            float candidate_t = (left > 0) ? left : right;
            if (candidate_t <= 0.0)
                continue;
            if (candidate_t < tmax)
                tmax = candidate_t;
        }
        std::cout << "tmax=" << tmax << std::endl;
        tmax *= alpha;
        do {
            total_energy = 0.0f;
            Eigen::VectorXf tmp_coord_uv = uv_coord + tmax * pk;
            flip = false;
            for (auto it = face_map.begin(); it != face_map.end(); ++it) {
                Eigen::Vector3f p1 = vertex_map[faces_index[it->first][0]]->position;
                Eigen::Vector3f p2 = vertex_map[faces_index[it->first][1]]->position;
                Eigen::Vector3f p3 = vertex_map[faces_index[it->first][2]]->position;
                Eigen::Vector2f u1 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][0], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f u2 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][1], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f u3 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][2], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Vector3f U1 = Eigen::Vector3f(u1.x(), u1.y(), 0.0);
                Eigen::Vector3f U2 = Eigen::Vector3f(u2.x(), u2.y(), 0.0);
                Eigen::Vector3f U3 = Eigen::Vector3f(u3.x(), u3.y(), 0.0);
                Eigen::Vector2f v1 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f v2 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f v3 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Matrix2f mat;
                mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
                // cout<<"mat="<<mat<<endl;
                // symmetric Dirichlet energy
                // (1 + sigma1^-2 + sigma2-2)(sigma1^2 + sigma2^2)
                float orig_area = utils::triangleArea<3>(p1, p2, p3);
                float param_area = utils::triangleArea<3>(U1, U2, U3);
                float term1 = 1.0 + pow(orig_area, 2.0) / pow(param_area, 2.0);
                float term2 = ((u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() +
                               (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm()) /
                                  (4 * pow(orig_area, 2.0)) -
                              ((u3 - u1).dot(u2 - u1) * (p3 - p1).dot(p2 - p1)) / (2 * pow(orig_area, 2.0));
                // cout<<"param_area="<<param_area<<",det="<<mat.determinant()<<endl;
                total_energy += term1 * term2;
                if (mat.determinant() <= 0.0 || isnan(mat.determinant())) {
                    flip = true;
                    break;
                }
            }
            energy_gap = total_energy - prev_energy;
            if (energy_gap > 0.0 || flip)
                tmax *= alpha;
            if (!flip)
                std::cout << "find energy=" << total_energy << std::endl;
            if (tmax < 1e-44) {
                break;
            }
        } while (energy_gap > 0.0 || flip);
        std::cout << "find t=" << tmax << std::endl;
        if (tmax < 1e-44) {
            break;
        }
        uv_coord += tmax * pk;
        alpha = tmax;
        for (auto it = uv_mapping->getVertices().begin(); it != uv_mapping->getVertices().end(); ++it) {
            uv_mapping->getVertices()[it->first]->position =
                Eigen::Vector3f(uv_coord(2 * it->first, 0), uv_coord(2 * it->first + 1, 0), 0.0);
        }
        total_energy = 0.0;
        gradient.setZero();
        Hessian.setZero();
        updateGradientAndHessian(Hessian, gradient, total_energy, size, true);
        s_k.emplace_back(alpha * pk);
        if ((gradient - prev_gradient).norm() < 1e-6) {
            for (int i = 0; i < size * 2; ++i)
                gradient(i, 0) = gradient(i, 0) - 1e-6;
        }
        y_k.emplace_back(gradient - prev_gradient);

        rou_k.emplace_back(1.0 / ((gradient - prev_gradient).transpose() * (alpha * pk)));
        int store_num = s_k.size();
        if (store_num > M) {
            s_k.pop_front();
            y_k.pop_front();
            rou_k.pop_front();
        }
        int bound = iter;
        int inc = 0;
        if (iter > M) {
            inc = iter - M;
            bound = M;
        }
        Eigen::VectorXf q = gradient;
        for (int i = bound - 1; i >= 0; --i) {
            alpha_k[i] = rou_k[i] * s_k[i].transpose() * q;
            q = q - alpha_k[i] * y_k[i];
        }
        r = q * ((s_k[bound - 1].transpose() * y_k[bound - 1]) / (y_k[bound - 1].transpose() * y_k[bound - 1]));

        for (int i = 0; i < bound; ++i) {
            r = r + s_k[i] * (alpha_k[i] - rou_k[i] * y_k[i].transpose() * r);
        }
        ++iter;
        energy_gap = total_energy - prev_energy;
    }
}

void UVGen::secondOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                              float total_energy, int size) {
    // CM algorithm
    int iter = 1;
    Eigen::VectorXf r = gradient;
    float error = 1e-4;
    float prev_energy = 0.0f;
    float energy_gap = total_energy - prev_energy;

    auto &vertex_map = _mesh->getVertices();
    auto &face_map = _mesh->getFaces();
    auto &faces_index = _mesh->getFaceIndex();
    while (total_energy > 100 && iter < 100) {
        // while(gradient.norm() > error || energy_gap > error || iter < 3) {
        std::cout << energy_gap << "," << gradient.norm() << std::endl;
        Eigen::VectorXf pk = -Hessian.inverse() * gradient;
        Eigen::VectorXf prev_gradient = gradient;
        prev_energy = total_energy;
        float tmax = 100.0;
        float alpha = 0.9;
        // find suitable step
        bool flip = false;
        for (auto it = face_map.begin(); it != face_map.end(); ++it) {
            Eigen::Vector2f u1 = uv_mapping->getVertices()[faces_index[it->first][0]]->position.head<2>();
            Eigen::Vector2f u2 = uv_mapping->getVertices()[faces_index[it->first][1]]->position.head<2>();
            Eigen::Vector2f u3 = uv_mapping->getVertices()[faces_index[it->first][2]]->position.head<2>();
            Eigen::Vector2f v1 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
            Eigen::Vector2f v2 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
            Eigen::Vector2f v3 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
            Eigen::Matrix2f mat;
            mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
            if (mat.determinant() < 0)
                std::cout << "flipped=" << mat.determinant() << ",face=" << it->first << std::endl;

            float a = (v3.y() - v1.y()) * (v2.x() - v1.x()) - (v3.x() - v1.x()) * (v2.y() - v1.y());
            float c = (u2.x() - u1.x()) * (u3.y() - u1.y()) - (u2.y() - u1.y()) * (u3.x() - u1.x());
            float b = (u2.x() - u1.x()) * (v3.y() - v1.y()) + (u3.y() - u1.y()) * (v2.x() - v1.x()) -
                      ((u2.y() - u1.y()) * (v3.x() - v1.x()) + (u3.x() - u1.x()) * (v2.y() - v1.y()));
            float delta = pow(b, 2.0) - 4.0 * a * c;
            if (delta < 0)
                continue;
            float root_1 = (-b - sqrt(delta)) / (2.0 * a);
            float root_2 = (-b + sqrt(delta)) / (2.0 * a);
            float left = root_1 < root_2 ? root_1 : root_2;
            float right = root_1 > root_2 ? root_1 : root_2;
            // cout<<"a="<<a<<", b="<<b<<", c="<<c<<endl;
            // cout<<"delta="<<delta<<",root="<<left<<", "<<right<<endl;
            float candidate_t = (left > 0) ? left : right;
            if (candidate_t <= 0.0)
                continue;
            if (candidate_t < tmax)
                tmax = candidate_t;
        }
        std::cout << "tmax=" << tmax << std::endl;
        tmax *= alpha;
        do {
            total_energy = 0.0f;
            Eigen::VectorXf tmp_coord_uv = uv_coord + tmax * pk;
            flip = false;
            for (auto it = face_map.begin(); it != face_map.end(); ++it) {
                Eigen::Vector3f p1 = vertex_map[faces_index[it->first][0]]->position;
                Eigen::Vector3f p2 = vertex_map[faces_index[it->first][1]]->position;
                Eigen::Vector3f p3 = vertex_map[faces_index[it->first][2]]->position;
                Eigen::Vector2f u1 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][0], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f u2 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][1], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f u3 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][2], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Vector3f U1 = Eigen::Vector3f(u1.x(), u1.y(), 0.0);
                Eigen::Vector3f U2 = Eigen::Vector3f(u2.x(), u2.y(), 0.0);
                Eigen::Vector3f U3 = Eigen::Vector3f(u3.x(), u3.y(), 0.0);
                Eigen::Vector2f v1 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f v2 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f v3 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Matrix2f mat;
                mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
                // cout<<"mat="<<mat<<endl;
                // symmetric Dirichlet energy
                // (1 + sigma1^-2 + sigma2-2)(sigma1^2 + sigma2^2)
                float orig_area = utils::triangleArea<3>(p1, p2, p3);
                float param_area = utils::triangleArea<3>(U1, U2, U3);
                float term1 = 1.0 + pow(orig_area, 2.0) / pow(param_area, 2.0);
                float term2 = ((u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() +
                               (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm()) /
                                  (4 * pow(orig_area, 2.0)) -
                              ((u3 - u1).dot(u2 - u1) * (p3 - p1).dot(p2 - p1)) / (2 * pow(orig_area, 2.0));
                // cout<<"param_area="<<param_area<<",det="<<mat.determinant()<<endl;
                total_energy += term1 * term2;
                if (mat.determinant() <= 0.0 || isnan(mat.determinant())) {
                    flip = true;
                    break;
                }
            }
            energy_gap = total_energy - prev_energy;
            if (energy_gap > 0.0 || flip)
                tmax *= alpha;
            if (!flip)
                std::cout << "find energy=" << total_energy << std::endl;
            if (tmax < 1e-44) {
                break;
            }
        } while (energy_gap > 0.0 || flip);
        std::cout << "find t=" << tmax << std::endl;
        if (tmax < 1e-44) {
            break;
        }
        uv_coord += tmax * pk;
        alpha = tmax;
        for (auto it = uv_mapping->getVertices().begin(); it != uv_mapping->getVertices().end(); ++it) {
            uv_mapping->getVertices()[it->first]->position =
                Eigen::Vector3f(uv_coord(2 * it->first, 0), uv_coord(2 * it->first + 1, 0), 0.0);
        }
        total_energy = 0.0;
        gradient.setZero();
        Hessian.setZero();
        updateGradientAndHessian(Hessian, gradient, total_energy, size);
        ++iter;
        energy_gap = total_energy - prev_energy;
    }
}

} // namespace geometry
} // namespace vernon