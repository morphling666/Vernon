#include "camera.h"
#include "utils/utils.h"

namespace Vernon {

void Camera::updateRotateMatrix() {
    //    rotation.setIdentity();
    //    v = (up - up.dot(direction) * direction).normalized();
    //    u = v.cross(direction);
    // rotate to coordinate (-1,0,0), (0,1,0), (0,0,-1) direction
    rotation(0, 0) = -u.x();
    rotation(0, 1) = -u.y();
    rotation(0, 2) = -u.z();
    rotation(1, 0) = v.x();
    rotation(1, 1) = v.y();
    rotation(1, 2) = v.z();
    rotation(2, 0) = -direction.x();
    rotation(2, 1) = -direction.y();
    rotation(2, 2) = -direction.z();
}

void Camera::updateTranslationMatrix() {
    translation = TransformUtils::translate(VernonMatrix4::Identity(), -position);
}

void Camera::updateViewMatrix() {
    updateRotateMatrix();
    updateTranslationMatrix();
    view = rotation * translation;
    // std::cout<<"view="<<view<<std::endl;
}

void Camera::setScaleFactor(float scale) {}

void Camera::scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {}

void Camera::rotateView(const Eigen::Vector2f &screen_offset) {
    // rotate camera focus and also up vector to cross PI / 2 boundry
    float radius = (focus - position).norm();
    Eigen::Vector3f pos_offset = radius * (-screen_offset.x() * u + screen_offset.y() * v);
    Eigen::Vector3f axis = u;
    up = rotateWithAxis(up, axis, std::sin(screen_offset.y()), std::cos(screen_offset.y()));
    Eigen::Vector3f pos_after_move = position + pos_offset;
    direction = (focus - pos_after_move).normalized();
    position = focus - direction * radius;
    rotation.setIdentity();
    v = (up - up.dot(direction) * direction).normalized();
    u = v.cross(direction);
    updateViewMatrix();
}

void Camera::rotate(float angle, const Eigen::Vector3f &axis) {
    float radius = (focus - position).norm();
    Eigen::AngleAxisf angleAxis(angle, axis.normalized());
    VernonMatrix3 rot_matrix = angleAxis.matrix();
    direction = rot_matrix * direction;
    u = rot_matrix * u;
    v = rot_matrix * v;
    up = rot_matrix * up;
    focus = position + radius * direction;
}

void Camera::translate(const Eigen::Vector3f &offset) {
    position += offset;
    focus += offset;
}

void Camera::moveOnPlane(const Eigen::Vector2f &screen_offset) {
    Eigen::Vector3f offset = -screen_offset.x() * u + screen_offset.y() * v;
    position += offset;
    focus += offset;
    updateTranslationMatrix();
    view = rotation * translation;
}

void Camera::moveOnDirection(const Eigen::Vector2f &screen_offset) {
    VernonVector4 glm_dir(direction.x(), direction.y(), direction.z(), 1.0);
    VernonVector4 screen_dir = projection * rotation * VernonVector4(direction.x(), direction.y(), direction.z(), 1.0);
    VernonVector2 s_dir(screen_dir.x() / screen_dir.w(), screen_dir.y() / screen_dir.w());
    float sign = screen_offset.dot(s_dir) < 0.0 ? -1.0 : 1.0;
    float radius = 20.0;
    float len = sign * radius * screen_offset.norm();
    VernonVector3 offset = direction * len;
    position += offset;
    focus += offset;
    updateTranslationMatrix();
    view = rotation * translation;
}

VernonVector3 Camera::NDCSpaceToWorldSpace(const VernonVector3 &ndc_pos) {
    VernonVector4 world_pos = (projection * view).inverse() * VernonVector4(ndc_pos.x(), ndc_pos.y(), ndc_pos.z(), 1.0);
    return VernonVector3(world_pos.x() / world_pos.w(), world_pos.y() / world_pos.w(), world_pos.z() / world_pos.w());
}

VernonVector3 Camera::worldSpaceToNDCSpace(const VernonVector3 &world_pos) {
    VernonVector4 ndc_pos = projection * view * VernonVector4(world_pos.x(), world_pos.y(), world_pos.z(), 1.0);
    return VernonVector3(ndc_pos.x() / ndc_pos.w(), ndc_pos.y() / ndc_pos.w(), ndc_pos.z() / ndc_pos.w());
}

OrthographicCamera::OrthographicCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                                       const Eigen::Vector3f &up_vec, Primitive *parent_)
    : Camera(parent_) {
    position = pos;
    focus = focus_point;
    direction = (focus - position).normalized();
    up = up_vec.normalized();
    rotation.setIdentity();
    v = (up - up.dot(direction) * direction).normalized();
    u = v.cross(direction);
    updateViewMatrix();

    model.setIdentity();
    projection.setIdentity();
    type = ORTHOGRAPHIC_TYPE;
}

void OrthographicCamera::setOrth(float left, float right, float bottom, float top, float near, float far) {
    left_ = left;
    right_ = right;
    bottom_ = bottom;
    top_ = top;
    z_near = near;
    z_far = far;
    projection = TransformUtils::ortho(left, right, bottom, top, near, far);
    view_field.left_plane = PlaneSurface();
    view_field.right_plane = PlaneSurface();
    view_field.bottom_plane = PlaneSurface();
    view_field.top_plane = PlaneSurface();
    view_field.near_plane = PlaneSurface();
    view_field.far_plane = PlaneSurface();
}

void OrthographicCamera::setScaleFactor(float scale) {
    left_ /= scale;
    right_ /= scale;
    bottom_ /= scale;
    top_ /= scale;
    projection = TransformUtils::ortho(left_, right_, bottom_, top_, z_near, z_far);
}

void OrthographicCamera::scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    float ratio = right_ / top_;
    float length_x = right_top.x() - left_bottom.x();
    float length_y = right_top.y() - left_bottom.y();
    float length_z = right_top.z() - left_bottom.z();
    float max_length = length_x > length_y ? length_x : length_y;
    max_length = max_length > length_z ? max_length : length_z;
    right_ = max_length / 2.0 + (std::abs(right_top.x()) > std::abs(left_bottom.x()) ? std::abs(right_top.x())
                                                                                     : std::abs(left_bottom.x()));
    left_ = -right_;
    top_ = right_ / ratio;
    bottom_ = -top_;
    projection = TransformUtils::ortho(left_, right_, bottom_, top_, z_near, z_far);
}

ViewField OrthographicCamera::getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    ViewField region;
    Eigen::Vector3f left = NDCSpaceToWorldSpace(left_bottom);
    Eigen::Vector3f right = NDCSpaceToWorldSpace(right_top);

    Eigen::Vector3f far_dist = z_far * direction;
    Eigen::Vector3f far_view_center = position + far_dist;

    Eigen::Vector3f left_extend = left - far_view_center;
    float left_x = left_extend.dot(u);
    float left_y = left_extend.dot(v);
    // left_x * u + left_y * v;
    Eigen::Vector3f right_extend = right - far_view_center;
    float right_x = right_extend.dot(u);
    float right_y = right_extend.dot(v);
    // right_x * u + right_y * v;

    region.near_plane = {position + z_near * direction, -direction};
    region.far_plane = {position + z_far * direction, direction};
    region.right_plane = {position + right_x * u, -u};
    region.left_plane = {position + left_x * u, u};
    region.top_plane = {position + right_y * v, v};
    region.bottom_plane = {position + left_y * v, -v};
    return region;
}

void OrthographicCamera::updateViewField() {
    view_field.near_plane = {position + z_near * direction, -direction};
    view_field.far_plane = {position + z_far * direction, direction};
    view_field.right_plane = {position - right_ * u, -u};
    view_field.left_plane = {position - left_ * u, u};
    view_field.top_plane = {position + top_ * v, v};
    view_field.bottom_plane = {position + bottom_ * v, -v};
}

PerspectiveCamera::PerspectiveCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                                     const Eigen::Vector3f &up_vec, Primitive *parent_)
    : Camera(parent_) {
    position = pos;
    focus = focus_point;
    direction = (focus - position).normalized();
    up = up_vec.normalized();
    rotation.setIdentity();
    v = (up - up.dot(direction) * direction).normalized();
    u = v.cross(direction);
    updateViewMatrix();

    model.setIdentity();
    projection.setIdentity();
    type = PERSPECTIVE_TYPE;
}

void PerspectiveCamera::setPerspective(float angle, float width, float height, float near, float far) {
    float aspect = width / height;
    fov = angle;
    width_ = width;
    height_ = height;
    z_near = near;
    z_far = far;
    //    top_ = near * std::tan(glm::radians(angle));
    //    bottom_ = -top_;
    //    right_ = top_ * aspect;
    //    left_ = -right_;
    //    projection = glm::frustum(left_, right_, bottom_, top_, near, far);
    projection = TransformUtils::perspective(TransformUtils::radians(angle), aspect, near, far);
    view_field.left_plane = PlaneSurface();
    view_field.right_plane = PlaneSurface();
    view_field.bottom_plane = PlaneSurface();
    view_field.top_plane = PlaneSurface();
    view_field.near_plane = PlaneSurface();
    view_field.far_plane = PlaneSurface();
}

void PerspectiveCamera::updateViewField() {
    float half_h = z_far * std::tan(fov * 0.5);
    float aspect = width_ / height_;
    float half_w = half_h * aspect;
    Eigen::Vector3f far_dist = z_far * direction;
    view_field.near_plane = {position + z_near * direction, -direction};
    view_field.far_plane = {position + z_far * direction, direction};
    view_field.right_plane = {position, -v.cross(far_dist - half_w * u)};
    view_field.left_plane = {position, v.cross(far_dist + half_w * u)};
    view_field.top_plane = {position, -u.cross(far_dist + half_h * v)};
    view_field.bottom_plane = {position, u.cross(far_dist - half_h * v)};
}

ViewField PerspectiveCamera::getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    ViewField region;
    Eigen::Vector3f left = NDCSpaceToWorldSpace(left_bottom);
    Eigen::Vector3f right = NDCSpaceToWorldSpace(right_top);

    Eigen::Vector3f far_dist = z_far * direction;
    Eigen::Vector3f far_view_center = position + far_dist;

    Eigen::Vector3f left_extend = left - far_view_center;
    float left_x = left_extend.dot(u);
    float left_y = left_extend.dot(v);
    // left_x * u + left_y * v;
    Eigen::Vector3f right_extend = right - far_view_center;
    float right_x = right_extend.dot(u);
    float right_y = right_extend.dot(v);
    // right_x * u + right_y * v;

    region.near_plane = {position + z_near * direction, -direction};
    region.far_plane = {position + z_far * direction, direction};
    region.right_plane = {position, -v.cross(far_dist + right_x * u)};
    region.left_plane = {position, v.cross(far_dist + left_x * u)};
    region.top_plane = {position, -u.cross(far_dist + right_y * v)};
    region.bottom_plane = {position, u.cross(far_dist + left_y * v)};
    return region;
}

void PerspectiveCamera::setScaleFactor(float scale) {
    float aspect = width_ / height_;
    if (fov >= 1.0f && fov <= 45.0f)
        fov /= scale;
    if (fov <= 1.0f)
        fov = 1.0f;
    if (fov >= 45.0f)
        fov = 45.0f;
    projection = TransformUtils::perspective(TransformUtils::radians(fov), aspect, z_near, z_far);
    //    left_ /= scale;
    //    right_ /= scale;
    //    bottom_ /= scale;
    //    top_ /= scale;
    //    if (top_ >= 1000.0f) {
    //        top_ = 1000.0f;
    //        bottom_ = -top_;
    //        right_ = top_ * aspect;
    //        left_ = -right_;
    //    }
    //    projection = glm::frustum(left_, right_, bottom_, top_, z_near, z_far);
}

} // namespace Vernon
