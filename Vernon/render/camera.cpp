#include "camera.h"
#include "utils/transform.h"
#include "utils/utils.h"

namespace Vernon {

void Camera::updateRotateMatrix() {
    // rotation.setIdentity();
    // v = (up - up.dot(direction) * direction).normalized();
    // u = v.cross(direction);
    // rotate to coordinate (-1,0,0), (0,1,0), (0, 0,-1) direction
    rotation(0, 0) = -_u.x();
    rotation(0, 1) = -_u.y();
    rotation(0, 2) = -_u.z();
    rotation(1, 0) = _v.x();
    rotation(1, 1) = _v.y();
    rotation(1, 2) = _v.z();
    rotation(2, 0) = -_direction.x();
    rotation(2, 1) = -_direction.y();
    rotation(2, 2) = -_direction.z();
}

void Camera::updateTranslationMatrix() {
    translation = Utils::translate<float>(Eigen::Matrix4f::Identity(), -_position);
}

void Camera::updateView() {
    updateViewMatrix();
    updateViewField();
}

void Camera::updateViewMatrix() {
    updateRotateMatrix();
    updateTranslationMatrix();
    _view = rotation * translation;
    // std::cout<<"view="<<view<<std::endl;
}

void Camera::rotateView(const Eigen::Vector2f &screen_offset) {
    // rotate camera focus and also up vector to cross PI / 2 boundry
    float radius = (_focus - _position).norm();
    Eigen::Vector3f pos_offset = radius * (-screen_offset.x() * _u + screen_offset.y() * _v);
    Eigen::Vector3f axis = _u;
    up = Utils::rotateWithAxis(up, axis, std::sin(screen_offset.y()), std::cos(screen_offset.y()));
    Eigen::Vector3f pos_after_move = _position + pos_offset;
    _direction = (_focus - pos_after_move).normalized();
    _position = _focus - _direction * radius;
    rotation.setIdentity();
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateView();
    // updateViewMatrix();
}

void Camera::rotate(float angle, const Eigen::Vector3f &axis) {
    float radius = (_focus - _position).norm();
    Eigen::AngleAxisf angleAxis(angle, axis.normalized());
    Eigen::Matrix3f rot_matrix = angleAxis.matrix();
    _direction = rot_matrix * _direction;
    _u = rot_matrix * _u;
    _v = rot_matrix * _v;
    up = rot_matrix * up;
    _focus = _position + radius * _direction;
}

void Camera::translate(const Eigen::Vector3f &offset) {
    _position += offset;
    _focus += offset;
    rotation.setIdentity();
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateView();
    // updateViewMatrix();
}

void Camera::translatePosition(const Eigen::Vector3f &offset) {
    _position += offset;
    rotation.setIdentity();
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateView();
    // updateViewMatrix();
}

void Camera::rotateFocusByPosition(const Eigen::Vector3f &focus_offset) {
    Eigen::Vector3f cur_focus = _focus + focus_offset;
    _direction = (cur_focus - _position).normalized();
    float radius = (_focus - _position).norm();
    _focus = _position + radius * _direction;
    float arc_y = focus_offset.dot(_v.normalized());
    float arc_x = focus_offset.dot(_u.normalized());
    float angle_y = arc_y / radius;
    float angle_x = arc_x / radius;
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateView();
    // updateViewMatrix();
}

void Camera::rotatePositionByFocus(const Eigen::Vector3f &position_offset) {
    Eigen::Vector3f cur_pos = _position + position_offset;
    _direction = (_focus - cur_pos).normalized();
    float radius = (_focus - _position).norm();
    _position = _focus - radius * _direction;
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateView();
    // updateViewMatrix();
}

void Camera::moveOnPlane(const Eigen::Vector2f &screen_offset) {
    Eigen::Vector3f offset = -screen_offset.x() * _u + screen_offset.y() * _v;
    _position += offset;
    _focus += offset;
    updateTranslationMatrix();
    _view = rotation * translation;
    updateViewField();
}

void Camera::moveOnDirection(const Eigen::Vector2f &screen_offset) {
    Eigen::Vector4f glm_dir(_direction.x(), _direction.y(), _direction.z(), 1.0);
    Eigen::Vector4f screen_dir =
        _projection * rotation * Eigen::Vector4f(_direction.x(), _direction.y(), _direction.z(), 1.0);
    Eigen::Vector2f s_dir(screen_dir.x() / screen_dir.w(), screen_dir.y() / screen_dir.w());
    float sign = screen_offset.dot(s_dir) < 0.0 ? -1.0 : 1.0;
    float radius = 20.0;
    float len = sign * radius * screen_offset.norm();
    Eigen::Vector3f offset = _direction * len;
    _position += offset;
    _focus += offset;
    updateTranslationMatrix();
    _view = rotation * translation;
    updateViewField();
}

Eigen::Vector3f Camera::NDCSpaceToWorldSpace(const Eigen::Vector3f &ndc_pos) {
    Eigen::Vector4f world_pos =
        (_projection * _view).inverse() * Eigen::Vector4f(ndc_pos.x(), ndc_pos.y(), ndc_pos.z(), 1.0);
    return Eigen::Vector3f(world_pos.x() / world_pos.w(), world_pos.y() / world_pos.w(), world_pos.z() / world_pos.w());
}

Eigen::Vector3f Camera::worldSpaceToNDCSpace(const Eigen::Vector3f &world_pos) {
    Eigen::Vector4f ndc_pos = _projection * _view * Eigen::Vector4f(world_pos.x(), world_pos.y(), world_pos.z(), 1.0);
    return Eigen::Vector3f(ndc_pos.x() / ndc_pos.w(), ndc_pos.y() / ndc_pos.w(), ndc_pos.z() / ndc_pos.w());
}

OrthographicCamera::OrthographicCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                                       const Eigen::Vector3f &up_vec) {
    _position = pos;
    _focus = focus_point;
    _direction = (_focus - _position).normalized();
    up = up_vec.normalized();
    rotation.setIdentity();
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateViewMatrix();
    _projection.setIdentity();
    _type = CameraType::ORTHOGRAPHIC_TYPE;
}

void OrthographicCamera::setOrth(float left, float right, float bottom, float top, float near, float far) {
    left_ = left;
    right_ = right;
    bottom_ = bottom;
    top_ = top;
    z_near = near;
    z_far = far;
    _projection = Utils::ortho(left, right, bottom, top, near, far);
    updateViewField();
    // view_field.left_plane = Geometry::PlaneSurface();
    // view_field.right_plane = Geometry::PlaneSurface();
    // view_field.bottom_plane = Geometry::PlaneSurface();
    // view_field.top_plane = Geometry::PlaneSurface();
    // view_field.near_plane = Geometry::PlaneSurface();
    // view_field.far_plane = Geometry::PlaneSurface();
}

void OrthographicCamera::setScaleFactor(float scale) {
    left_ /= scale;
    right_ /= scale;
    bottom_ /= scale;
    top_ /= scale;
    _projection = Utils::ortho(left_, right_, bottom_, top_, z_near, z_far);
}

void OrthographicCamera::scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    float ratio = right_ / top_;
    float length_x = right_top.x() - left_bottom.x();
    float length_y = right_top.y() - left_bottom.y();
    float length_z = right_top.z() - left_bottom.z();
    float min_length = length_x < length_y ? length_x : length_y;
    min_length = min_length < length_z ? min_length : length_z;
    right_ = min_length / 2.0;
    left_ = -right_;
    top_ = right_ / ratio;
    bottom_ = -top_;
    _projection = Utils::ortho(left_, right_, bottom_, top_, z_near, z_far);
}

Geometry::ViewField OrthographicCamera::getSelectedRegion(const Eigen::Vector3f &left_bottom,
                                                          const Eigen::Vector3f &right_top) {
    Geometry::ViewField region;
    Eigen::Vector3f left = NDCSpaceToWorldSpace(left_bottom);
    Eigen::Vector3f right = NDCSpaceToWorldSpace(right_top);

    Eigen::Vector3f far_dist = z_far * _direction;
    Eigen::Vector3f far_view_center = _position + far_dist;

    Eigen::Vector3f left_extend = left - far_view_center;
    float left_x = left_extend.dot(_u);
    float left_y = left_extend.dot(_v);
    // left_x * u + left_y * v;
    Eigen::Vector3f right_extend = right - far_view_center;
    float right_x = right_extend.dot(_u);
    float right_y = right_extend.dot(_v);
    // right_x * u + right_y * v;

    region.near_plane = {_position + z_near * _direction, -_direction};
    region.far_plane = {_position + z_far * _direction, _direction};
    region.right_plane = {_position + right_x * _u, -_u};
    region.left_plane = {_position + left_x * _u, _u};
    region.top_plane = {_position + right_y * _v, _v};
    region.bottom_plane = {_position + left_y * _v, -_v};
    return region;
}

void OrthographicCamera::updateViewField() {
    view_field.near_plane = {_position + z_near * _direction, -_direction};
    view_field.far_plane = {_position + z_far * _direction, _direction};
    view_field.right_plane = {_position - right_ * _u, -_u};
    view_field.left_plane = {_position - left_ * _u, _u};
    view_field.top_plane = {_position + top_ * _v, _v};
    view_field.bottom_plane = {_position + bottom_ * _v, -_v};
}

PerspectiveCamera::PerspectiveCamera(const Eigen::Vector3f &pos, const Eigen::Vector3f &focus_point,
                                     const Eigen::Vector3f &up_vec) {
    _position = pos;
    _focus = focus_point;
    _direction = (_focus - _position).normalized();
    up = up_vec.normalized();
    rotation.setIdentity();
    _v = (up - up.dot(_direction) * _direction).normalized();
    _u = _v.cross(_direction);
    updateViewMatrix();
    _projection.setIdentity();
    _type = CameraType::PERSPECTIVE_TYPE;
}

void PerspectiveCamera::setPerspective(float angle, float width, float height, float near, float far) {
    float aspect = width / height;
    fov = angle;
    width_ = width;
    height_ = height;
    z_near = near;
    z_far = far;
    _projection = Utils::perspective(Utils::radians(angle), aspect, near, far);
    updateViewField();
    // view_field.left_plane = Geometry::PlaneSurface();
    // view_field.right_plane = Geometry::PlaneSurface();
    // view_field.bottom_plane = Geometry::PlaneSurface();
    // view_field.top_plane = Geometry::PlaneSurface();
    // view_field.near_plane = Geometry::PlaneSurface();
    // view_field.far_plane = Geometry::PlaneSurface();
}

void PerspectiveCamera::updateViewField() {
    float half_h = z_far * std::tan(fov * 0.5);
    float aspect = width_ / height_;
    float half_w = half_h * aspect;
    Eigen::Vector3f far_dist = z_far * _direction;
    view_field.near_plane = {_position + z_near * _direction, -_direction};
    view_field.far_plane = {_position + z_far * _direction, _direction};
    view_field.right_plane = {_position, -_v.cross(far_dist - half_w * _u)};
    view_field.left_plane = {_position, _v.cross(far_dist + half_w * _u)};
    view_field.top_plane = {_position, -_u.cross(far_dist + half_h * _v)};
    view_field.bottom_plane = {_position, _u.cross(far_dist - half_h * _v)};
}

void PerspectiveCamera::scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    // float ratio = right_ / top_;
    // float length_x = right_top.x() - left_bottom.x();
    // float length_y = right_top.y() - left_bottom.y();
    // float length_z = right_top.z() - left_bottom.z();
    // float min_length = length_x < length_y ? length_x : length_y;
    // min_length = min_length < length_z ? min_length : length_z;
    // right_ = min_length / 2.0;
    // left_ = -right_;
    // top_ = right_ / ratio;
    // bottom_ = -top_;
    // projection = Utils::ortho(left_, right_, bottom_, top_, z_near, z_far);
}

Geometry::ViewField PerspectiveCamera::getSelectedRegion(const Eigen::Vector3f &left_bottom,
                                                         const Eigen::Vector3f &right_top) {
    Geometry::ViewField region;
    Eigen::Vector3f left = NDCSpaceToWorldSpace(left_bottom);
    Eigen::Vector3f right = NDCSpaceToWorldSpace(right_top);

    Eigen::Vector3f far_dist = z_far * _direction;
    Eigen::Vector3f far_view_center = _position + far_dist;

    Eigen::Vector3f left_extend = left - far_view_center;
    float left_x = left_extend.dot(_u);
    float left_y = left_extend.dot(_v);
    // left_x * u + left_y * v;
    Eigen::Vector3f right_extend = right - far_view_center;
    float right_x = right_extend.dot(_u);
    float right_y = right_extend.dot(_v);
    // right_x * u + right_y * v;

    region.near_plane = {_position + z_near * _direction, -_direction};
    region.far_plane = {_position + z_far * _direction, _direction};
    region.right_plane = {_position, -_v.cross(far_dist + right_x * _u)};
    region.left_plane = {_position, _v.cross(far_dist + left_x * _u)};
    region.top_plane = {_position, -_u.cross(far_dist + right_y * _v)};
    region.bottom_plane = {_position, _u.cross(far_dist + left_y * _v)};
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
    _projection = Utils::perspective(Utils::radians(fov), aspect, z_near, z_far);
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
