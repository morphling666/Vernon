#include "camera.h"

namespace vernon {

CVCamera::CVCamera(f32 fx, f32 fy, f32 cx, f32 cy) : focus_(fx, fy), principal_(cx, cy) {
    Eigen::Matrix3f orient = Eigen::Matrix3f::Identity();
    orient(1, 1) = -1;
    orient(2, 2) = -1;
    setRelativeFrame(Eigen::Vector3f::Zero(), std::move(orient));
}

const Eigen::Vector2f &CVCamera::focus() const { return focus_; }

const Eigen::Vector2f &CVCamera::principalPoint() const { return principal_; }

Eigen::Vector3f Camera::NDCSpaceToWorldSpace(const Eigen::Vector3f &ndc_pos) const {
    Eigen::Vector4f world_pos =
        (projection_ * view_).inverse() * Eigen::Vector4f(ndc_pos.x(), ndc_pos.y(), ndc_pos.z(), 1.0);
    return Eigen::Vector3f(world_pos.x() / world_pos.w(), world_pos.y() / world_pos.w(), world_pos.z() / world_pos.w());
}

Eigen::Vector3f Camera::worldSpaceToNDCSpace(const Eigen::Vector3f &world_pos) const {
    Eigen::Vector4f ndc_pos = projection_ * view_ * Eigen::Vector4f(world_pos.x(), world_pos.y(), world_pos.z(), 1.0);
    return Eigen::Vector3f(ndc_pos.x() / ndc_pos.w(), ndc_pos.y() / ndc_pos.w(), ndc_pos.z() / ndc_pos.w());
}

Camera::Camera(const CameraParam &param, const Eigen::Vector3f &up)
    : init_up_(up.normalized()), focus_dist_((param.focus - param.eye).norm()), z_near_(param.z_near),
      z_far_(param.z_far) {

    Eigen::Vector3f dir = (param.focus - param.eye).normalized();
    Eigen::Vector3f u = init_up_.cross(dir).normalized();
    Eigen::Vector3f v = dir.cross(u).normalized();

    Eigen::Matrix3f rotation;
    rotation.col(0) = -u;
    rotation.col(1) = v;
    rotation.col(2) = -dir;
    // Safe: Primitive::frameUpdate() publishes TransformUpdate, but no
    // subscribers exist yet so it's a no-op. Derived ctors call
    // subscribeSelfTransformUpdate() after projection is ready.
    setRelativeFrame(param.eye, std::move(rotation));
    // update view params
    updateViewMatrix();
}

void Camera::subscribeSelfTransformUpdate() {
    subscribe<Primitive3f::TransformUpdate>([this](const Primitive3f::TransformUpdate &) {
        updateViewMatrix();
        updateViewField();
    });
}

const Eigen::Vector3f &Camera::initUp() const { return init_up_; }

const Eigen::Vector3f &Camera::position() const { return frame().worldOrigin(); }

Eigen::Vector3f Camera::focus() const { return position() + direction() * focus_dist_; }

float Camera::focusDist() const { return focus_dist_; }

Eigen::Vector3f Camera::direction() const { return -frame().worldAxis(2); }

Eigen::Vector3f Camera::u() const { return -frame().worldAxis(0); }

Eigen::Vector3f Camera::v() const { return frame().worldAxis(1); }

void Camera::setU(const Eigen::Vector3f &u_axis) {
    Eigen::Vector3f v_axis = direction().cross(u_axis).normalized();

    Eigen::Matrix3f rotation;
    rotation.col(0) = -u_axis;
    rotation.col(1) = v_axis;
    rotation.col(2) = frame().worldAxis(2);
    setRelativeFrame(position(), std::move(rotation));
}

void Camera::updateViewMatrix() {
    Eigen::Matrix4f rotation{Eigen::Matrix4f::Identity()};
    rotation.block(0, 0, 3, 3) = frame().getWorldRotation().transpose();
    view_ = rotation * utils::translate<float, 3>(Eigen::Matrix4f::Identity(), -position());
}

void Camera::updateViewField() { view_field_ = getViewFieldBetweenZ(z_near_, z_far_); }

OrthographicCamera::OrthographicCamera(const OrthoCameraParam &param, const Eigen::Vector3f &up)
    : Camera(param, up), left_(param.left), right_(param.right), top_(param.top), bottom_(param.bottom) {
    setOrth(left_, right_, bottom_, top_, z_near_, z_far_);
    subscribeSelfTransformUpdate();
}

float OrthographicCamera::left() const { return left_; }

float OrthographicCamera::right() const { return right_; }

float OrthographicCamera::bottom() const { return bottom_; }

float OrthographicCamera::top() const { return top_; }

void OrthographicCamera::setOrth(float left, float right, float bottom, float top, float near, float far) {
    left_ = left;
    right_ = right;
    bottom_ = bottom;
    top_ = top;
    z_near_ = near;
    z_far_ = far;
    projection_ = utils::ortho(left, right, bottom, top, near, far);
    updateViewField();
}

void OrthographicCamera::scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    float ratio = right_ / top_;
    float length_x = right_top.x() - left_bottom.x();
    float length_y = right_top.y() - left_bottom.y();
    float length_z = right_top.z() - left_bottom.z();
    float min_length = length_x < length_y ? length_x : length_y;
    min_length = min_length < length_z ? min_length : length_z;
    float left = -min_length / 2.0;
    float bottom = left / ratio;
    setOrth(left, -left, bottom, -bottom, z_near_, z_far_);
}

ViewField OrthographicCamera::getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    ViewField region;
    Eigen::Vector3f left = NDCSpaceToWorldSpace(left_bottom);
    Eigen::Vector3f right = NDCSpaceToWorldSpace(right_top);
    Eigen::Vector3f dir = -frame().worldAxis(2);
    Eigen::Vector3f u = -frame().worldAxis(0);
    Eigen::Vector3f v = frame().worldAxis(1);

    Eigen::Vector3f far_dist = z_far_ * dir;
    Eigen::Vector3f far_view_center = position() + far_dist;

    Eigen::Vector3f left_extend = left - far_view_center;
    float left_x = left_extend.dot(u);
    float left_y = left_extend.dot(v);
    // left_x * u + left_y * v;
    Eigen::Vector3f right_extend = right - far_view_center;
    float right_x = right_extend.dot(u);
    float right_y = right_extend.dot(v);
    // right_x * u + right_y * v;

    region.near_plane = {position() + z_near_ * dir, -dir};
    region.far_plane = {position() + z_far_ * dir, dir};
    region.right_plane = {position() + right_x * u, -u};
    region.left_plane = {position() + left_x * u, u};
    region.top_plane = {position() + right_y * v, v};
    region.bottom_plane = {position() + left_y * v, -v};
    return region;
}

ViewField OrthographicCamera::getViewFieldBetweenZ(float near_z, float far_z) {
    ViewField region;
    Eigen::Vector3f dir = -frame().worldAxis(2);
    Eigen::Vector3f u = -frame().worldAxis(0);
    Eigen::Vector3f v = frame().worldAxis(1);

    region.near_plane = {position() + near_z * dir, -dir};
    region.far_plane = {position() + far_z * dir, dir};
    region.right_plane = {position() - right_ * u, -u};
    region.left_plane = {position() - left_ * u, u};
    region.top_plane = {position() + top_ * v, v};
    region.bottom_plane = {position() + bottom_ * v, -v};
    // corner position
    // near 4 corner position
    Eigen::Vector3f near_middle = position() + near_z * dir;
    Eigen::Vector3f near_left_middle = near_middle - left_ * u;
    Eigen::Vector3f near_right_middle = near_middle - right_ * u;
    region.near_left_bottom = near_left_middle + bottom_ * v;
    region.near_left_top = near_left_middle + top_ * v;
    region.near_right_bottom = near_right_middle + bottom_ * v;
    region.near_right_top = near_right_middle + top_ * v;
    // far 4 corner position
    Eigen::Vector3f far_middle = position() + far_z * dir;
    Eigen::Vector3f far_left_middle = near_middle - left_ * u;
    Eigen::Vector3f far_right_middle = near_middle - right_ * u;
    region.far_left_bottom = far_left_middle + bottom_ * v;
    region.far_left_top = far_left_middle + top_ * v;
    region.far_right_bottom = far_right_middle + bottom_ * v;
    region.far_right_top = far_right_middle + top_ * v;
    return region;
}

PerspectiveCamera::PerspectiveCamera(const PerspCameraParam &param, const Eigen::Vector3f &up)
    : Camera(param, up), width_(param.width), height_(param.height) {
    setPerspective(param.fov, width_, height_, z_near_, z_far_);
    subscribeSelfTransformUpdate();
}

float PerspectiveCamera::fov() const { return fov_; }

float PerspectiveCamera::width() const { return width_; }

float PerspectiveCamera::height() const { return height_; }

void PerspectiveCamera::setPerspective(float angle, float width, float height, float near, float far) {
    float aspect = width / height;
    fov_ = angle;
    width_ = width;
    height_ = height;
    z_near_ = near;
    z_far_ = far;
    projection_ = utils::perspective(angle, aspect, near, far);
    updateViewField();
}

ViewField PerspectiveCamera::getViewFieldBetweenZ(float near_z, float far_z) {
    ViewField region;
    float half_h = far_z * std::tan(fov_ * 0.5);
    float aspect = width_ / height_;
    float half_w = half_h * aspect;
    Eigen::Vector3f dir = -frame().worldAxis(2);
    Eigen::Vector3f u = -frame().worldAxis(0);
    Eigen::Vector3f v = frame().worldAxis(1);

    Eigen::Vector3f far_dist = far_z * dir;
    region.near_plane = {position() + near_z * dir, -dir};
    region.far_plane = {position() + far_z * dir, dir};
    region.right_plane = {position(), -v.cross(far_dist - half_w * u)};
    region.left_plane = {position(), v.cross(far_dist + half_w * u)};
    region.top_plane = {position(), -u.cross(far_dist + half_h * v)};
    region.bottom_plane = {position(), u.cross(far_dist - half_h * v)};
    // corner position
    float near_half_h = near_z * std::tan(fov_ * 0.5);
    float near_half_w = near_half_h * aspect;
    // near 4 corner position
    Eigen::Vector3f near_middle = position() + near_z * dir;
    Eigen::Vector3f near_left_middle = near_middle + near_half_w * u;
    Eigen::Vector3f near_right_middle = near_middle - near_half_w * u;
    region.near_left_bottom = near_left_middle - near_half_h * v;
    region.near_left_top = near_left_middle + near_half_h * v;
    region.near_right_bottom = near_right_middle - near_half_h * v;
    region.near_right_top = near_right_middle + near_half_h * v;
    // far 4 corner position
    Eigen::Vector3f far_middle = position() + far_z * dir;
    Eigen::Vector3f far_left_middle = far_middle + half_w * u;
    Eigen::Vector3f far_right_middle = far_middle - half_w * u;
    region.far_left_bottom = far_left_middle - half_h * v;
    region.far_left_top = far_left_middle + half_h * v;
    region.far_right_bottom = far_right_middle - half_h * v;
    region.far_right_top = far_right_middle + half_h * v;
    return region;
}

void PerspectiveCamera::scaleViewRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    /// TODO: adjust parameters to fit scene aabb
}

ViewField PerspectiveCamera::getSelectedRegion(const Eigen::Vector3f &left_bottom, const Eigen::Vector3f &right_top) {
    ViewField region;
    Eigen::Vector3f left = NDCSpaceToWorldSpace(left_bottom);
    Eigen::Vector3f right = NDCSpaceToWorldSpace(right_top);
    Eigen::Vector3f dir = -frame().worldAxis(2);
    Eigen::Vector3f u = -frame().worldAxis(0);
    Eigen::Vector3f v = frame().worldAxis(1);

    Eigen::Vector3f far_dist = z_far_ * dir;
    Eigen::Vector3f far_view_center = position() + far_dist;

    Eigen::Vector3f left_extend = left - far_view_center;
    float left_x = left_extend.dot(u);
    float left_y = left_extend.dot(v);
    // left_x * u + left_y * v;
    Eigen::Vector3f right_extend = right - far_view_center;
    float right_x = right_extend.dot(u);
    float right_y = right_extend.dot(v);
    // right_x * u + right_y * v;

    region.near_plane = {position() + z_near_ * dir, -dir};
    region.far_plane = {position() + z_far_ * dir, dir};
    region.right_plane = {position(), -v.cross(far_dist + right_x * u)};
    region.left_plane = {position(), v.cross(far_dist + left_x * u)};
    region.top_plane = {position(), -u.cross(far_dist + right_y * v)};
    region.bottom_plane = {position(), u.cross(far_dist + left_y * v)};
    return region;
}

} // namespace vernon
