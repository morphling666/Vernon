#include "transform.h"
#include "utils.h"

#include <stack>

namespace Vernon {

Transform::Transform(Transform *p)
    : scale_vector(VernonVector3::Ones()), origin(VernonVector3::Zero()), local_origin(VernonVector3::Zero()),
      axis_x(1.0, 0.0, 0.0), axis_y(0.0, 1.0, 0.0), axis_z(0.0, 0.0, 1.0), parent(p), proxy(nullptr),
      hierarchy_level(0), fixed(false) {
    local_axis_x = axis_x;
    local_axis_y = axis_y;
    local_axis_z = axis_z;
    if (p) {
        hierarchy_level = p->hierarchy_level + 1;
        local_origin = p->mapFromWorldToLocalPoint(origin);
        local_axis_x = p->mapFromWorldToLocalDirection(axis_x);
        local_axis_y = p->mapFromWorldToLocalDirection(axis_y);
        local_axis_z = p->mapFromWorldToLocalDirection(axis_z);
        p->children.push_back(this);
    }
}

Transform::Transform(const VernonVector3 &pos, Transform *p)
    : scale_vector(VernonVector3::Ones()), origin(pos), local_origin(pos), axis_x(1.0, 0.0, 0.0), axis_y(0.0, 1.0, 0.0),
      axis_z(0.0, 0.0, 1.0), parent(p), proxy(nullptr), hierarchy_level(0), fixed(false) {
    local_axis_x = axis_x;
    local_axis_y = axis_y;
    local_axis_z = axis_z;
    if (p) {
        hierarchy_level = p->hierarchy_level + 1;
        local_origin = p->mapFromWorldToLocalPoint(origin);
        local_axis_x = p->mapFromWorldToLocalDirection(axis_x);
        local_axis_y = p->mapFromWorldToLocalDirection(axis_y);
        local_axis_z = p->mapFromWorldToLocalDirection(axis_z);
        p->children.push_back(this);
    }
}

Transform::Transform(const VernonVector3 &pos, const VernonVector3 &x, const VernonVector3 &y, const VernonVector3 &z,
                     Transform *p)
    : scale_vector(VernonVector3::Ones()), origin(pos), local_origin(pos), axis_x(x.normalized()),
      axis_y(y.normalized()), axis_z(z.normalized()), parent(p), proxy(nullptr), hierarchy_level(0), fixed(false) {
    local_axis_x = axis_x;
    local_axis_y = axis_y;
    local_axis_z = axis_z;
    if (p) {
        hierarchy_level = p->hierarchy_level + 1;
        local_origin = p->mapFromWorldToLocalPoint(origin);
        local_axis_x = p->mapFromWorldToLocalDirection(axis_x);
        local_axis_y = p->mapFromWorldToLocalDirection(axis_y);
        local_axis_z = p->mapFromWorldToLocalDirection(axis_z);
        p->children.push_back(this);
    }
}

Transform::Transform(const Transform &trans) {
    scale_vector = trans.scale_vector;
    origin = trans.origin;
    local_origin = trans.local_origin;
    parent = trans.parent;
    children = trans.children;
    hierarchy_level = trans.hierarchy_level;
    axis_x = trans.axis_x;
    axis_y = trans.axis_y;
    axis_z = trans.axis_z;
    local_axis_x = trans.local_axis_x;
    local_axis_y = trans.local_axis_y;
    local_axis_z = trans.local_axis_z;
    fixed = trans.fixed;
    proxy = nullptr;
}

Transform &Transform::operator=(const Transform &trans) {
    scale_vector = trans.scale_vector;
    origin = trans.origin;
    local_origin = trans.local_origin;
    parent = trans.parent;
    children = trans.children;
    hierarchy_level = trans.hierarchy_level;
    axis_x = trans.axis_x;
    axis_y = trans.axis_y;
    axis_z = trans.axis_z;
    local_axis_x = trans.local_axis_x;
    local_axis_y = trans.local_axis_y;
    local_axis_z = trans.local_axis_z;
    fixed = trans.fixed;
    proxy = nullptr;
    return *this;
}

void Transform::initTransform(const VernonVector3 &pos, const VernonVector3 &x, const VernonVector3 &y,
                              const VernonVector3 &z, Transform *p) {
    scale_vector.setOnes();
    origin = pos;
    local_origin = pos;
    parent = p;
    hierarchy_level = 0;
    axis_x = x.normalized();
    axis_y = y.normalized();
    axis_z = z.normalized();
    local_axis_x = axis_x;
    local_axis_y = axis_y;
    local_axis_z = axis_z;
    proxy = nullptr;
    if (p) {
        hierarchy_level = p->hierarchy_level + 1;
        local_origin = p->mapFromWorldToLocalPoint(origin);
        local_axis_x = p->mapFromWorldToLocalDirection(axis_x);
        local_axis_y = p->mapFromWorldToLocalDirection(axis_y);
        local_axis_z = p->mapFromWorldToLocalDirection(axis_z);
        p->children.push_back(this);
    }
}

void Transform::createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    if (reflection::TypeInfo<Transform>::isMember("origin")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        QLabel *label = createLabel(widget, "Origin");
        layout->addWidget(label, row, 0, 1, 1);
        if (locker)
            locker->addItem(label);
        createWidgets(widget, "origin", *this, widgets);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(origin(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            if (locker)
                locker->addItem(w.second);
            ++i;
        }
    }
    ++row;
    if (reflection::TypeInfo<Transform>::isMember("axis_x")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "axis_x", *this, widgets);
        QLabel *label = createLabel(widget, "Axis X");
        if (locker)
            locker->addItem(label);
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(axis_x(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            if (locker)
                locker->addItem(w.second);
            ++i;
        }
    }
    ++row;
    if (reflection::TypeInfo<Transform>::isMember("axis_y")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "axis_y", *this, widgets);
        QLabel *label = createLabel(widget, "Axis Y");
        if (locker)
            locker->addItem(label);
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(axis_y(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            if (locker)
                locker->addItem(w.second);
            ++i;
        }
    }
    ++row;
    if (reflection::TypeInfo<Transform>::isMember("axis_z")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        createWidgets(widget, "axis_z", *this, widgets);
        QLabel *label = createLabel(widget, "Axis Z");
        if (locker)
            locker->addItem(label);
        layout->addWidget(label, row, 0, 1, 1);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(axis_z(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            if (locker)
                locker->addItem(w.second);
            ++i;
        }
    }
    ++row;
}

void Transform::setParent(Transform *p) {
    if (p) {
        parent = p;
        hierarchy_level = p->hierarchy_level + 1;
        local_origin = p->mapFromWorldToLocalPoint(origin);
        local_axis_x = p->mapFromWorldToLocalDirection(axis_x);
        local_axis_y = p->mapFromWorldToLocalDirection(axis_y);
        local_axis_z = p->mapFromWorldToLocalDirection(axis_z);
        p->children.push_back(this);
        //        std::cout << "local_pos="<<local_position<<std::endl;
        //        std::cout << "local_x="<<local_axis_x<<std::endl;
        //        std::cout << "local_y="<<local_axis_y<<std::endl;
        //        std::cout << "local_z="<<local_axis_z<<std::endl;
        //        std::cout << "local_up="<<local_up<<std::endl;

        //        std::cout << "pos="<<position<<std::endl;
        //        std::cout << "x="<<axis_x<<std::endl;
        //        std::cout << "y="<<axis_y<<std::endl;
        //        std::cout << "z="<<axis_z<<std::endl;
        //        std::cout << "up="<<up<<std::endl;

        //        std::cout << "===================="<<std::endl;
    }
}

void Transform::setOrigin(const VernonVector3 &pos) {
    origin = pos;
    local_origin = mapFromWorldToLocalPoint(origin);
    for (auto &child : children) {
        child->local_origin = child->origin - origin;
        updateCoordinate();
    }
}

void Transform::enableWorldProxy(Transform *proxy_) {
    proxy_->initTransform(origin, VernonVector3(1.0, 0.0, 0.0), VernonVector3(0.0, 1.0, 0.0),
                          VernonVector3(0.0, 0.0, 1.0));
    proxy_->setTransformable(false);
}

void Transform::enableParentProxy(Transform *proxy_) {
    proxy_->initTransform(origin, parent->axis_x, parent->axis_y, parent->axis_z);
    proxy_->setTransformable(false);
}

void Transform::disableProxy() { proxy = nullptr; }

void Transform::updateCoordinate() {
    origin = mapFromLocalToWorldPoint(local_origin);
    axis_x = mapFromLocalToWorldDirection(local_axis_x);
    axis_y = mapFromLocalToWorldDirection(local_axis_y);
    axis_z = mapFromLocalToWorldDirection(local_axis_z);
    for (auto &child : children) {
        child->updateCoordinate();
    }
}
// world_pos:(5,4) level1:(1,1) (1,-1), o:(1,2) level2:(1,2) (2,-1), o:(3,2)
// 9/sqrt(2)-1, 1/sqrt(2)-2
VernonVector3 Transform::mapFromWorldToLocalPoint(const VernonVector3 &world_pos) {
    // move back to origin
    if (!parent)
        return world_pos;
    VernonVector3 local_pos;
    local_pos.x() = parent->axis_x.dot(world_pos);
    local_pos.y() = parent->axis_y.dot(world_pos);
    local_pos.z() = parent->axis_z.dot(world_pos);
    return local_pos - parent->origin;
}

VernonVector3 Transform::mapFromLocalToWorldPoint(const VernonVector3 &local_pos) {
    if (!parent)
        return local_pos;
    VernonVector3 world_pos = parent->origin;
    world_pos += local_pos.x() * parent->axis_x;
    world_pos += local_pos.y() * parent->axis_y;
    world_pos += local_pos.z() * parent->axis_z;
    return world_pos;
}

VernonVector3 Transform::mapFromParentToLocalPoint(const VernonVector3 &parent_pos) {
    // move back to origin
    if (!parent)
        return parent_pos;
    VernonVector3 world_pos = parent->mapFromLocalToWorldPoint(parent_pos);
    return mapFromWorldToLocalPoint(world_pos);
}

VernonVector3 Transform::mapFromLocalToParentPoint(const VernonVector3 &local_pos) {
    if (!parent)
        return local_pos;
    VernonVector3 world_pos = mapFromLocalToWorldPoint(local_pos);
    return parent->mapFromWorldToLocalPoint(world_pos);
}

VernonVector3 Transform::mapFromWorldToLocalDirection(const VernonVector3 &world_dir) {
    // rotate to identity
    if (!parent)
        return world_dir;
    VernonVector3 local_dir;
    local_dir.x() = parent->axis_x.dot(world_dir);
    local_dir.y() = parent->axis_y.dot(world_dir);
    local_dir.z() = parent->axis_z.dot(world_dir);
    return local_dir;
}

VernonVector3 Transform::mapFromLocalToWorldDirection(const VernonVector3 &local_dir) {
    // rotate to identity
    if (!parent)
        return local_dir;
    VernonVector3 world_dir(0.0, 0.0, 0.0);
    world_dir += local_dir.x() * parent->axis_x;
    world_dir += local_dir.y() * parent->axis_y;
    world_dir += local_dir.z() * parent->axis_z;
    return world_dir;
}

VernonVector3 Transform::mapFromParentToLocalDirection(const VernonVector3 &parent_dir) {
    // rotate to identity
    if (!parent)
        return parent_dir;
    VernonVector3 world_dir = parent->mapFromLocalToWorldDirection(parent_dir);
    return mapFromWorldToLocalDirection(world_dir);
}

VernonVector3 Transform::mapFromLocalToParentDirection(const VernonVector3 &local_dir) {
    // rotate to identity
    if (!parent)
        return local_dir;
    VernonVector3 world_dir = mapFromLocalToWorldDirection(local_dir);
    return parent->mapFromWorldToLocalDirection(world_dir);
}

VernonMatrix4 Transform::getTranslation() { return TransformUtils::translate(VernonMatrix4::Identity(), local_origin); }

VernonMatrix4 Transform::getRotation() {
    VernonMatrix4 rot(VernonMatrix4::Identity());
    rot.block(0, 0, 3, 1) = local_axis_x;
    rot.block(0, 1, 3, 1) = local_axis_y;
    rot.block(0, 2, 3, 1) = local_axis_z;
    return rot;
}

VernonMatrix4 Transform::getScale() {
    VernonMatrix4 sc(VernonMatrix4::Identity());
    sc.block(0, 0, 3, 3) = scale_vector.asDiagonal();
    return sc;
}

void Transform::translate(const Eigen::Vector3f &offset) {
    origin += offset;
    local_origin = mapFromWorldToLocalPoint(origin);
    for (auto &child : children) {
        child->updateCoordinate();
    }
}
//(2,1) t=(2,2),s(3,3) (3,4) local_pos=(1,3),t=(1,1)，trs*trs*local_pos=(8,14)
void Transform::rotate(float angle, const Eigen::Vector3f &axis) {
    VernonVector3 tmp_x = axis_x;
    VernonVector3 tmp_y = axis_y;
    VernonVector3 tmp_z = axis_z;
    axis_x = rotateWithAxis(axis_x, axis, std::sin(angle), std::cos(angle));
    axis_y = rotateWithAxis(axis_y, axis, std::sin(angle), std::cos(angle));
    axis_z = rotateWithAxis(axis_z, axis, std::sin(angle), std::cos(angle));

    local_axis_x = mapFromWorldToLocalDirection(axis_x);
    local_axis_y = mapFromWorldToLocalDirection(axis_y);
    local_axis_z = mapFromWorldToLocalDirection(axis_z);
    for (auto &child : children) {
        child->updateCoordinate();
    }
}

void Transform::rotate(const Eigen::Matrix4f &rotat) {
    VernonVector4 orig_x = VernonVector4(axis_x.x(), axis_x.y(), axis_x.z(), 1.0);
    VernonVector4 orig_y = VernonVector4(axis_y.x(), axis_y.y(), axis_y.z(), 1.0);
    VernonVector4 orig_z = VernonVector4(axis_z.x(), axis_z.y(), axis_z.z(), 1.0);

    axis_x = (rotat * orig_x).head<3>();
    axis_y = (rotat * orig_y).head<3>();
    axis_z = (rotat * orig_z).head<3>();

    local_axis_x = mapFromWorldToLocalDirection(axis_x);
    local_axis_y = mapFromWorldToLocalDirection(axis_y);
    local_axis_z = mapFromWorldToLocalDirection(axis_z);
    for (auto &child : children) {
        child->updateCoordinate();
    }
}

void Transform::scale(const Eigen::Vector3f &scale_factor) {
    scale_vector.cwiseProduct(scale_factor);
    for (auto &child : children) {
        child->local_origin = child->local_origin.cwiseProduct(scale_factor);
        child->updateCoordinate();
    }
}

void Transform::transform(const VernonMatrix4 &trans) {
    VernonVector4 orig_x = VernonVector4(axis_x.x(), axis_x.y(), axis_x.z(), 0.0);
    VernonVector4 orig_y = VernonVector4(axis_y.x(), axis_y.y(), axis_y.z(), 0.0);
    VernonVector4 orig_z = VernonVector4(axis_z.x(), axis_z.y(), axis_z.z(), 0.0);
    VernonVector4 orig_origin = VernonVector4(0.0, 0.0, 0.0, 1.0);

    axis_x = (trans * orig_x).head<3>().normalized();
    axis_y = (trans * orig_y).head<3>().normalized();
    axis_z = (trans * orig_z).head<3>().normalized();
    origin += (trans * orig_origin).head<3>();
    // std::cout<<"transform="<<trans<<std::endl;
    // std::cout<<"axis_x="<<axis_x<<std::endl;
    // std::cout<<"axis_y="<<axis_y<<std::endl;
    // std::cout<<"axis_z="<<axis_z<<std::endl;
    // std::cout<<"origin="<<origin<<std::endl;
    local_origin = mapFromWorldToLocalPoint(origin);
    local_axis_x = mapFromWorldToLocalDirection(axis_x);
    local_axis_y = mapFromWorldToLocalDirection(axis_y);
    local_axis_z = mapFromWorldToLocalDirection(axis_z);
    for (auto &child : children) {
        VernonVector4 tmp(child->local_origin.x(), child->local_origin.y(), child->local_origin.z(), 1.0);
        child->local_origin = (trans * tmp).head<3>();
        child->updateCoordinate();
    }
}

void Transform::translateOnPosition(const Eigen::Vector3f &offset, Eigen::Vector3f &pos) {
    // origin += offset;
    // local_origin = mapFromWorldToLocalPoint(origin);
    pos += offset;
}

void Transform::rotateOnPosition(float angle, const Eigen::Vector3f &axis, Eigen::Vector3f &pos) {
    VernonMatrix4 rot = TransformUtils::rotate(VernonMatrix4::Identity(), angle, axis);

    Eigen::Vector3f relative_pos = pos - origin;
    Eigen::Vector4f relative_pos_4 = rot * Eigen::Vector4f(relative_pos.x(), relative_pos.y(), relative_pos.z(), 1.0);
    pos += relative_pos_4.head<3>();
}

void Transform::scaleOnPosition(const Eigen::Vector3f &scale_factor, Eigen::Vector3f &pos) {
    Eigen::Matrix3f rot;
    rot.col(0) = axis_x;
    rot.col(1) = axis_y;
    rot.col(2) = axis_z;
    Eigen::Vector3f relative_pos = pos - origin;
    relative_pos = rot.transpose() * relative_pos;
    relative_pos.x() *= scale_factor.x();
    relative_pos.y() *= scale_factor.y();
    relative_pos.z() *= scale_factor.z();
    relative_pos = rot * relative_pos;
    pos += relative_pos;
}

void Transform::rotateOnPosition(const Eigen::Matrix4f &rotat, Eigen::Vector3f &pos) {

    Eigen::Vector3f relative_pos = pos - origin;
    Eigen::Vector4f relative_pos_4 = rotat * Eigen::Vector4f(relative_pos.x(), relative_pos.y(), relative_pos.z(), 1.0);
    pos = origin + relative_pos_4.head<3>();
}

void Transform::transformOnPosition(const Eigen::Matrix4f &trans, Eigen::Vector3f &pos) {
    Eigen::Vector3f relative_pos = pos - origin;
    Eigen::Vector4f relative_pos_4 = trans * Eigen::Vector4f(relative_pos.x(), relative_pos.y(), relative_pos.z(), 1.0);
    pos = origin + relative_pos_4.head<3>();
}

namespace TransformUtils {

float radians(float angle) { return angle * M_PI / 180; }

VernonMatrix4 translate(const VernonMatrix4 &prev_trans, const VernonVector3 &offset) {
    VernonMatrix4 trans(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        trans(i, 3) = offset(i);
    }
    return prev_trans * trans;
}

VernonMatrix4 rotate(const VernonMatrix4 &prev_rot, float angle, const VernonVector3 &axis) {
    VernonMatrix3 N;
    VernonVector3 axis_norm = axis.normalized();
    ;

    N << 0, -axis_norm(2), axis_norm(1), axis_norm(2), 0, -axis_norm(0), -axis_norm(1), axis_norm(0), 0;
    VernonMatrix3 I = VernonMatrix3::Identity();
    VernonMatrix3 R =
        std::cos(angle) * I + (1 - std::cos(angle)) * axis_norm * axis_norm.transpose() + std::sin(angle) * N;

    VernonMatrix4 rot;
    rot << R(0, 0), R(0, 1), R(0, 2), 0, R(1, 0), R(1, 1), R(1, 2), 0, R(2, 0), R(2, 1), R(2, 2), 0, 0, 0, 0, 1;
    return prev_rot * rot;
}

VernonMatrix4 scale(const VernonMatrix4 &prev_scale, const VernonVector3 &scale_factor) {
    VernonMatrix4 sc(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        sc(i, i) = scale_factor(i);
    }
    return prev_scale * sc;
}

void detachTransform(const VernonMatrix4 &transform, VernonVector3 &translate, VernonMatrix4 &rotation,
                     VernonVector3 &scale) {
    translate = VernonVector3(transform(0, 3), transform(1, 3), transform(2, 3));
    rotation = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation(i, j) = transform(i, j);
        }
    }
    for (int i = 0; i < 3; ++i) {
        scale(i) = std::sqrt(rotation(0, i) * rotation(0, i) + rotation(1, i) * rotation(1, i) +
                             rotation(2, i) * rotation(2, i));
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation(i, j) = rotation(i, j) / scale(j);
        }
    }
}

VernonMatrix4 perspective(float eye_fov, float aspect, float z_near, float z_far) {
    VernonMatrix4 projection;
    float half_angle = 0.5 * eye_fov;
    projection << std::tan(M_PI_2 - half_angle) / aspect, 0, 0, 0, 0, std::tan(M_PI_2 - half_angle), 0, 0, 0, 0,
        -(z_near + z_far) / (z_far - z_near), -2 * z_far * z_near / (z_far - z_near), 0, 0, -1, 0;
    return projection;
}

VernonMatrix4 frustum(float left, float right, float bottom, float top, float z_near, float z_far) {
    VernonMatrix4 projection;
    projection << 2 * z_near / (right - left), 0, (right + left) / (right - left), 0, 0, 2 * z_near / (top - bottom),
        (top + bottom) / (top - bottom), 0, 0, 0, -(z_near + z_far) / (z_far - z_near),
        -2 * z_far * z_near / (z_far - z_near), 0, 0, -1, 0;
    return projection;
}

VernonMatrix4 ortho(float left, float right, float bottom, float top, float z_near, float z_far) {
    VernonMatrix4 projection;
    projection << 2 / (right - left), 0, 0, -(right + left) / (right - left), 0, 2 / (top - bottom), 0,
        -(top + bottom) / (top - bottom), 0, 0, -2 / (z_far - z_near), -(z_far + z_near) / (z_far - z_near), 0, 0, 0, 1;
    return projection;
}

VernonMatrix4 lookAt(const VernonVector3 &eye, const VernonVector3 &target, const VernonVector3 &up) {
    // move back to origin
    VernonMatrix4 translation(VernonMatrix4::Identity());
    for (int i = 0; i < 3; ++i) {
        translation(i, 3) = -eye(i);
    }
    // rotate to identity
    VernonMatrix4 rotation(VernonMatrix4::Identity());
    Eigen::Vector3f direction = (target - eye).normalized();
    Eigen::Vector3f v = (up - up.dot(direction) * direction).normalized();
    Eigen::Vector3f u = v.cross(direction);
    rotation(0, 0) = -u.x();
    rotation(0, 1) = -u.y();
    rotation(0, 2) = -u.z();

    rotation(1, 0) = v.x();
    rotation(1, 1) = v.y();
    rotation(1, 2) = v.z();

    rotation(2, 0) = -direction.x();
    rotation(2, 1) = -direction.y();
    rotation(2, 2) = -direction.z();

    return rotation * translation;
}

} // namespace TransformUtils

} // namespace Vernon
