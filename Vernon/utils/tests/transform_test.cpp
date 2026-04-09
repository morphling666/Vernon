#include "utils/transform.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace vernon;

TEST(TransformTest, TransformUtils) {
    Eigen::Matrix4f trans(Eigen::Matrix4f::Identity());
    trans = utils::rotate<float>(trans, utils::radians(45.f), Eigen::Vector3f(1.0, 1.0, 1.0));
    trans = utils::translate<float, 3>(trans, Eigen::Vector3f(1.0, 2.0, 1.5));
    trans = utils::scale<float, 3>(trans, Eigen::Vector3f(1.0, 2.0, 1.5));
    trans = utils::perspective(utils::radians(45.f), 1.0f, 0.1f, 1000.0f);
    trans = utils::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans = utils::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans =
        utils::lookAt(Eigen::Vector3f(1.0, 2.0, 1.0), Eigen::Vector3f(0.5, 0.5, -1.5), Eigen::Vector3f(0.0, 1.0, 0.0));
    // std::cout << trans.getRotation() << std::endl;
    Eigen::Vector4f res(2.0, 4.5, 11.5, 1.0);
    std::cout << trans << std::endl;
    std::cout << "==================" << std::endl;

    Eigen::Matrix4f test_trans =
        utils::translate<float, 3>(Eigen::Matrix4f::Identity(), Eigen::Vector3f(1.0, 2.0, 1.5));
    Eigen::Matrix4f test_rot =
        utils::rotate<float>(Eigen::Matrix4f::Identity(), utils::radians(45.f), Eigen::Vector3f(1.0, 1.0, 1.0));
    Eigen::Matrix4f test_sc = utils::scale<float, 3>(Eigen::Matrix4f::Identity(), Eigen::Vector3f(1.0, 2.0, 1.5));
    Eigen::Matrix4f test_transform = test_trans * test_rot * test_sc;
    auto [t, r, s] = utils::decomposeTransform<float, 3>(test_transform);
    Eigen::Matrix3f rot3 = test_rot.block<3, 3>(0, 0);
    EXPECT_EQ(t, Eigen::Vector3f(1.0, 2.0, 1.5));
    EXPECT_EQ(r, rot3);
    EXPECT_EQ(s, Eigen::Vector3f(1.0, 2.0, 1.5));
    utils::polarDecompose<float, 3>(test_transform.block(0, 0, 3, 3));
}

TEST(TransformTest, Transform2D) {
    utils::Transform2f parent;
    utils::Transform2f child;
    child.setRelativeFrame(Eigen::Vector2f(1, 1), Eigen::Matrix2f::Identity());
    child.setTransformParent(&parent);

    parent.translate(Eigen::Vector2f(2, 1));
    for (int i = 0; i < 2; ++i) {
        EXPECT_FLOAT_EQ(child.relativeOrigin()(i), Eigen::Vector2f(1, 1)(i));
        EXPECT_FLOAT_EQ(child.worldOrigin()(i), Eigen::Vector2f(3, 2)(i));

        EXPECT_FLOAT_EQ(parent.relativeOrigin()(i), Eigen::Vector2f(2, 1)(i));
        EXPECT_FLOAT_EQ(parent.worldOrigin()(i), Eigen::Vector2f(2, 1)(i));
    }
}

class Point : public utils::Transform3f {
public:
    Point(Eigen::Vector3f pos) : position(std::move(pos)) {}
    Eigen::Vector3f getPosition() const {
        Eigen::Vector4f pos4{Eigen::Vector4f::Ones()};
        pos4.segment<3>(0) = position;
        return (getWorldTransform() * utils::Transform3f(rest_frame_).getWorldTransform().inverse() * pos4).head<3>();
    }

protected:
    void chasingFrame(const utils::Frame3f &from_frame, const utils::Frame3f &to_frame) override {
        position = to_frame.worldOrigin();
    }

private:
    Eigen::Vector3f position;
};

class Object : public utils::Transform3f {
public:
    Object() = default;
    template <typename... Args> Point *append(Args &&...args) {
        auto &p = points.emplace_back(std::make_unique<Point>(std::forward<Args>(args)...));
        p->setTransformParent(this);
        return p.get();
    }

private:
    std::vector<std::unique_ptr<Point>> points;
};
// world origin: (0, 0, 0)
// points1 origin: (0, 1, 0)
// points2 origin: (0, 2, 0)
TEST(TransformTest, TransformTreeUpdate) {
    Point point1(Eigen::Vector3f(1, 1, 1));
    point1.setRelativeFrame(Eigen::Vector3f(0, 1, 0),
                            Eigen::AngleAxisf(M_PI / 6, Eigen::Vector3f(0, 0, 1)).toRotationMatrix());
    point1.setLocalScale(Eigen::Vector3f(2, 4, 8));

    Point point2(Eigen::Vector3f(1, 3, 2));
    point2.setRelativeFrame(Eigen::Vector3f(0, 1, 0),
                            Eigen::AngleAxisf(0, Eigen::Vector3f(0, 0, 1)).toRotationMatrix());

    point2.setTransformParent(&point1, utils::FrameUpdateRule::KeepRelativeFrame);
    // [2, 5, 3].cwiseProduct(2, 4, 8) = [4, 20, 24]
    // [0.866025   -0.5   0] [  4 ]   [-6.5359]
    // [   0.5   0.866025 0] [ 20 ] = [20.3205]
    // [    0        0    1] [ 24 ]    [24]
    Eigen::Matrix4f worldTransform = point2.getWorldTransform();
    Eigen::Vector4f method1 = (worldTransform * Eigen::Vector4f(2, 4, 3, 1));
    Eigen::Vector3f method2 = point2.mapFromLocalToWorldPosition(Eigen::Vector3f(2, 4, 3));

    std::cout << "points1 origin=" << point1.worldOrigin() << std::endl;
    std::cout << "points1 local origin=" << point1.relativeOrigin() << std::endl;
    std::cout << "points1 axis=" << point1.worldAxis() << std::endl;
    std::cout << "points1 local axis=" << point1.relativeAxis() << std::endl;

    std::cout << "points2 origin=" << point2.worldOrigin() << std::endl;
    std::cout << "points2 local origin=" << point2.relativeOrigin() << std::endl;
    std::cout << "points2 axis=" << point2.worldAxis() << std::endl;
    std::cout << "points2 local axis=" << point2.relativeAxis() << std::endl;

    std::cout << "method1=" << method1.head<3>() << std::endl;
    std::cout << "method2=" << method2 << std::endl;

    std::cout << "local method1=" << (worldTransform.inverse() * method1).head<3>() << std::endl;
    std::cout << "local method2=" << point2.mapFromWorldToLocalPosition(method2) << std::endl;
}

void setConfiguration(Object &joint, const Eigen::VectorXf &q) {
    utils::Frame3f rest_frame = joint.restFrame();
    rest_frame.rotate(q(0), Eigen::Vector3f(0, -1, 0));
    joint.setRelativeFrame(rest_frame.worldOrigin(), rest_frame.worldAxis());
}

TEST(TransformTest, JointLinkTransform) {
    // init transform
    Object joint;
    joint.setRelativeFrame(Eigen::Vector3f(0, 0, 0));
    Object link;
    link.setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    Point &p1 = *link.append(Eigen::Vector3f(2, 4, 3));
    Point &p2 = *link.append(Eigen::Vector3f(3, 2, 4));

    p1.setRelativeFrame(Eigen::Vector3f(0, 0, -0.75));
    p2.setRelativeFrame(Eigen::Vector3f(0, 0, -1.25));

    p1.setTransformParent(&joint);

    p2.setTransformParent(&joint);

    link.setTransformParent(&joint);

    std::cout << "joint world origin=" << joint.worldOrigin() << std::endl;
    std::cout << "joint relative origin=" << joint.relativeOrigin() << std::endl;
    std::cout << "joint world axis=" << joint.worldAxis() << std::endl;
    std::cout << "joint relative axis=" << joint.relativeAxis() << std::endl;

    std::cout << "link world origin=" << link.worldOrigin() << std::endl;
    std::cout << "link relative origin=" << link.relativeOrigin() << std::endl;
    std::cout << "link world axis=" << link.worldAxis() << std::endl;
    std::cout << "link relative axis=" << link.relativeAxis() << std::endl;

    std::cout << "p1 world origin=" << p1.worldOrigin() << std::endl;
    std::cout << "p1 relative origin=" << p1.relativeOrigin() << std::endl;
    std::cout << "p1 world axis=" << p1.worldAxis() << std::endl;
    std::cout << "p1 relative axis=" << p1.relativeAxis() << std::endl;

    std::cout << "p2 world origin=" << p2.worldOrigin() << std::endl;
    std::cout << "p2 relative origin=" << p2.relativeOrigin() << std::endl;
    std::cout << "p2 world axis=" << p2.worldAxis() << std::endl;
    std::cout << "p2 relative axis=" << p2.relativeAxis() << std::endl;

    joint.setRestFrame(joint.frame());
    link.setRestFrame(link.frame());
    p1.setRestFrame(p1.frame(), true);
    p2.setRestFrame(p2.frame(), true);

    Eigen::VectorXf q(1);
    q(0) = utils::radians(30.f);
    setConfiguration(joint, q);
    std::cout << "transform 1================" << std::endl;
    std::cout << "point1 pos=" << p1.getPosition() << std::endl;
    std::cout << "point2 pos=" << p2.getPosition() << std::endl;
    q(0) = utils::radians(60.f);
    setConfiguration(joint, q);
    std::cout << "transform 2================" << std::endl;
    std::cout << "point1 pos=" << p1.getPosition() << std::endl;
    std::cout << "point2 pos=" << p2.getPosition() << std::endl;
}

TEST(TransformTest, QuaternionToRpy) {
    // 示例四元数（假设已归一化）
    Eigen::Quaterniond quaternion(0.983, 0.034, 0.096, 0.146); // w, x, y, z

    // 计算欧拉角
    Eigen::Vector3d euler_angles = utils::getEulerFromQuaternion(quaternion);
    Eigen::Matrix3d gap = quaternion.toRotationMatrix() -
                          utils::getRotationFromEuler<double>(euler_angles[0], euler_angles[1], euler_angles[2]);
    EXPECT_TRUE(gap.norm() < 1e-3);
}

TEST(TransformTest, Orthonormalize) {
    // 示例四元数（假设已归一化）
    Eigen::Quaterniond quaternion(0.983, 0.034, 0.096, 0.146); // w, x, y, z

    Eigen::Matrix3d rot = quaternion.toRotationMatrix();
    Eigen::Matrix3d rot1 = utils::GramSchmidtProcess<double, 3>(rot);
    Eigen::Matrix3d rot2 = utils::Reorthonormalize<double, 3>(rot);

    EXPECT_TRUE((rot1 - rot).norm() < 1e-3);
    EXPECT_TRUE((rot2 - rot).norm() < 1e-3);
}

// ---------------------------------------------------------------------------
// Scale hierarchy tests
// ---------------------------------------------------------------------------

namespace {
bool isOrthogonal(const Eigen::Matrix3f &mat, float tol = 1e-5f) {
    return ((mat.transpose() * mat) - Eigen::Matrix3f::Identity()).norm() < tol;
}

void expectMatNear(const Eigen::Matrix4f &actual, const Eigen::Matrix4f &expected, float tol = 1e-4f) {
    for (int row = 0; row < 4; ++row)
        for (int col = 0; col < 4; ++col)
            EXPECT_NEAR(actual(row, col), expected(row, col), tol) << "at (" << row << "," << col << ")";
}

void expectVecNear(const Eigen::Vector3f &actual, const Eigen::Vector3f &expected, float tol = 1e-4f) {
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(actual(i), expected(i), tol) << "at (" << i << ")";
}
} // namespace

// Parent has non-uniform scale, child has identity rotation.
// world_axis_ of child should be non-orthogonal, relative_axis_ should stay orthogonal.
TEST(TransformScaleTest, ParentNonUniformScaleChildWorldAxisNonOrtho) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f::Zero());
    parent.setLocalScale(Eigen::Vector3f(2.f, 1.f, 1.f));

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f));
    child.setTransformParent(&parent);

    // relative_axis_ must be orthogonal
    EXPECT_TRUE(isOrthogonal(child.relativeAxis()));

    // world_axis_ = parent.world_axis_ * diag(parent_scale) * relative_axis_
    // = I * diag(2,1,1) * I = diag(2,1,1), which is NOT orthogonal
    EXPECT_FALSE(isOrthogonal(child.worldAxis()));

    // world origin: parent maps local (1,0,0) -> (2,0,0)
    expectVecNear(child.worldOrigin(), Eigen::Vector3f(2.f, 0.f, 0.f));

    // computeWorldRotation() should still be orthogonal (pure rotation chain)
    Eigen::Matrix3f pure_rot = child.computeWorldRotation();
    EXPECT_TRUE(isOrthogonal(pure_rot));
    EXPECT_TRUE(pure_rot.isApprox(Eigen::Matrix3f::Identity(), 1e-5f));
}

// Parent has non-uniform scale, child has non-trivial rotation.
// Verify Frame::getWorldTransform() == Transform::getWorldTransform().
TEST(TransformScaleTest, ParentScaleChildRotationWorldTransformConsistency) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f(1.f, 2.f, 3.f),
                            Eigen::AngleAxisf(M_PI / 4, Eigen::Vector3f::UnitZ()).toRotationMatrix());
    parent.setLocalScale(Eigen::Vector3f(2.f, 0.5f, 3.f));

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f(1.f, 1.f, 0.f),
                           Eigen::AngleAxisf(M_PI / 3, Eigen::Vector3f::UnitY()).toRotationMatrix());
    child.setLocalScale(Eigen::Vector3f(1.f, 2.f, 1.f));
    child.setTransformParent(&parent);

    // The two methods of computing world transform must agree
    Eigen::Matrix4f from_frame = child.frame().getWorldTransform();
    Eigen::Matrix4f from_chain = child.getWorldTransform();
    expectMatNear(from_frame, from_chain);

    // relative_axis_ must stay orthogonal
    EXPECT_TRUE(isOrthogonal(child.relativeAxis()));

    // world_axis_ should NOT be orthogonal (parent has non-uniform scale)
    EXPECT_FALSE(isOrthogonal(child.worldAxis()));

    // computeWorldRotation() = parent_rot * child_rot
    Eigen::Matrix3f parent_rot = Eigen::AngleAxisf(M_PI / 4, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    Eigen::Matrix3f child_rot = Eigen::AngleAxisf(M_PI / 3, Eigen::Vector3f::UnitY()).toRotationMatrix();
    Eigen::Matrix3f expected_world_rot = parent_rot * child_rot;
    Eigen::Matrix3f actual_world_rot = child.computeWorldRotation();
    EXPECT_TRUE(actual_world_rot.isApprox(expected_world_rot, 1e-5f));
}

// Roundtrip: updateKeepRelativeFrame -> updateKeepWorldFrame preserves both representations.
TEST(TransformScaleTest, RoundtripRelativeWorldWithScale) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f),
                            Eigen::AngleAxisf(M_PI / 6, Eigen::Vector3f::UnitX()).toRotationMatrix());
    parent.setLocalScale(Eigen::Vector3f(3.f, 1.f, 2.f));

    utils::Transform3f child;
    Eigen::Matrix3f child_rel_rot = Eigen::AngleAxisf(M_PI / 4, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    Eigen::Vector3f child_rel_origin(0.5f, 1.f, -0.5f);
    child.setRelativeFrame(child_rel_origin, child_rel_rot);
    child.setTransformParent(&parent);

    // Snapshot world state
    Eigen::Vector3f world_origin = child.worldOrigin();
    Eigen::Matrix3f world_axis = child.worldAxis();

    // Force updateKeepWorldFrame (by setting world frame, then recovering relative)
    child.frame().worldOrigin() = world_origin;
    child.frame().worldAxis() = world_axis;
    child.updateSelfAndSubTreeFrame(utils::FrameUpdateRule::KeepWorldFrame);

    // relative_axis_ should be recovered (orthogonal and close to original)
    EXPECT_TRUE(isOrthogonal(child.relativeAxis()));
    EXPECT_TRUE(child.relativeAxis().isApprox(child_rel_rot, 1e-4f));
    expectVecNear(child.relativeOrigin(), child_rel_origin);

    // Re-apply keepRelativeFrame and check world is recovered
    child.updateSelfAndSubTreeFrame(utils::FrameUpdateRule::KeepRelativeFrame);
    expectVecNear(child.worldOrigin(), world_origin);
    EXPECT_TRUE(child.worldAxis().isApprox(world_axis, 1e-4f));
}

// mapFromLocalToWorld / mapFromWorldToLocal roundtrip with non-uniform parent scale.
TEST(TransformScaleTest, LocalWorldMappingWithParentScale) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f(1.f, 2.f, 3.f));
    parent.setLocalScale(Eigen::Vector3f(2.f, 3.f, 0.5f));

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f),
                           Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()).toRotationMatrix());
    child.setTransformParent(&parent);

    Eigen::Vector3f local_pos(1.f, 2.f, 3.f);
    Eigen::Vector3f world_pos = child.mapFromLocalToWorldPosition(local_pos);
    Eigen::Vector3f roundtrip = child.mapFromWorldToLocalPosition(world_pos);
    expectVecNear(roundtrip, local_pos);

    Eigen::Vector3f local_vec(0.5f, -1.f, 2.f);
    Eigen::Vector3f world_vec = child.mapFromLocalToWorldVector(local_vec);
    Eigen::Vector3f roundtrip_vec = child.mapFromWorldToLocalVector(world_vec);
    expectVecNear(roundtrip_vec, local_vec);
}

// Three-level hierarchy: grandparent(scale) -> parent(rotation) -> child.
// Verify shear propagation and transform consistency.
TEST(TransformScaleTest, ThreeLevelHierarchyScaleShearPropagation) {
    utils::Transform3f grandparent;
    grandparent.setRelativeFrame(Eigen::Vector3f::Zero());
    grandparent.setLocalScale(Eigen::Vector3f(2.f, 1.f, 1.f));

    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f),
                            Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()).toRotationMatrix());
    parent.setTransformParent(&grandparent);

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f(0.f, 1.f, 0.f));
    child.setTransformParent(&parent);

    // Both relative_axis_ must stay orthogonal
    EXPECT_TRUE(isOrthogonal(parent.relativeAxis()));
    EXPECT_TRUE(isOrthogonal(child.relativeAxis()));

    // Frame::getWorldTransform == Transform::getWorldTransform at every level
    expectMatNear(grandparent.frame().getWorldTransform(), grandparent.getWorldTransform());
    expectMatNear(parent.frame().getWorldTransform(), parent.getWorldTransform());
    expectMatNear(child.frame().getWorldTransform(), child.getWorldTransform());

    // Verify child world position via manual computation:
    // grandparent world 3x3 = diag(2,1,1)
    // parent relative origin in grandparent = (1,0,0) -> world = (2,0,0)
    // parent world 3x3 = diag(2,1,1) * Rz(90) = [0 -2 0; 1 0 0; 0 0 1]
    // parent has scale (1,1,1), so child relative origin (0,1,0) in parent local:
    //   world offset = parent.world_axis * parent.scale * (0,1,0)
    //                = [0 -2 0; 1 0 0; 0 0 1] * (0,1,0) = (-2, 0, 0)
    //   child world = (2,0,0) + (-2,0,0) = (0,0,0)
    expectVecNear(parent.worldOrigin(), Eigen::Vector3f(2.f, 0.f, 0.f));
    expectVecNear(child.worldOrigin(), Eigen::Vector3f(0.f, 0.f, 0.f));

    // computeWorldRotation for child = Rz(90) * I = Rz(90)
    Eigen::Matrix3f expected_rot = Eigen::AngleAxisf(M_PI / 2, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    EXPECT_TRUE(child.computeWorldRotation().isApprox(expected_rot, 1e-5f));
}

// Uniform scale should keep world_axis_ orthogonal.
TEST(TransformScaleTest, UniformScaleWorldAxisStaysOrtho) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f),
                            Eigen::AngleAxisf(M_PI / 3, Eigen::Vector3f::UnitY()).toRotationMatrix());
    parent.setLocalScale(Eigen::Vector3f(2.f, 2.f, 2.f));

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f),
                           Eigen::AngleAxisf(M_PI / 6, Eigen::Vector3f::UnitX()).toRotationMatrix());
    child.setTransformParent(&parent);

    // Uniform parent scale -> world_axis_ columns all scaled by 2, still mutually orthogonal
    // (orthogonal up to uniform scaling; check via normalizing)
    Eigen::Matrix3f normalized = child.worldAxis();
    for (int i = 0; i < 3; ++i)
        normalized.col(i).normalize();
    EXPECT_TRUE(isOrthogonal(normalized));

    EXPECT_TRUE(isOrthogonal(child.relativeAxis()));

    // Frame and chain transforms must agree
    expectMatNear(child.frame().getWorldTransform(), child.getWorldTransform());
}

// Translate child after parent has non-uniform scale: position updates correctly.
TEST(TransformScaleTest, TranslateChildAfterParentScale) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f::Zero());
    parent.setLocalScale(Eigen::Vector3f(2.f, 1.f, 1.f));

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f::Zero());
    child.setTransformParent(&parent);

    // Translate child in world frame by (1,0,0)
    child.translateInRefFrame(Eigen::Vector3f(1.f, 0.f, 0.f));
    expectVecNear(child.worldOrigin(), Eigen::Vector3f(1.f, 0.f, 0.f));

    // Relative origin should account for parent scale:
    // parent.mapFromWorldToLocalPosition((1,0,0)) = (1,0,0)/scale = (0.5, 0, 0)
    expectVecNear(child.relativeOrigin(), Eigen::Vector3f(0.5f, 0.f, 0.f));

    // Transform consistency
    expectMatNear(child.frame().getWorldTransform(), child.getWorldTransform());
}

// setLocalScale on child, verify getWorldTransform consistency.
TEST(TransformScaleTest, ChildSelfScaleTransformConsistency) {
    utils::Transform3f parent;
    parent.setRelativeFrame(Eigen::Vector3f(1.f, 0.f, 0.f),
                            Eigen::AngleAxisf(M_PI / 4, Eigen::Vector3f::UnitZ()).toRotationMatrix());
    parent.setLocalScale(Eigen::Vector3f(2.f, 1.f, 3.f));

    utils::Transform3f child;
    child.setRelativeFrame(Eigen::Vector3f(0.5f, 0.5f, 0.f),
                           Eigen::AngleAxisf(M_PI / 6, Eigen::Vector3f::UnitX()).toRotationMatrix());
    child.setTransformParent(&parent);
    child.setLocalScale(Eigen::Vector3f(1.f, 4.f, 0.5f));

    expectMatNear(child.frame().getWorldTransform(), child.getWorldTransform());
    EXPECT_TRUE(isOrthogonal(child.relativeAxis()));

    // Verify a point transforms consistently through both paths
    Eigen::Vector3f local_pt(1.f, 2.f, 3.f);
    Eigen::Vector4f local_pt4(1.f, 2.f, 3.f, 1.f);
    Eigen::Vector3f via_map = child.mapFromLocalToWorldPosition(local_pt);
    Eigen::Vector3f via_mat = (child.getWorldTransform() * local_pt4).head<3>();
    expectVecNear(via_map, via_mat);
}

// Rotating a node with non-uniform self-scale must not distort the rotation angle.
TEST(TransformScaleTest, RotateSelfWithNonUniformScale) {
    utils::Transform3f node;
    node.setRelativeFrame(Eigen::Vector3f::Zero());
    node.setLocalScale(Eigen::Vector3f(2.f, 1.f, 1.f));

    Eigen::Matrix3f rot45 = Eigen::AngleAxisf(M_PI / 4, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    node.rotate(rot45);

    // relative_axis_ should be Rz(45°)
    EXPECT_TRUE(isOrthogonal(node.relativeAxis()));
    EXPECT_TRUE(node.relativeAxis().isApprox(rot45, 1e-4f)) << "Expected Rz(45°):\n"
                                                            << rot45 << "\nActual:\n"
                                                            << node.relativeAxis();

    // Frame and chain transforms should still be consistent
    expectMatNear(node.frame().getWorldTransform(), node.getWorldTransform());
}
