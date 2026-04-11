#include "ik.h"

#include <algorithm>
#include <cmath>

namespace vernon {

namespace {

inline float clampf(float x, float lo, float hi) { return std::max(lo, std::min(hi, x)); }

inline Eigen::Vector3f safeNormalize(const Eigen::Vector3f &v, float epsilon, bool *ok = nullptr) {
    float n = v.norm();
    if (n < epsilon) {
        if (ok) {
            *ok = false;
        }
        return Eigen::Vector3f::UnitY();
    }
    if (ok) {
        *ok = true;
    }
    return v / n;
}

/// Rotate `joint` so that direction `from_world` (unit) moves toward `to_world` (unit), both
/// expressed as vectors from `joint`'s pivot in world space.
void rotateJointToward(utils::Transform3f *joint, const Eigen::Vector3f &from_world, const Eigen::Vector3f &to_world,
                       float epsilon) {
    if (!joint) {
        return;
    }
    Eigen::Vector3f from_l = joint->mapFromWorldToLocalVector(from_world);
    Eigen::Vector3f to_l = joint->mapFromWorldToLocalVector(to_world);
    bool ok_a = false, ok_b = false;
    from_l = safeNormalize(from_l, epsilon, &ok_a);
    to_l = safeNormalize(to_l, epsilon, &ok_b);
    if (!ok_a || !ok_b) {
        return;
    }
    Eigen::Quaternionf q;
    q.setFromTwoVectors(from_l, to_l);
    if (!q.coeffs().allFinite()) {
        return;
    }
    Eigen::Matrix3f R_new = q.toRotationMatrix() * joint->relativeAxis();
    joint->setRelativeFrame(joint->relativeOrigin(), R_new);
}

} // namespace

bool solveTwoBoneIK(utils::Transform3f *joint_root, utils::Transform3f *joint_mid, utils::Transform3f *joint_tip,
                    const Eigen::Vector3f &target_world, const Eigen::Vector3f &pole_world, int passes, float epsilon) {
    if (!joint_root || !joint_mid || !joint_tip) {
        return false;
    }

    for (int p = 0; p < std::max(1, passes); ++p) {
        Eigen::Vector3f p0 = joint_root->worldOrigin();
        Eigen::Vector3f p1 = joint_mid->worldOrigin();
        Eigen::Vector3f p2 = joint_tip->worldOrigin();

        Eigen::Vector3f v_upper = p1 - p0;
        Eigen::Vector3f v_lower = p2 - p1;
        float L1 = v_upper.norm();
        float L2 = v_lower.norm();
        if (L1 < epsilon || L2 < epsilon) {
            return false;
        }

        Eigen::Vector3f to_target = target_world - p0;
        float d = to_target.norm();
        float d_min = std::fabs(L1 - L2) + epsilon;
        float d_max = L1 + L2 - epsilon;
        if (d_min >= d_max) {
            return false;
        }
        float d_clamped = clampf(d, d_min, d_max);
        Eigen::Vector3f u = safeNormalize(to_target, epsilon);
        Eigen::Vector3f t = p0 + u * d_clamped;

        // Interior angle at root between u (toward target) and upper bone in the triangle.
        float cos_a = clampf((L1 * L1 + d_clamped * d_clamped - L2 * L2) / (2.f * L1 * d_clamped), -1.f, 1.f);
        float theta0 = std::acos(cos_a);

        // Plane normal: target direction × (pole - root), fallback to world up.
        Eigen::Vector3f n = (t - p0).cross(pole_world - p0);
        if (n.norm() < epsilon) {
            n = (t - p0).cross(Eigen::Vector3f(0.f, 1.f, 0.f));
        }
        if (n.norm() < epsilon) {
            n = (t - p0).cross(Eigen::Vector3f(1.f, 0.f, 0.f));
        }
        n = safeNormalize(n, epsilon);

        Eigen::Vector3f fwd = u;
        Eigen::Vector3f side = n.cross(fwd);
        side = safeNormalize(side, epsilon);

        // Preserve bend side relative to current knee.
        Eigen::Vector3f old_upper = safeNormalize(v_upper, epsilon);
        float bend_sign = (fwd.cross(old_upper).dot(n) >= 0.f) ? 1.f : -1.f;
        Eigen::Vector3f upper_dir = (std::cos(theta0) * fwd + bend_sign * std::sin(theta0) * side).normalized();
        Eigen::Vector3f new_knee = p0 + upper_dir * L1;

        rotateJointToward(joint_root, old_upper, upper_dir, epsilon);

        // Refresh mid position after hip move, then align lower bone toward target.
        p1 = joint_mid->worldOrigin();
        Eigen::Vector3f lower_from = safeNormalize(joint_tip->worldOrigin() - p1, epsilon);
        Eigen::Vector3f lower_to = safeNormalize(t - p1, epsilon);
        rotateJointToward(joint_mid, lower_from, lower_to, epsilon);
    }

    return true;
}

bool solveCcdIK(const std::vector<utils::Transform3f *> &chain_root_to_tip, const Eigen::Vector3f &target_world,
                int max_iterations, float position_tolerance, float epsilon) {
    if (chain_root_to_tip.size() < 2) {
        return false;
    }
    utils::Transform3f *tip = chain_root_to_tip.back();
    if (!tip) {
        return false;
    }

    for (int it = 0; it < std::max(1, max_iterations); ++it) {
        for (int i = static_cast<int>(chain_root_to_tip.size()) - 2; i >= 0; --i) {
            utils::Transform3f *joint = chain_root_to_tip[i];
            if (!joint) {
                continue;
            }
            Eigen::Vector3f pivot = joint->worldOrigin();
            Eigen::Vector3f eff = tip->worldOrigin();
            Eigen::Vector3f v_from = eff - pivot;
            Eigen::Vector3f v_to = target_world - pivot;
            if (v_from.norm() < epsilon || v_to.norm() < epsilon) {
                continue;
            }
            v_from.normalize();
            v_to.normalize();
            rotateJointToward(joint, v_from, v_to, epsilon);
        }
        if ((tip->worldOrigin() - target_world).norm() <= position_tolerance) {
            return true;
        }
    }
    return (tip->worldOrigin() - target_world).norm() <= position_tolerance;
}

} // namespace vernon
