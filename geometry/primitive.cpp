#include "primitive.h"

namespace Vernon {

void Primitive::primitiveTranslate(const Eigen::Vector3f &offset) { transform.translate(offset); }

void Primitive::primitiveScale(const Eigen::Vector3f &sc) { transform.scale(sc); }

void Primitive::primitiveRotate(float angle, const Eigen::Vector3f &axis) { transform.rotate(angle, axis); }

void Primitive::primitiveTransform(const Eigen::Matrix4f &trans) {
    // Eigen::Vector3f translate_vec(trans(0, 3), trans(1, 3), trans(2, 3));
    // Eigen::Vector3f scale_vec;
    // Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    // for (int i = 0; i < 3; ++i) {
    //     for (int j = 0; j < 3; ++j) {
    //         rotation(i, j) = trans(i, j);
    //     }
    // }
    // for (int i = 0; i < 3; ++i) {
    //     scale_vec(i) = std::sqrt(rotation(0, i) * rotation(0, i) + rotation(1, i) * rotation(1, i) +
    //                              rotation(2, i) * rotation(2, i));
    // }
    // for (int i = 0; i < 3; ++i) {
    //     for (int j = 0; j < 3; ++j) {
    //         rotation(i, j) = rotation(i, j) / scale_vec(j);
    //     }
    // }
    // transform.scale(scale_vec);
    // transform.rotate(rotation);
    // transform.translate(translate_vec);
    transform.transform(trans);
}

} // namespace Vernon
