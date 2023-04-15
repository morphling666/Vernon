#ifndef TYPES_H
#define TYPES_H

#include "editor/component/basic_component.h"
#include "reflection/reflection.h"
#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <memory>

namespace Vernon {

enum VernonResult { VERNON_SUCCESS, VERNON_ERROR };

#define TO_STRING(name) #name

template <typename T> struct reflection::TypeInfo<Eigen::Vector<T, 2>> : reflection::TypeInfoBase<Eigen::Vector<T, 2>> {
    static constexpr std::string_view name = "Eigen::Vector2";
    static constexpr reflection::PropertyList attr{};
    static constexpr reflection::FieldList fields = {
        reflection::Field{"x", static_cast<T &(Eigen::Vector<T, 3>::*)()>(&Eigen::Vector<T, 3>::x), attr},
        reflection::Field{"y", static_cast<T &(Eigen::Vector<T, 3>::*)()>(&Eigen::Vector<T, 3>::y), attr},
    };
};

template <typename T> struct reflection::TypeInfo<Eigen::Vector<T, 3>> : reflection::TypeInfoBase<Eigen::Vector<T, 3>> {
    static constexpr std::string_view name = "Eigen::Vector3";
    static constexpr reflection::PropertyList attr{};
    static constexpr reflection::FieldList fields = {
        reflection::Field{"x", static_cast<T &(Eigen::Vector<T, 3>::*)()>(&Eigen::Vector<T, 3>::x), attr},
        reflection::Field{"y", static_cast<T &(Eigen::Vector<T, 3>::*)()>(&Eigen::Vector<T, 3>::y), attr},
        reflection::Field{"z", static_cast<T &(Eigen::Vector<T, 3>::*)()>(&Eigen::Vector<T, 3>::z), attr},
    };
};

template <typename T> struct reflection::TypeInfo<Eigen::Vector<T, 4>> : reflection::TypeInfoBase<Eigen::Vector<T, 4>> {
    static constexpr std::string_view name = "Eigen::Vector4";
    static constexpr reflection::PropertyList attr{};
    static constexpr reflection::FieldList fields = {
        reflection::Field{"x", static_cast<T &(Eigen::Vector<T, 4>::*)()>(&Eigen::Vector<T, 4>::x), attr},
        reflection::Field{"y", static_cast<T &(Eigen::Vector<T, 4>::*)()>(&Eigen::Vector<T, 4>::y), attr},
        reflection::Field{"z", static_cast<T &(Eigen::Vector<T, 4>::*)()>(&Eigen::Vector<T, 4>::z), attr},
        reflection::Field{"w", static_cast<T &(Eigen::Vector<T, 4>::*)()>(&Eigen::Vector<T, 4>::w), attr},
    };
};

template <typename T>
struct reflection::TypeInfo<Eigen::Quaternion<T>> : reflection::TypeInfoBase<Eigen::Quaternion<T>> {
    static constexpr std::string_view name = "Eigen::Quaternion";
    static constexpr reflection::PropertyList attr{};
    static constexpr reflection::FieldList fields = {
        reflection::Field{"x", static_cast<T &(Eigen::Quaternion<T>::*)()>(&Eigen::Quaternion<T>::x), attr},
        reflection::Field{"y", static_cast<T &(Eigen::Quaternion<T>::*)()>(&Eigen::Quaternion<T>::y), attr},
        reflection::Field{"z", static_cast<T &(Eigen::Quaternion<T>::*)()>(&Eigen::Quaternion<T>::z), attr},
        reflection::Field{"w", static_cast<T &(Eigen::Quaternion<T>::*)()>(&Eigen::Quaternion<T>::w), attr},
    };
};

template <> struct reflection::TypeInfo<std::string> : reflection::TypeInfoBase<std::string> {
    static constexpr std::string_view name = "std::string";
    static constexpr reflection::PropertyList attr{};
    static constexpr reflection::FieldList fields = {
        reflection::Field{"data", static_cast<char *(std::string::*)()>(&std::string::data), attr},
    };
};

#ifdef USE_DOUBLE
using VernonMatrix2 = Eigen::Matrix2d;
using VernonMatrix3 = Eigen::Matrix3d;
using VernonMatrix4 = Eigen::Matrix4d;
using VernonMatrixX = Eigen::MatrixXd;

using VernonVector2 = Eigen::Vector2d;
using VernonVector3 = Eigen::Vector3d;
using VernonVector4 = Eigen::Vector4d;
using VernonVectorX = Eigen::VectorXd;

using VernonQuaternion = Eigen::Quaterniond;
#else

using VernonMatrix2 = Eigen::Matrix2f;
using VernonMatrix3 = Eigen::Matrix3f;
using VernonMatrix4 = Eigen::Matrix4f;
using VernonMatrixX = Eigen::MatrixXf;

using VernonVector2 = Eigen::Vector2f;
using VernonVector3 = Eigen::Vector3f;
using VernonVector4 = Eigen::Vector4f;
using VernonVectorX = Eigen::VectorXf;

using VernonQuaternion = Eigen::Quaternionf;

#endif

} // namespace Vernon

#endif
