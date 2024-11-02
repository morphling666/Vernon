#include <eigen3/Eigen/Eigen>
#include <gtest/gtest.h>
#include <iostream>
#include <map>
#include <unordered_map>
#include <unsupported/Eigen/AutoDiff>
using namespace std;
using namespace Eigen;

bool containOrigin(std::unordered_map<int, Eigen::Vector3f> &V) {
    int size = V.size();
    Eigen::MatrixXf A(4, size);
    Eigen::VectorXf b(4);
    b << 1, 0, 0, 0;
    int i = 0;
    for (auto it = V.begin(); it != V.end(); ++it, ++i) {
        A(0, i) = 1;
        A.block(1, i, 3, 1) = it->second;
    }
    std::cout << "A=" << A << std::endl;
    Eigen::JacobiSVD<Eigen::MatrixXf> jaco = A.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::VectorXf lambda = jaco.solve(b);
    if (jaco.rank() == std::min(A.rows(), A.cols())) {
        Eigen::VectorXf error = A * lambda - b;
        std::cout << "lambda=" << lambda << std::endl;
        std::cout << "error=" << error << std::endl;
        for (int i = 0; i < size; ++i) {
            if (lambda(i) < -1e-6 || std::abs(error(i)) > 1e-6)
                return false;
        }
        return true;
    }
    return false;
}

TEST(EigenTest, EigenExamples) {
    Eigen::Vector3f e1(1.0, 0.0, 0.0);
    Vector3f e2(0.0, 1.0, 0.0);
    Vector3f normal(0.0, 0.0, 1.0);

    Vector3f dir(0.6, 0.7, 0.5);
    Vector3f target_normal = dir.normalized();
    float cos_theta = target_normal.dot(normal) / (normal.norm() * target_normal.norm());
    float sin_theta = sqrt(1.0 - cos_theta * cos_theta);
    Vector3f axis = normal.cross(target_normal).normalized();
    Vector3f e1_rot = e1 * cos_theta + axis.cross(e1) * sin_theta + axis.dot(e1) * axis * (1.0 - cos_theta);
    e1_rot.normalize();
    cout << e1_rot.norm() << endl;
    cout << e1_rot.dot(e1) << " " << normal.dot(target_normal) << endl;
    cout << e1_rot.dot(target_normal) << endl;

    Vector2f vec2d = dir.head<2>();
    cout << vec2d << endl;
    Eigen::Vector<float, 6> m;
    Eigen::Vector<float, 6> f;
    for (int i = 0; i < 6; ++i) {
        m(i) = i;
        f(i) = 6 - i;
    }
    Eigen::MatrixXf Si(6, 1);
    Eigen::VectorXf qdd(6);
    qdd.setOnes();
    Si.setOnes();
    Eigen::Vector<float, 6> res = Si * qdd.block(0, 0, 1, 1);
    cout << "6x1 x 1 x 1" << endl;
    cout << res << endl;
    std::vector<int> a{1, 2, 3, 4, 5, 6};
    std::swap(a[1], a[2]);
    for (auto &v : a) {
        std::cout << "v=" << v << std::endl;
    }
    std::unordered_map<int, Eigen::Vector3f> V;
    V[0] = Eigen::Vector3f(0.5, -0.5, -1);
    V[1] = Eigen::Vector3f(0, 1, -1);
    V[2] = Eigen::Vector3f(-0.5, -0.5, -1);
    V[3] = Eigen::Vector3f(0, 0, -0.1);

    EXPECT_FALSE(containOrigin(V));
}

TEST(EigenTest, AutoDiffExample) {
    // Initialize AutoDiffScalar for x and y
    typedef Eigen::Matrix<double, Eigen::Dynamic, 1> DerivativesType;

    const int num_vars = 2;

    // Initialize x and y with values and derivative vectors
    DerivativesType dx(num_vars);
    DerivativesType dy(num_vars);

    // Set derivative of x in the context of (x, y)
    dx << 1.0, 0.0; // Partial derivative dx/dx = 1, dx/dy = 0
    dy << 0.0, 1.0; // Partial derivative dy/dx = 0, dy/dy = 1

    Eigen::AutoDiffScalar<DerivativesType> x(2.0, dx);
    Eigen::AutoDiffScalar<DerivativesType> y(1.0, dy);

    // Compute the function f(x, y) = x^2 + xy + y^2
    auto f_xy = x * x + x * y + y * y;

    double function_value = f_xy.value();

    // Get derivatives
    DerivativesType derivative_values = f_xy.derivatives();
    // Output results
    std::cout << "Function value: " << function_value << std::endl;
    std::cout << "Derivative value dx: " << derivative_values(0) << std::endl;
    std::cout << "Derivative value dy: " << derivative_values(1) << std::endl;
    int DoF = 4;
    // Eigen::MatrixXd M(DoF - 1, DoF - 1);
    Eigen::MatrixX<Eigen::AutoDiffScalar<DerivativesType>> M(DoF - 1, DoF - 1);
    Eigen::VectorX<Eigen::AutoDiffScalar<DerivativesType>> q(DoF);
    for (int i = 0; i < DoF; ++i) {
        q(i).value() = i;
        q(i).derivatives().resize(DoF);
        q(i).derivatives().setZero();
        q(i).derivatives()(i) = 1.0;
    }
    Eigen::Vector3d axis(0, 1, 0);
    M = Eigen::AngleAxis<Eigen::AutoDiffScalar<DerivativesType>>(q(1), axis).toRotationMatrix().transpose();
    Eigen::VectorX<Eigen::AutoDiffScalar<DerivativesType>> f = M * q.segment(0, DoF - 1);
    for (int i = 0; i < DoF - 1; ++i) {
        auto der = f(i).derivatives();
        std::cout << "Matrix Function value: " << f(i).value() << std::endl;
        std::cout << "Matrix Derivative value: " << der << std::endl;
    }
}

#include "utils/rec_base.hpp"

class A {
public:
    A(int a) : v(a) {}
    A(const A &a) : v(a.v) { std::cout << "copy" << std::endl; }
    A(A &&a) : v(a.v) { std::cout << "move" << std::endl; }
    A &operator=(const A &a) {
        std::cout << "assign copy" << std::endl;
        v = a.v;
        return *this;
    }
    A &operator=(A &&a) {
        std::cout << "assign move" << std::endl;
        v = a.v;
        return *this;
    }
    const int &value() const { return v; }
    int &value() { return v; }

protected:
    int v;
};

class B {
public:
    B(int val) : a(val) {}
    Vernon::Result<const A &, std::string> value() const { return Vernon::Ok<const A &>(a); }
    Vernon::Result<A &, std::string> value() { return Vernon::Ok<A &>(a); }
    void print() const { std::cout << "a=" << a.value() << std::endl; }

protected:
    A a;
};

TEST(EigenRefTest, RefBlock) {
    // Eigen::Ref<Eigen::Vector3f> data;
    Vernon::Utils::TypeSet<A, int, float> set;
    set.emplace<A>(1);
    set.emplace<float>(3.0);
    std::cout << "get A: " << set.get<A>()->value() << std::endl;
    std::cout << "get float: " << set.get<float>() << std::endl;
    set.erase<float>();
    std::cout << "get A: " << set.get<A>()->value() << std::endl;
    Vernon::Utils::TypeContainer<A, int, float> container;
    auto id1 = container.insert<A>(2);
    auto id2 = container.insert<int>(1);
    auto id3 = container.insert<float>(3.0);
    auto id4 = container.insert<A>(4);
    for (auto &v : container) {
        if (std::holds_alternative<A>(v)) {
            std::cout << "get A: " << std::get<A>(v).value() << std::endl;
        } else if (std::holds_alternative<int>(v)) {
            std::cout << "get int: " << std::get<int>(v) << std::endl;
        } else if (std::holds_alternative<float>(v)) {
            std::cout << "get float: " << std::get<float>(v) << std::endl;
        }
    }
    // std::cout << "get A: " << std::get<A>(*it4).value() << std::endl;
    container.erase(id1);
    container.erase(container.begin());
    for (auto &v : container) {
        if (std::holds_alternative<A>(v)) {
            std::cout << "get A: " << std::get<A>(v).value() << std::endl;
        } else if (std::holds_alternative<int>(v)) {
            std::cout << "get int: " << std::get<int>(v) << std::endl;
        } else if (std::holds_alternative<float>(v)) {
            std::cout << "get float: " << std::get<float>(v) << std::endl;
        }
    }
    A a(10);
    Vernon::Ok<A &> ok(a);
    std::cout << "a=" << ok.value().value() << std::endl;
    ok.value().value() = 5;
    std::cout << "a=" << a.value() << std::endl;
    B b(4);
    b.value().unwrap().value() = 7;
    b.print();
    Vernon::Ok<A> ok1(std::move(a));
    std::cout << "a=" << ok1.value().value() << std::endl;

    // map test
    std::vector<float> v_data1{2.0, 3.0, 1.5, 13.0};
    std::vector<float> v_data2{4.0, 4.0, 4.5, 10.0};
    Eigen::Map<Eigen::Vector3f> ref_vertex(v_data1.data());
    std::cout << "v_data1=" << ref_vertex << std::endl;
    ref_vertex = Eigen::Map<Eigen::Vector3f>(v_data2.data());
    std::cout << "v_data2=" << ref_vertex << std::endl;
    ref_vertex = Eigen::Vector3f(1, 0, 0);
    std::cout << "v_data3=" << ref_vertex << std::endl;
    for (int i = 0; i < v_data2.size(); ++i) {
        std::cout << "v=" << v_data2[i] << std::endl;
    }
}
