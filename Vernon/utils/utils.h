#ifndef UTILS_H
#define UTILS_H

#include <Eigen/Eigen>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <random>
#include <unordered_set>
namespace vernon {
namespace utils {
/// \brief get the pesedu inverse matrix
/// \param A: m x n dimesion matrix
/// \return pesedu inverse matrix of A
Eigen::MatrixXf pinv(Eigen::MatrixXf &A);

/// \brief solve AX = b
/// \param A: already know m x n dimesion matrix
/// \param X: to be determined
/// \param b: result matrix
void LinearEquationSolver(Eigen::MatrixXf &A, Eigen::MatrixXf &X, Eigen::MatrixXf &b);

/// \brief dowmsamoling helper function
/// \param data: full data to be down sampled
/// \param freq: tsampling frequency
template <typename T> void downSampling(std::vector<T> &data, float freq) {
    assert(freq > 0);
    std::vector<T> tmp;
    int data_size = data.size();
    int stride = std::max(1, static_cast<int>(data_size * freq));
    for (int i = 0; i < data_size; i += stride) {
        tmp.emplace_back(data[i]);
    }
    data = tmp;
}

/// \brief lerp
/// \param a: left value
/// \param b: right value
/// \param t: factor in [0, 1]
/// \return result of (1 - t) * a + t * b
template <typename T> T lerp(T a, T b, T t) { return a + t * (b - a); }

/// \brief helper function to get epsilon with different type
template <typename T> constexpr T epsilon() {
    if constexpr (std::is_same_v<T, float>) {
        // f32 type we often use 1e-5~1e-6
        return static_cast<T>(1e-6);
    } else if constexpr (std::is_same_v<T, double>) {
        // f64 type we often use 1e-10~1e-12
        return static_cast<T>(1e-10);
    }
    return static_cast<T>(0);
}

/// \brief sign function, if x == 0, equal 0, if x > 0, equal 1, if x < 0, equal -1.
/// \param x: input
/// \return result of sign on x
template <typename T> T sign(T x, T epi = epsilon<T>()) {
    if (std::abs(x) <= epi) {
        return T(0);
    }
    return (x > epi) ? T(1) : T(-1);
}

/// \brief check if x is equal to constant within tolerance
template <typename T> bool isConstant(T x, T constant, T tol = epsilon<T>()) {
    return (x >= constant - tol && x <= constant + tol);
}

/// \brief check if x is equal to zero within tolerance
template <typename T> bool isZero(T x, T tol = epsilon<T>()) { return isConstant<T>(x, 0, tol); }

/// \brief get random value from a normal dsitribution
template <typename T> Eigen::MatrixX<T> randn(int m, int n = 1) {
    // Mersenne Twister
    std::random_device rd;
    std::mt19937 gen(rd());

    // normal distribution (\mu = 0，\delta = 1)
    std::normal_distribution<T> dist(0.0, 1.0);

    Eigen::MatrixX<T> result(m, n);
    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < n; ++j) {
            result(i, j) = (dist(gen));
        }
    }

    return result;
}

/// \brief get the vector rotated along axis with theta in right-hand coord
/// \param vec: origin vector
/// \param axis: axis vector
/// \param sin_tehta: sin value of rotate theta
/// \param cos_theta: cos value of rotate theta
/// \return result vector after rotation
Eigen::Vector3f rotateWithAxis(const Eigen::Vector3f &vec, const Eigen::Vector3f &axis, float sin_theta,
                               float cos_theta);

/// \brief get the vector projection to the plane with normal
/// \param normal: plane normal
/// \param dir: vector dir
/// \return vector projection on plane
Eigen::Vector3f projection(const Eigen::Vector3f &normal, const Eigen::Vector3f &dir);

/// \brief get the area of triangle
/// \param v1: vertex1 of triangle
/// \param v2: vertex2 of triangle
/// \param v3: vertex3 of triangle
/// \return area of triangle enclosed by three vertices
template <int Dynamic>
float triangleArea(Eigen::Matrix<float, Dynamic, 1> &v1, Eigen::Matrix<float, Dynamic, 1> &v2,
                   Eigen::Matrix<float, Dynamic, 1> &v3) {
    return ((v2 - v1).cross(v3 - v1)).norm() / 2.0;
}

void dumpPixelToFile(const std::string &filename, int width, int height, void *pixels);

int firstMissingPositive(std::vector<int> &nums);

int firstMissingNonNegative(std::unordered_set<int> &nums);

template <typename T>
float pointDistanceToLineSegment(const Eigen::Vector3<T> &v, const Eigen::Vector3<T> &a, const Eigen::Vector3<T> &b) {
    Eigen::Vector3<T> ab = b - a;
    Eigen::Vector3<T> av = v - a;
    T sin_theta = ab.normalized().cross(av.normalized()).norm();
    return sin_theta * av.norm();
}

bool lineSegmentIntersect2D(double x1, double y1, double x2, double y2, double x3, double y3, double x4, double y4,
                            double *x, double *y);

bool lineSegmentIntersectWithTriangle2D(const Eigen::Vector2f &x1, const Eigen::Vector2f &x2, const Eigen::Vector2f &x3,
                                        const Eigen::Vector2f &p1, const Eigen::Vector2f &p2);

template <typename T, typename GetValue>
void radixSort(std::vector<T> &numbers, uint32_t total_bits, uint32_t bits_per_pass, GetValue func) {
    uint32_t size = numbers.size();
    std::vector<T> tmp_morton(size);
    uint32_t total_pass = total_bits / bits_per_pass;
    uint32_t bucket_size = 1 << bits_per_pass;
    for (uint32_t pass = 0; pass < total_pass; ++pass) {
        uint32_t shift = pass * bits_per_pass;
        uint32_t mask = bucket_size - 1;
        std::vector<T> &in_morton = (pass & 1) ? tmp_morton : numbers;
        std::vector<T> &out_morton = (pass & 1) ? numbers : tmp_morton;
        std::vector<std::vector<T>> bucket(bucket_size, std::vector<T>());
        for (int i = 0; i < (int)size; ++i) {
            bucket[(func(in_morton.begin() + i) >> shift) & mask].emplace_back(in_morton[i]);
        }
        int index = 0;
        for (auto &b : bucket) {
            for (auto &m : b) {
                out_morton[index++] = m;
            }
        }
    }
    if (total_pass & 1)
        std::swap(numbers, tmp_morton);
}

template <typename T> void radixSort(std::vector<T> &numbers, uint32_t total_bits, uint32_t bits_per_pass) {
    radixSort(numbers, total_bits, bits_per_pass, [](auto it) { return *it; });
}

std::vector<int> canonPermutation(std::vector<int> v);

template <typename T> Eigen::Matrix3<T> euclideanCross(const Eigen::Vector3<T> &r) {
    Eigen::Matrix3<T> res;
    res << 0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0;
    return res;
}

/// \brief given A is [l,p], B is [m, n], kron(A, B) is [..., a_{ij}*B, ...] which is a [lm, pn] size matrix
template <typename DerivedA, typename DerivedB>
std::conditional_t<DerivedA::RowsAtCompileTime == -1 || DerivedA::ColsAtCompileTime == -1 ||
                       DerivedB::RowsAtCompileTime == -1 || DerivedB::ColsAtCompileTime == -1,
                   Eigen::Matrix<typename DerivedA::Scalar, Eigen::Dynamic, Eigen::Dynamic>,
                   Eigen::Matrix<typename DerivedA::Scalar, DerivedA::RowsAtCompileTime * DerivedB::RowsAtCompileTime,
                                 DerivedA::ColsAtCompileTime * DerivedB::ColsAtCompileTime>>
kroneckerProduct(const Eigen::MatrixBase<DerivedA> &A, const Eigen::MatrixBase<DerivedB> &B) {
    std::conditional_t<
        DerivedA::RowsAtCompileTime == -1 || DerivedA::ColsAtCompileTime == -1 || DerivedB::RowsAtCompileTime == -1 ||
            DerivedB::ColsAtCompileTime == -1,
        Eigen::Matrix<typename DerivedA::Scalar, Eigen::Dynamic, Eigen::Dynamic>,
        Eigen::Matrix<typename DerivedA::Scalar, DerivedA::RowsAtCompileTime * DerivedB::RowsAtCompileTime,
                      DerivedA::ColsAtCompileTime * DerivedB::ColsAtCompileTime>>
        C = Eigen::MatrixX<typename DerivedA::Scalar>::Zero(A.rows() * B.rows(), A.cols() * B.cols());

    for (int i = 0; i < A.rows(); ++i) {
        for (int j = 0; j < A.cols(); ++j) {
            C.block(i * B.rows(), j * B.cols(), B.rows(), B.cols()) = A(i, j) * B;
        }
    }
    return C;
}

/// \brief vectorize
/// 'vec trick': vec(ABC) = kron(C^T, A) vec(B)
///              vec(AB) = kron(B^T, I) vec(A) = kron(I, A) vec(B)
/// \note: useful if you want to diff a matrix, dA/dx = d(vec(A))/dx
/// f(x + delta_x) = f(x) + df/dx delta_x + 0.5 kron(delta_x^T,I) d(vec(df/dx))/dx (delta_x)
/// d(A^T B)/dx = kron(B^T, I) T dA/dx, T is commutator matrix
///  T vec(A) = vec(A^T)
template <typename Derived>
std::conditional_t<Derived::RowsAtCompileTime == -1 || Derived::ColsAtCompileTime == -1,
                   Eigen::Vector<typename Derived::Scalar, Eigen::Dynamic>,
                   Eigen::Vector<typename Derived::Scalar, Derived::RowsAtCompileTime * Derived::ColsAtCompileTime>>
vectorization(const Eigen::MatrixBase<Derived> &A) {
    std::conditional_t<Derived::RowsAtCompileTime == -1 || Derived::ColsAtCompileTime == -1,
                       Eigen::Vector<typename Derived::Scalar, Eigen::Dynamic>,
                       Eigen::Vector<typename Derived::Scalar, Derived::RowsAtCompileTime * Derived::ColsAtCompileTime>>
        vec_A = Eigen::VectorX<typename Derived::Scalar>::Zero(A.rows() * A.cols());

    for (int i = 0; i < A.cols(); ++i) {
        vec_A.segment(i * A.rows(), A.rows()) = A.col(i);
    }
    return vec_A;
}

template <typename InputIt> auto subsets(InputIt first, InputIt last, bool include_empty = true) {
    using T = typename std::iterator_traits<InputIt>::value_type;

    // Copy input to a vector (we need contiguous indexing for bitmask)
    std::vector<T> items(first, last);
    size_t n = items.size();
    size_t total = 1ULL << n;

    std::vector<std::unordered_set<T>> result;
    result.reserve(total);

    for (size_t mask = 0; mask < total; ++mask) {

        if (!include_empty && mask == 0) {
            continue;
        }

        std::unordered_set<T> subset;
        subset.reserve(n);

        for (size_t i = 0; i < n; ++i) {
            if (mask & (1ULL << i)) {
                subset.insert(items[i]);
            }
        }

        result.push_back(std::move(subset));
    }

    return result;
}

template <typename T>
std::unordered_set<T> setSubtract(const std::unordered_set<T> &a, const std::unordered_set<T> &b) {
    std::unordered_set<T> res = a;
    for (auto iter = b.begin(); iter != b.end(); ++iter) {
        if (res.find(*iter) != res.end()) {
            res.erase(*iter);
        }
    }
    return res;
}

} // namespace utils
} // namespace vernon

#endif
