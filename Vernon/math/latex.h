#include "symbolic/symbolic.h"

#include <fstream>

namespace Vernon {
namespace Symbolic {

class Latex {
public:
    Latex(const std::string &filename);
    std::ofstream &operator<<(const Expression &e);
    std::ofstream &operator<<(const Eigen::MatrixXe &me);
    std::ofstream &operator<<(const Eigen::MatrixXs &ms);
    template <typename T, int Rows, int Cols> std::ofstream &operator<<(const Eigen::Matrix<T, Rows, Cols> &me) {
        stream << "\\begin{bmatrix}";
        for (int i = 0; i < me.rows(); ++i) {
            for (int j = 0; j < me.cols(); ++j) {
                stream << " " << me(i, j);
                if (j < me.cols() - 1) {
                    stream << " &";
                }
            }
            if (i < me.rows() - 1) {
                stream << " \\\\";
            }
        }
        stream << " \\end{bmatrix}";
        return stream;
    }
    ~Latex();

private:
    std::ofstream stream;
};

} // namespace Symbolic
} // namespace Vernon