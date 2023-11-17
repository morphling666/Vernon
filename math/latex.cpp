#include "latex.h"

namespace Vernon {
namespace Symbolic {

Latex::Latex(const std::string &filename) : stream(filename) {}

std::ofstream &Latex::operator<<(const Expression &e) {
    stream << e.toLatex();
    std::cout << e.toLatex() << std::endl;
    return stream;
}

std::ofstream &Latex::operator<<(const Eigen::MatrixXe &me) {
    stream << "\\begin{bmatrix}";
    for (int i = 0; i < me.rows(); ++i) {
        for (int j = 0; j < me.cols(); ++j) {
            stream << " " + me(i, j).toLatex();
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

std::ofstream &Latex::operator<<(const Eigen::MatrixXs &ms) {
    stream << "\\begin{bmatrix}";
    for (int i = 0; i < ms.rows(); ++i) {
        for (int j = 0; j < ms.cols(); ++j) {
            stream << " " + Expression(ms(i, j)).toLatex();
            if (j < ms.cols() - 1) {
                stream << " &";
            }
        }
        if (i < ms.rows() - 1) {
            stream << " \\\\";
        }
    }
    stream << " \\end{bmatrix}";
    return stream;
}

Latex::~Latex() {
    if (stream.is_open())
        stream.close();
}

} // namespace Symbolic
} // namespace Vernon