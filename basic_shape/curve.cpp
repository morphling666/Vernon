#include "curve.h"
#include <iostream>
using namespace std;

void Curve::MouseCallback(GLFWwindow *window, int button, int action, int mods,
                          std::pair<double, double> &curPos,
                          std::pair<double, double> &prevPos) {
    if (action == GLFW_PRESS) {
        switch (button) {
        case GLFW_MOUSE_BUTTON_LEFT:
            ControlPoint.push_back(curPos.first);
            ControlPoint.push_back(curPos.second);
            ControlPoint.push_back(0.0f);
            cout << "idx:" << ControlPoint.size() / 3 << " x, y "
                 << curPos.first << ", " << curPos.second << endl;
            break;
        case GLFW_MOUSE_BUTTON_RIGHT:
            for (int i = 0; i < ControlPoint.size() / 3; ++i) {
                if (abs(curPos.first - ControlPoint[3 * i]) < 10 &&
                    abs(curPos.second - ControlPoint[3 * i + 1]) < 10) {
                    cout << "hit" << endl;
                    hit = true;
                    hit_index = i;
                }
            }
            break;
        default:
            break;
        }
    } else if (action == GLFW_RELEASE) {
        switch (button) {
        case GLFW_MOUSE_BUTTON_RIGHT:
            cout << "release" << endl;
            if (hit) {
                cout << "change vertex" << endl;
                ControlPoint[3 * hit_index] = curPos.first;
                ControlPoint[3 * hit_index + 1] = curPos.second;
                hit = false;
            }
            break;
        default:
            break;
        }
    }
}
void Curve::draw(int idx, vector<GLfloat> point, int mode) {
    //顶点数组对象：Vertex Array Object，VAO
    //顶点缓冲对象：Vertex Buffer Object，VBO
    for (int i = 0; i < idx; ++i) {
        point[3 * i] = point[3 * i] / 700;
        point[3 * i + 1] = point[3 * i + 1] / 600;
    }
    unsigned int VBO, VAO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, 3 * idx * sizeof(GLfloat), point.data(),
                 GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    glDrawArrays(mode, 0, idx); // draw point
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
}

void Curve::draw(int mode, int submode, int method) {
    int n = ControlPoint.size() / 3;
    int m = n / 2 + 1;
    draw(n, ControlPoint, GL_POINTS);
    switch (mode) {
    case PolynomialMode:
        Polynomial(n);
        break;
    case GaussMode:
        Gauss(n);
        break;
    case LeastSquaresMethodMode:
        LeastSquaresMethod(n, m);
        break;
    case RidgeRegressionMode:
        RidgeRegression(n, m);
        break;
    case SingleParameterMode:
        SingleParameter(n, submode, method);
        break;
    case Bezier:
        BezierCurve(n);
        break;
    case Chaikin:
        ChaikinMethod(n, submode, method);
        break;
    case InterSubvision:
        InterpolationSubvision(n, 1.0 / 16, 4);
        break;
    default:
        cerr << "Unsupported Mode: " << mode << endl;
        break;
    }
    InterpolationPoint.clear();
}

void Curve::ComputeStride(std::vector<float> &t, int mode) {
    std::vector<float> dist;
    int n = t.size();
    float total_len = 0.0f;
    for (int i = 1; i < n; ++i) {
        float delta_x = ControlPoint[3 * i] - ControlPoint[3 * (i - 1)];
        float delta_y = ControlPoint[3 * i + 1] - ControlPoint[3 * (i - 1) + 1];
        float distance = 1.0f / (n - 1);
        if (mode == Chordal)
            distance = sqrt(delta_x * delta_x + delta_y * delta_y);
        else if (mode == Centripetal)
            distance = pow(delta_x * delta_x + delta_y * delta_y, 0.25);
        total_len += distance;
        dist.push_back(distance);
    }
    for (int i = 1; i < n; ++i) {
        t[i] = t[i - 1] + dist[i - 1] / total_len;
    }
}

float Curve::CubicCompute(int i, float x, vector<float> &t,
                          Eigen::VectorXf &vec_M, Eigen::VectorXf &h,
                          int x_y_z) {
    float sum = 0.0f;
    if (i == 0) {
        float vec_m = (t.size() > 2) ? vec_M(i) : 0;
        sum += vec_m * pow(x, 3) / (6 * t[1]);
        sum +=
            (ControlPoint[3 * (i + 1) + x_y_z] / t[1] - vec_m * t[1] / 6) * x;
        sum += (ControlPoint[3 * i + x_y_z] / t[1]) * (t[1] - x);
    } else if (i > 0 && i == t.size() - 2) {
        sum += vec_M(i - 1) * pow(t[i + 1] - x, 3) / (6 * h(i - 1));
        sum += (ControlPoint[3 * (i + 1) + x_y_z] / h(i - 1)) * (x - t[i]);
        sum += (ControlPoint[3 * i + x_y_z] / h(i - 1) -
                vec_M(i - 1) * h(i - 1) / 6) *
               (t[i + 1] - x);
    } else {
        sum += vec_M(i - 1) * pow(t[i + 1] - x, 3) / (6 * h(i - 1));
        sum += vec_M(i) * pow(x - t[i], 3) / (6 * h(i - 1));
        sum += (ControlPoint[3 * (i + 1) + x_y_z] / h(i - 1) -
                vec_M(i) * h(i - 1) / 6) *
               (x - t[i]);
        sum += (ControlPoint[3 * i + x_y_z] / h(i - 1) -
                vec_M(i - 1) * h(i - 1) / 6) *
               (t[i + 1] - x);
    }
    return sum;
}

void Curve::CubicSplineCurve(vector<float> &t) {
    int n = t.size() - 1;
    if (n > 0) {
        Eigen::VectorXf vec_Mx(n - 1);
        Eigen::VectorXf vec_My(n - 1);
        Eigen::VectorXf vec_Mz(n - 1);
        Eigen::MatrixXf mat_x(n - 1, n - 1);
        Eigen::VectorXf h(n - 1);
        Eigen::VectorXf u(n - 1);
        Eigen::VectorXf bx(n - 1);
        Eigen::VectorXf vx(n - 1);
        Eigen::VectorXf by(n - 1);
        Eigen::VectorXf vy(n - 1);
        Eigen::VectorXf bz(n - 1);
        Eigen::VectorXf vz(n - 1);
        for (int i = 0; i < n - 1; i++) {
            h(i) = t[i + 2] - t[i + 1];
            bx(i) = 6 *
                    (ControlPoint[3 * (i + 2)] - ControlPoint[3 * (i + 1)]) /
                    h(i);
            by(i) = 6 *
                    (ControlPoint[3 * (i + 2) + 1] -
                     ControlPoint[3 * (i + 1) + 1]) /
                    h(i);
            bz(i) = 6 *
                    (ControlPoint[3 * (i + 2) + 2] -
                     ControlPoint[3 * (i + 1) + 2]) /
                    h(i);
            if (i == 0) {
                u(i) = 2 * (h(i) + t[1] - t[0]);
                vx(i) = bx(i) -
                        6 * (ControlPoint[3] - ControlPoint[0]) / (t[1] - t[0]);
                vy(i) = by(i) -
                        6 * (ControlPoint[4] - ControlPoint[1]) / (t[1] - t[0]);
                vz(i) = bz(i) -
                        6 * (ControlPoint[5] - ControlPoint[2]) / (t[1] - t[0]);
            } else {
                u(i) = 2 * (h(i) + h(i - 1));
                vx(i) = bx(i) - bx(i - 1);
                vy(i) = by(i) - by(i - 1);
                vz(i) = bz(i) - bz(i - 1);
            }
        }
        for (int i = 0; i < n - 1; ++i) {
            for (int j = 0; j < n - 1; ++j) {
                if (i == j)
                    mat_x(i, j) = u(i);
                else if (i == j + 1)
                    mat_x(i, j) = h(i - 1);
                else if (j == i + 1)
                    mat_x(i, j) = h(i);
                else
                    mat_x(i, j) = 0.0f;
            }
        }
        vec_Mx = mat_x.inverse() * vx;
        vec_My = mat_x.inverse() * vy;
        vec_Mz = mat_x.inverse() * vz;
        for (int i = 0; i < n; ++i) {
            for (float s = t[i]; s <= t[i + 1]; s += 0.01f) {
                InterpolationPoint.push_back(
                    CubicCompute(i, s, t, vec_Mx, h, 0));
                InterpolationPoint.push_back(
                    CubicCompute(i, s, t, vec_My, h, 1));
                InterpolationPoint.push_back(
                    CubicCompute(i, s, t, vec_Mz, h, 2));
            }
        }
        int size = InterpolationPoint.size() / 3;
        draw(size, InterpolationPoint, GL_LINE_STRIP);
    }
}

void Curve::NormalCurve(int n, vector<float> &stride) {
    if (n > 1) {
        Eigen::VectorXf vec_x(n);
        Eigen::VectorXf vec_y(n);
        for (int i = 0; i < n; i++) {
            vec_x(i) = ControlPoint[3 * i];
            vec_y(i) = ControlPoint[3 * i + 1];
        }
        Eigen::MatrixXf mat_x(n, n);
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++)
                mat_x(i, j) = pow(stride[i], j);
        }
        Eigen::VectorXf vec_ya(n);
        Eigen::VectorXf vec_xa(n);
        vec_ya = mat_x.inverse() * vec_y;
        vec_xa = mat_x.inverse() * vec_x;
        for (float t = 0.0f; t <= 1.0f; t += 0.01f) {
            InterpolationPoint.push_back(PolynomialCompute(t, vec_xa, n));
            InterpolationPoint.push_back(PolynomialCompute(t, vec_ya, n));
            InterpolationPoint.push_back(0.0f);
        }
        draw(101, InterpolationPoint, GL_LINE_STRIP);
    }
}
void Curve::SingleParameter(int n, int mode, int method) {
    std::vector<float> stride(n, 0.0f);
    ComputeStride(stride, mode);
    switch (method) {
    case CubicSpline:
        CubicSplineCurve(stride);
        break;
    default:
        NormalCurve(n, stride);
        break;
    }
}
float Curve::PolynomialCompute(GLfloat x, Eigen::VectorXf &a, int n) {
    float y = 0.0f;
    for (int i = 0; i < n; ++i) {
        y += a(i) * pow(x, i);
    }
    return y;
}

void Curve::Polynomial(int n) {
    if (n > 0) {
        Eigen::VectorXf vec_y(n);
        for (int i = 0; i < n; i++) {
            vec_y(i) = ControlPoint[3 * i + 1];
        }
        Eigen::MatrixXf mat_x(n, n);
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++)
                mat_x(i, j) = pow(ControlPoint[3 * i], j);
        }
        Eigen::VectorXf vec_a(n);
        vec_a = mat_x.inverse() * vec_y;
        float stride = 0.01f;
        float smallest = ControlPoint[0];
        float biggest = ControlPoint[0];
        for (int i = 0; i < n; ++i) {
            biggest =
                (ControlPoint[3 * i] > biggest) ? ControlPoint[3 * i] : biggest;
            smallest = (ControlPoint[3 * i] < smallest) ? ControlPoint[3 * i]
                                                        : smallest;
        }
        int gap = (int)((biggest - smallest) / stride);
        for (int j = 0; j < gap + 1; ++j) {
            InterpolationPoint.push_back(smallest + j * stride);
            InterpolationPoint.push_back(
                PolynomialCompute(InterpolationPoint[3 * j], vec_a, n));
            InterpolationPoint.push_back(0.0f);
        }
        if (n > 1)
            draw(gap + 1, InterpolationPoint, GL_LINE_STRIP);
    }
}

float Curve::GaussCompute(GLfloat x, Eigen::VectorXf &b, int n) {
    float y = 0.0f;
    for (int i = 0; i < n; ++i) {
        y += b(i) * exp(-pow(x - ControlPoint[3 * i], 2) / (2 * 1.0f));
    }
    return y;
}

void Curve::Gauss(int n) {
    if (n > 0) {
        Eigen::VectorXf vec_y(n);
        float b0 = 1.0f;
        for (int i = 0; i < n; i++) {
            vec_y(i) = ControlPoint[3 * i + 1] - b0;
        }
        Eigen::MatrixXf mat_x(n, n);
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < n; j++)
                mat_x(i, j) =
                    exp(-pow(ControlPoint[3 * i] - ControlPoint[3 * j], 2) /
                        (2 * 1.0f));
        }
        Eigen::VectorXf vec_b(n);
        vec_b = mat_x.inverse() * vec_y;
        float stride = 0.01f;
        float smallest = ControlPoint[0];
        float biggest = ControlPoint[0];
        for (int i = 0; i < n; ++i) {
            biggest =
                (ControlPoint[3 * i] > biggest) ? ControlPoint[3 * i] : biggest;
            smallest = (ControlPoint[3 * i] < smallest) ? ControlPoint[3 * i]
                                                        : smallest;
        }
        int gap = (int)((biggest - smallest) / stride);
        for (int j = 0; j < gap + 1; ++j) {
            InterpolationPoint.push_back(smallest + j * stride);
            InterpolationPoint.push_back(
                b0 + GaussCompute(smallest + j * stride, vec_b, n));
            InterpolationPoint.push_back(0.0f);
        }
        if (n > 1)
            draw(gap + 1, InterpolationPoint, GL_LINE_STRIP);
    }
}

float Curve::LeastSquaresCompute(GLfloat x, Eigen::VectorXf &b, int m) {
    float y = 0.0f;
    for (int i = 0; i < m; ++i) {
        y += b(i) * pow(x, i);
    }
    return y;
}
void Curve::LeastSquaresMethod(int n, int m) {
    if (n > 0) {
        Eigen::VectorXf vec_y(n);
        for (int i = 0; i < n; i++) {
            vec_y(i) = ControlPoint[3 * i + 1];
        }
        Eigen::MatrixXf mat_x(n, m);
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < m; j++)
                mat_x(i, j) = pow(ControlPoint[3 * i], j);
        }
        Eigen::VectorXf vec_b(n);
        Eigen::MatrixXf mat_xtx(m, m);
        mat_xtx = mat_x.transpose() * mat_x;
        vec_b = mat_xtx.inverse() * mat_x.transpose() * vec_y;
        float stride = 0.01f;
        float smallest = ControlPoint[0];
        float biggest = ControlPoint[0];
        for (int i = 0; i < n; ++i) {
            biggest =
                (ControlPoint[3 * i] > biggest) ? ControlPoint[3 * i] : biggest;
            smallest = (ControlPoint[3 * i] < smallest) ? ControlPoint[3 * i]
                                                        : smallest;
        }
        int gap = (int)((biggest - smallest) / stride);
        for (int j = 0; j < gap + 1; ++j) {
            InterpolationPoint.push_back(smallest + j * stride);
            InterpolationPoint.push_back(
                LeastSquaresCompute(InterpolationPoint[3 * j], vec_b, m));
            InterpolationPoint.push_back(0.0f);
            // InterpolationPoint[3*j] = smallest + j*stride;
            // InterpolationPoint[3*j+1] =
            // LeastSquaresCompute(InterpolationPoint[3*j],vec_b,m);
            // InterpolationPoint[3*j+2] = 0.0f;
        }
        if (n > 1)
            draw(gap + 1, InterpolationPoint, GL_LINE_STRIP);
    }
}
void Curve::RidgeRegression(int n, int m) {
    float lambda = 0.1f;
    if (n > 0) {
        Eigen::VectorXf vec_y(n);
        for (int i = 0; i < n; i++) {
            vec_y(i) = ControlPoint[3 * i + 1];
        }
        Eigen::MatrixXf mat_x(n, m);
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < m; j++)
                mat_x(i, j) = pow(ControlPoint[3 * i], j);
        }
        Eigen::VectorXf vec_b(n);
        Eigen::MatrixXf mat_xtx(m, m);
        Eigen::MatrixXf Identity(m, m);
        for (int i = 0; i < m; ++i)
            for (int j = 0; j < m; ++j)
                Identity(i, j) = (i == j) ? 1.0f : 0.0f;
        mat_xtx = mat_x.transpose() * mat_x + lambda * Identity;
        vec_b = mat_xtx.inverse() * mat_x.transpose() * vec_y;
        float stride = 0.01f;
        float smallest = ControlPoint[0];
        float biggest = ControlPoint[0];
        for (int i = 0; i < n; ++i) {
            biggest =
                (ControlPoint[3 * i] > biggest) ? ControlPoint[3 * i] : biggest;
            smallest = (ControlPoint[3 * i] < smallest) ? ControlPoint[3 * i]
                                                        : smallest;
        }
        int gap = (int)((biggest - smallest) / stride);
        for (int j = 0; j < gap + 1; ++j) {
            InterpolationPoint.push_back(smallest + j * stride);
            InterpolationPoint.push_back(
                LeastSquaresCompute(InterpolationPoint[3 * j], vec_b, m));
            InterpolationPoint.push_back(0.0f);
        }
        if (n > 1)
            draw(gap + 1, InterpolationPoint, GL_LINE_STRIP);
    }
}

Eigen::Vector3f Curve::BezierCompute(int n, float t) {
    vector<Eigen::Vector3f> b(n, {0.0f, 0.0f, 0.0f});
    for (int i = 0; i < n; ++i) {
        b[i](0) = ControlPoint[3 * i];
        b[i](1) = ControlPoint[3 * i + 1];
        b[i](2) = ControlPoint[3 * i + 2];
    }
    for (int r = 1; r < n; ++r) {
        for (int i = 0; i < n - r; ++i) {
            b[i] = (1 - t) * b[i] + t * b[i + 1];
        }
    }
    return b[0];
}

void Curve::BezierCurve(int n) {
    if (n > 1) {
        for (float t = 0.0f; t <= 1.0f; t += 0.01f) {
            Eigen::Vector3f point = BezierCompute(n, t);
            InterpolationPoint.push_back(point(0));
            InterpolationPoint.push_back(point(1));
            InterpolationPoint.push_back(point(2));
        }
        draw(InterpolationPoint.size() / 3, InterpolationPoint, GL_LINE_STRIP);
    }
}

static Eigen::MatrixXf getSubdivisionMat(int row, int power) {
    Eigen::MatrixXf mat_transform;
    if (power == SquareChaikin) {
        mat_transform.resize((row << 1) - 2, row);
        for (int i = 0; i < (row << 1) - 2; ++i) {
            for (int j = 0; j < row; ++j) {
                if (!(i % 2) && (i / 2 == j))
                    mat_transform(i, j) = 0.75;
                else if (!(i % 2) && (i / 2 == j - 1))
                    mat_transform(i, j) = 0.25;
                else if ((i % 2) && (i / 2 == j))
                    mat_transform(i, j) = 0.25;
                else if ((i % 2) && (i / 2 == j - 1))
                    mat_transform(i, j) = 0.75;
                else
                    mat_transform(i, j) = 0.0;
            }
        }
    } else if (power == CubicChaikin) {
        mat_transform.resize((row << 1) - 3, row);
        for (int i = 0; i < (row << 1) - 3; ++i) {
            for (int j = 0; j < row; ++j) {
                if (!(i % 2) && (i / 2 == j))
                    mat_transform(i, j) = 0.5;
                else if (!(i % 2) && (i / 2 == j - 1))
                    mat_transform(i, j) = 0.5;
                else if ((i % 2) && (i / 2 == j))
                    mat_transform(i, j) = 0.125;
                else if ((i % 2) && (i / 2 == j - 1))
                    mat_transform(i, j) = 0.75;
                else if ((i % 2) && (i / 2 == j - 2))
                    mat_transform(i, j) = 0.125;
                else
                    mat_transform(i, j) = 0.0;
            }
        }
    }
    return mat_transform;
}

void Curve::ChaikinMethod(int n, int power, int level) {
    if ((power == SquareChaikin && n > 1) || (power == CubicChaikin && n > 2)) {
        Eigen::MatrixXf mat_p0(n, 3);
        for (int i = 0; i < n; ++i) {
            mat_p0(i, 0) = ControlPoint[3 * i];
            mat_p0(i, 1) = ControlPoint[3 * i + 1];
            mat_p0(i, 2) = ControlPoint[3 * i + 2];
        }
        int row = n;
        for (int k = 0; k < level; ++k) {
            Eigen::MatrixXf mat_p1;
            if (power == SquareChaikin)
                mat_p1.resize((row << 1) - 2, 3);
            else if (power == CubicChaikin)
                mat_p1.resize((row << 1) - 3, 3);
            Eigen::MatrixXf mat_transform = getSubdivisionMat(row, power);
            mat_p1 = mat_transform * mat_p0;
            if (power == SquareChaikin)
                row = (row << 1) - 2;
            else if (power == CubicChaikin)
                row = (row << 1) - 3;
            if (k == level - 1) {
                for (int i = 0; i < row; ++i) {
                    InterpolationPoint.push_back(mat_p1(i, 0));
                    InterpolationPoint.push_back(mat_p1(i, 1));
                    InterpolationPoint.push_back(mat_p1(i, 2));
                }
                draw(InterpolationPoint.size() / 3, InterpolationPoint,
                     GL_LINE_STRIP);
            } else {
                mat_p0.resize(row, 3);
                mat_p0 = mat_p1;
            }
        }
    }
}

void Curve::InterpolationSubvision(int n, float alpha, int level) {
    if (n >= 4) {
        Eigen::MatrixXf mat_p0(n, 3);
        for (int i = 0; i < n; ++i) {
            mat_p0(i, 0) = ControlPoint[3 * i];
            mat_p0(i, 1) = ControlPoint[3 * i + 1];
            mat_p0(i, 2) = ControlPoint[3 * i + 2];
        }
        int row = n;
        for (int k = 0; k < level; ++k) {
            Eigen::MatrixXf mat_transform(2 * row, row);
            Eigen::MatrixXf mat_p1(2 * row, 3);
            // cout<<level<<" mat:"<<endl;
            for (int i = 0; i < 2 * row; ++i) {
                for (int j = 0; j < row; ++j) {
                    if (!(i % 2) && (i / 2 == j))
                        mat_transform(i, j) = 1.0f;
                    else if ((i % 2) && (i / 2 == j))
                        mat_transform(i, j) = 0.5 + alpha / 2;
                    else if ((i % 2) &&
                             (i / 2 == (((j - 1) < 0) ? j + row - 1 : j - 1)))
                        mat_transform(i, j) = 0.5 + alpha / 2;
                    else if ((i % 2) &&
                             (i / 2 == (((j - 2) < 0) ? j + row - 2 : j - 2)))
                        mat_transform(i, j) = -alpha / 2;
                    else if ((i % 2) &&
                             (i / 2 == (((j - 3) < 0) ? j + row - 3 : j - 3)))
                        mat_transform(i, j) = -alpha / 2;
                    else
                        mat_transform(i, j) = 0.0f;
                    // cout<<mat_transform(i,j)<<" ";
                }
                // cout<<endl;
            }
            mat_p1 = mat_transform * mat_p0;
            row = 2 * row;
            if (k == level - 1) {
                for (int i = 0; i < row; ++i) {
                    InterpolationPoint.push_back(mat_p1(i, 0));
                    InterpolationPoint.push_back(mat_p1(i, 1));
                    InterpolationPoint.push_back(mat_p1(i, 2));
                }
                draw(InterpolationPoint.size() / 3, InterpolationPoint,
                     GL_LINE_LOOP);
            } else {
                mat_p0.resize(row, 3);
                mat_p0 = mat_p1;
            }
        }
    }
}