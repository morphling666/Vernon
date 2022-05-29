#ifndef PRT_H
#define PRT_H

#include <eigen3/Eigen/Eigen>

const int kHardCodedOrderLimit = 4;
const int kCacheSize = 16;

class SphericalHarmonics {
public:
    SphericalHarmonics() {}
    double HardcodedSH00(const Eigen::Vector3d &d) {
        // 0.5 * sqrt(1/pi)
        return 0.282095;
    }

    double HardcodedSH1n1(const Eigen::Vector3d &d) {
        // -sqrt(3/(4pi)) * y
        return -0.488603 * d.y();
    }

    double HardcodedSH10(const Eigen::Vector3d &d) {
        // sqrt(3/(4pi)) * z
        return 0.488603 * d.z();
    }

    double HardcodedSH1p1(const Eigen::Vector3d &d) {
        // -sqrt(3/(4pi)) * x
        return -0.488603 * d.x();
    }

    double HardcodedSH2n2(const Eigen::Vector3d &d) {
        // 0.5 * sqrt(15/pi) * x * y
        return 1.092548 * d.x() * d.y();
    }

    double HardcodedSH2n1(const Eigen::Vector3d &d) {
        // -0.5 * sqrt(15/pi) * y * z
        return -1.092548 * d.y() * d.z();
    }

    double HardcodedSH20(const Eigen::Vector3d &d) {
        // 0.25 * sqrt(5/pi) * (-x^2-y^2+2z^2)
        return 0.315392 *
               (-d.x() * d.x() - d.y() * d.y() + 2.0 * d.z() * d.z());
    }

    double HardcodedSH2p1(const Eigen::Vector3d &d) {
        // -0.5 * sqrt(15/pi) * x * z
        return -1.092548 * d.x() * d.z();
    }

    double HardcodedSH2p2(const Eigen::Vector3d &d) {
        // 0.25 * sqrt(15/pi) * (x^2 - y^2)
        return 0.546274 * (d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH3n3(const Eigen::Vector3d &d) {
        // -0.25 * sqrt(35/(2pi)) * y * (3x^2 - y^2)
        return -0.590044 * d.y() * (3.0 * d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH3n2(const Eigen::Vector3d &d) {
        // 0.5 * sqrt(105/pi) * x * y * z
        return 2.890611 * d.x() * d.y() * d.z();
    }

    double HardcodedSH3n1(const Eigen::Vector3d &d) {
        // -0.25 * sqrt(21/(2pi)) * y * (4z^2-x^2-y^2)
        return -0.457046 * d.y() *
               (4.0 * d.z() * d.z() - d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH30(const Eigen::Vector3d &d) {
        // 0.25 * sqrt(7/pi) * z * (2z^2 - 3x^2 - 3y^2)
        return 0.373176 * d.z() *
               (2.0 * d.z() * d.z() - 3.0 * d.x() * d.x() -
                3.0 * d.y() * d.y());
    }

    double HardcodedSH3p1(const Eigen::Vector3d &d) {
        // -0.25 * sqrt(21/(2pi)) * x * (4z^2-x^2-y^2)
        return -0.457046 * d.x() *
               (4.0 * d.z() * d.z() - d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH3p2(const Eigen::Vector3d &d) {
        // 0.25 * sqrt(105/pi) * z * (x^2 - y^2)
        return 1.445306 * d.z() * (d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH3p3(const Eigen::Vector3d &d) {
        // -0.25 * sqrt(35/(2pi)) * x * (x^2-3y^2)
        return -0.590044 * d.x() * (d.x() * d.x() - 3.0 * d.y() * d.y());
    }

    double HardcodedSH4n4(const Eigen::Vector3d &d) {
        // 0.75 * sqrt(35/pi) * x * y * (x^2-y^2)
        return 2.503343 * d.x() * d.y() * (d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH4n3(const Eigen::Vector3d &d) {
        // -0.75 * sqrt(35/(2pi)) * y * z * (3x^2-y^2)
        return -1.770131 * d.y() * d.z() *
               (3.0 * d.x() * d.x() - d.y() * d.y());
    }

    double HardcodedSH4n2(const Eigen::Vector3d &d) {
        // 0.75 * sqrt(5/pi) * x * y * (7z^2-1)
        return 0.946175 * d.x() * d.y() * (7.0 * d.z() * d.z() - 1.0);
    }

    double HardcodedSH4n1(const Eigen::Vector3d &d) {
        // -0.75 * sqrt(5/(2pi)) * y * z * (7z^2-3)
        return -0.669047 * d.y() * d.z() * (7.0 * d.z() * d.z() - 3.0);
    }

    double HardcodedSH40(const Eigen::Vector3d &d) {
        // 3/16 * sqrt(1/pi) * (35z^4-30z^2+3)
        double z2 = d.z() * d.z();
        return 0.105786 * (35.0 * z2 * z2 - 30.0 * z2 + 3.0);
    }

    double HardcodedSH4p1(const Eigen::Vector3d &d) {
        // -0.75 * sqrt(5/(2pi)) * x * z * (7z^2-3)
        return -0.669047 * d.x() * d.z() * (7.0 * d.z() * d.z() - 3.0);
    }

    double HardcodedSH4p2(const Eigen::Vector3d &d) {
        // 3/8 * sqrt(5/pi) * (x^2 - y^2) * (7z^2 - 1)
        return 0.473087 * (d.x() * d.x() - d.y() * d.y()) *
               (7.0 * d.z() * d.z() - 1.0);
    }

    double HardcodedSH4p3(const Eigen::Vector3d &d) {
        // -0.75 * sqrt(35/(2pi)) * x * z * (x^2 - 3y^2)
        return -1.770131 * d.x() * d.z() *
               (d.x() * d.x() - 3.0 * d.y() * d.y());
    }

    double HardcodedSH4p4(const Eigen::Vector3d &d) {
        // 3/16*sqrt(35/pi) * (x^2 * (x^2 - 3y^2) - y^2 * (3x^2 - y^2))
        double x2 = d.x() * d.x();
        double y2 = d.y() * d.y();
        return 0.625836 * (x2 * (x2 - 3.0 * y2) - y2 * (3.0 * x2 - y2));
    }
    Eigen::Vector3d ToVector(double phi, double theta) {
        double r = sin(theta);
        return Eigen::Vector3d(r * cos(phi), r * sin(phi), cos(theta));
    }
    double Clamp(double val, double min, double max) {
        if (val < min) {
            val = min;
        }
        if (val > max) {
            val = max;
        }
        return val;
    }

    // Return true if the first value is within epsilon of the second value.
    bool NearByMargin(double actual, double expected) {
        double diff = actual - expected;
        if (diff < 0.0) {
            diff = -diff;
        }
        // 5 bits of error in mantissa (source of '32 *')
        return diff < 32 * std::numeric_limits<double>::epsilon();
    }

    // Return floating mod x % m.
    double FastFMod(double x, double m) { return x - (m * floor(x / m)); }
    void ToSphericalCoords(const Eigen::Vector3d &dir, double *phi,
                           double *theta) {
        //      CHECK(NearByMargin(dir.squaredNorm(), 1.0), "dir is not unit");
        // Explicitly clamp the z coordinate so that numeric errors don't cause
        // it to fall just outside of acos' domain.
        *theta = acos(Clamp(dir.z(), -1.0, 1.0));
        // We don't need to divide dir.y() or dir.x() by sin(theta) since they
        // are both scaled by it and atan2 will handle it appropriately.
        *phi = atan2(dir.y(), dir.x());
    }
    double EvalSHSlow(int l, int m, const Eigen::Vector3d &dir) {
        double phi, theta;
        ToSphericalCoords(dir, &phi, &theta);
        return EvalSH(l, m, phi, theta);
    }

    double EvalSH(int l, int m, double phi, double theta) {
        // If using the hardcoded functions, switch to cartesian
        if (l <= kHardCodedOrderLimit) {
            return EvalSH(l, m, ToVector(phi, theta));
        } else {
            // Stay in spherical coordinates since that's what the recurrence
            // version is implemented in
            return EvalSHSlow(l, m, phi, theta);
        }
    }
    double Factorial(int x) {
        static const double factorial_cache[kCacheSize] = {
            1,         1,          2,           6,
            24,        120,        720,         5040,
            40320,     362880,     3628800,     39916800,
            479001600, 6227020800, 87178291200, 1307674368000};

        if (x < kCacheSize) {
            return factorial_cache[x];
        } else {
            double s = factorial_cache[kCacheSize - 1];
            for (int n = kCacheSize; n <= x; n++) {
                s *= n;
            }
            return s;
        }
    }
    double DoubleFactorial(int x) {
        static const double dbl_factorial_cache[kCacheSize] = {
            1,   1,   2,    3,     8,     15,     48,     105,
            384, 945, 3840, 10395, 46080, 135135, 645120, 2027025};

        if (x < kCacheSize) {
            return dbl_factorial_cache[x];
        } else {
            double s = dbl_factorial_cache[kCacheSize - (x % 2 == 0 ? 2 : 1)];
            double n = x;
            while (n >= kCacheSize) {
                s *= n;
                n -= 2.0;
            }
            return s;
        }
    }

    // Evaluate the associated Legendre polynomial of degree @l and order @m at
    // coordinate @x. The inputs must satisfy:
    // 1. l >= 0
    // 2. 0 <= m <= l
    // 3. -1 <= x <= 1
    // See http://en.wikipedia.org/wiki/Associated_Legendre_polynomials
    //
    // This implementation is based off the approach described in [1],
    // instead of computing Pml(x) directly, Pmm(x) is computed. Pmm can be
    // lifted to Pmm+1 recursively until Pml is found
    double EvalLegendrePolynomial(int l, int m, double x) {
        // Compute Pmm(x) = (-1)^m(2m - 1)!!(1 - x^2)^(m/2), where !! is the
        // double factorial.
        double pmm = 1.0;
        // P00 is defined as 1.0, do don't evaluate Pmm unless we know m > 0
        if (m > 0) {
            double sign = (m % 2 == 0 ? 1 : -1);
            pmm = sign * DoubleFactorial(2 * m - 1) * pow(1 - x * x, m / 2.0);
        }

        if (l == m) {
            // Pml is the same as Pmm so there's no lifting to higher bands
            // needed
            return pmm;
        }

        // Compute Pmm+1(x) = x(2m + 1)Pmm(x)
        double pmm1 = x * (2 * m + 1) * pmm;
        if (l == m + 1) {
            // Pml is the same as Pmm+1 so we are done as well
            return pmm1;
        }

        // Use the last two computed bands to lift up to the next band until l
        // is reached, using the recurrence relationship: Pml(x) = (x(2l -
        // 1)Pml-1 - (l + m - 1)Pml-2) / (l - m)
        for (int n = m + 2; n <= l; n++) {
            double pmn = (x * (2 * n - 1) * pmm1 - (n + m - 1) * pmm) / (n - m);
            pmm = pmm1;
            pmm1 = pmn;
        }
        // Pmm1 at the end of the above loop is equal to Pml
        return pmm1;
    }
    double EvalSHSlow(int l, int m, double phi, double theta) {
        //      CHECK(l >= 0, "l must be at least 0.");
        //      CHECK(-l <= m && m <= l, "m must be between -l and l.");

        double kml = sqrt((2.0 * l + 1) * Factorial(l - abs(m)) /
                          (4.0 * M_PI * Factorial(l + abs(m))));
        if (m > 0) {
            return sqrt(2.0) * kml * cos(m * phi) *
                   EvalLegendrePolynomial(l, m, cos(theta));
        } else if (m < 0) {
            return sqrt(2.0) * kml * sin(-m * phi) *
                   EvalLegendrePolynomial(l, -m, cos(theta));
        } else {
            return kml * EvalLegendrePolynomial(l, 0, cos(theta));
        }
    }
    double EvalSH(int l, int m, const Eigen::Vector3d &dir) {
        if (l <= kHardCodedOrderLimit) {
            // Validate l and m here (don't do it generally since EvalSHSlow
            // also checks it if we delegate to that function).
            //        CHECK(l >= 0, "l must be at least 0.");
            //        CHECK(-l <= m && m <= l, "m must be between -l and l.");
            //        CHECK(NearByMargin(dir.squaredNorm(), 1.0), "dir is not
            //        unit.");

            switch (l) {
            case 0:
                return HardcodedSH00(dir);
            case 1:
                switch (m) {
                case -1:
                    return HardcodedSH1n1(dir);
                case 0:
                    return HardcodedSH10(dir);
                case 1:
                    return HardcodedSH1p1(dir);
                }
            case 2:
                switch (m) {
                case -2:
                    return HardcodedSH2n2(dir);
                case -1:
                    return HardcodedSH2n1(dir);
                case 0:
                    return HardcodedSH20(dir);
                case 1:
                    return HardcodedSH2p1(dir);
                case 2:
                    return HardcodedSH2p2(dir);
                }
            case 3:
                switch (m) {
                case -3:
                    return HardcodedSH3n3(dir);
                case -2:
                    return HardcodedSH3n2(dir);
                case -1:
                    return HardcodedSH3n1(dir);
                case 0:
                    return HardcodedSH30(dir);
                case 1:
                    return HardcodedSH3p1(dir);
                case 2:
                    return HardcodedSH3p2(dir);
                case 3:
                    return HardcodedSH3p3(dir);
                }
            case 4:
                switch (m) {
                case -4:
                    return HardcodedSH4n4(dir);
                case -3:
                    return HardcodedSH4n3(dir);
                case -2:
                    return HardcodedSH4n2(dir);
                case -1:
                    return HardcodedSH4n1(dir);
                case 0:
                    return HardcodedSH40(dir);
                case 1:
                    return HardcodedSH4p1(dir);
                case 2:
                    return HardcodedSH4p2(dir);
                case 3:
                    return HardcodedSH4p3(dir);
                case 4:
                    return HardcodedSH4p4(dir);
                }
            }

            // This is unreachable given the CHECK's above but the compiler
            // can't tell.
            return 0.0;
        } else {
            // Not hard-coded so use the recurrence relation (which will convert
            // this to spherical coordinates).
            return EvalSHSlow(l, m, dir);
        }
    }
};

struct BRDF;

enum AmbientType { DIFFUSE, GLOSSY };

class PrecomputedRadianceTransfer {
public:
    PrecomputedRadianceTransfer();
    void init(int &width, int &height, int order = 3);

    std::vector<float> &
    PrecomputeCubemapSH(const int &width, const int &height,
                        std::vector<Eigen::Vector3f> &pixels);

    std::vector<std::vector<float>> &
    PrecomputeLightTransportSH(std::vector<Eigen::Vector3f> &normals,
                               std::vector<Eigen::Vector3f> &vertex,
                               BRDF &brdf);
    void PrecomputeGlossyLightTransportSH(std::vector<Eigen::Vector3f> &normals,
                                          std::vector<Eigen::Vector3f> &vertex,
                                          BRDF &brdf);
    std::vector<std::vector<float>> &
    evalLightTransport(std::vector<Eigen::Vector3f> &normals,
                       std::vector<Eigen::Vector3f> &vertex,
                       Eigen::Vector3f &view);
    float CalcPreArea(const float &x, const float &y) {
        return std::atan2(x * y, std::sqrt(x * x + y * y + 1.0));
    }

    float CalcArea(const float &u_, const float &v_, const int &width,
                   const int &height) {
        // transform from [0..res - 1] to [- (1 - 1 / res) .. (1 - 1 / res)]
        // ( 0.5 is for texel center addressing)
        float u = (2.0 * (u_ + 0.5) / width) - 1.0;
        float v = (2.0 * (v_ + 0.5) / height) - 1.0;

        // shift from a demi texel, mean 1.0 / size  with u and v in [-1..1]
        float invResolutionW = 1.0 / width;
        float invResolutionH = 1.0 / height;

        // u and v are the -1..1 texture coordinate on the current face.
        // get projected area for this texel
        float x0 = u - invResolutionW;
        float y0 = v - invResolutionH;
        float x1 = u + invResolutionW;
        float y1 = v + invResolutionH;
        float angle = CalcPreArea(x0, y0) - CalcPreArea(x0, y1) -
                      CalcPreArea(x1, y0) + CalcPreArea(x1, y1);

        return angle;
    }
    const Eigen::Vector3f cubemapFaceDirections[6][3] = {
        //{{0, 0, 1}, {0, -1, 0}, {-1, 0, 0}},  // negx
        {{0, 0, 1}, {0, -1, 0}, {1, 0, 0}},   // posx
        {{0, 0, 1}, {0, -1, 0}, {-1, 0, 0}},  // negx
        {{1, 0, 0}, {0, 0, -1}, {0, -1, 0}},  // negy
        {{1, 0, 0}, {0, 0, 1}, {0, 1, 0}},    // posy
        {{-1, 0, 0}, {0, -1, 0}, {0, 0, -1}}, // negz
        {{1, 0, 0}, {0, -1, 0}, {0, 0, 1}},   // posz
    };
    std::vector<Eigen::Vector3f> cubemapDirs;
    std::vector<float> light_coeff;
    std::vector<std::vector<float>> transport_coeff;
    std::vector<std::vector<std::vector<float>>> glossy_coeff;
    SphericalHarmonics sh;
    int SHOrder = 3;
    int envSamples = 64;
    int viewSamples = 64;
};

#endif
