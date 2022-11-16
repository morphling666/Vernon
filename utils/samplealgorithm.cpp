#include "sample_algorithm.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

SampleAlgorithm::SampleAlgorithm()
{

}

float SampleAlgorithm::Rand1(float p) {
    p = fract(p * 0.1031);
    p *= p + 33.33;
    p *= p + p;
    return fract(p);
}

float SampleAlgorithm::fract(float v) {
    return v - std::floor(v);
}

Eigen::Vector3f SampleAlgorithm::fract(Eigen::Vector3f &v) {
    Eigen::Vector3f v_fract(fract(v.x()),
                            fract(v.y()),
                            fract(v.z()));
    return v_fract;
}

float SampleAlgorithm::InitRand(Eigen::Vector2f &uv) {
    Eigen::Vector3f v = Eigen::Vector3f(uv.x(), uv.y(), uv.x()) * 0.1031;
    Eigen::Vector3f p3  = fract(v);
    Eigen::Vector3f tmp(p3.y() + 33.33, p3.z() + 33.33, p3.x() + 33.33);
    float d = p3.dot(tmp);
    p3 += Eigen::Vector3f(d, d, d);
    return fract((p3.x() + p3.y()) * p3.z());
}

Eigen::Vector2f SampleAlgorithm::Rand2(float p) {
    return Eigen::Vector2f(Rand1(p), Rand1(p));
}

std::vector<SamplePoint> SampleAlgorithm::SampleHemisphereCos(int sample_num) {
    const int sample_side = static_cast<int>(floor(sqrt(sample_num)));
    vector<SamplePoint> sample_points;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> rng(0.0, 1.0);
    for (int t = 0; t < sample_side; t++) {
        for (int p = 0; p < sample_side; p++) {
            SamplePoint sp;
            double samplex = (t + rng(gen)) / sample_side;
            double sampley = (p + rng(gen)) / sample_side;

            double theta = 0.5f * acos(1 - 2*samplex);
            double phi =  2 * M_PI * sampley;
            sp.points = Vector3f(sin(theta) * cos(phi), sin(theta) * sin(phi), cos(theta));
            sp.pdf = sp.points.z() / M_PI;

            sample_points.emplace_back(sp);
        }
    }
    return sample_points;
}

void SampleAlgorithm::LocalBasis(Vector3f &n, Vector3f &b1, Vector3f &b2) {
    float sign_ = sign(n.z());
    if (n.z() == 0.0) {
        sign_ = 1.0;
    }
    float a = -1.0 / (sign_ + n.z());
    float b = n.x() * n.y() * a;
    b1 = Vector3f(1.0 + sign_ * n.x() * n.x() * a, sign_ * b, -sign_ * n.x());
    b2 = Vector3f(b, sign_ + n.y() * n.y() * a, -n.y());
}

Eigen::Vector2f SampleAlgorithm::Hammersley(uint32_t i, uint32_t N) { // 0-1
    uint32_t bits = (i << 16u) | (i >> 16u);
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u) | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u) | ((bits & 0xFF00FF00u) >> 8u);
    float rdi = float(bits) * 2.3283064365386963e-10;
    return {float(i) / float(N), rdi};
}

Vector2f popRandom(std::vector<Vector2f> &points, DefaultPRNG &generator)
{
    const int idx = generator.randomInt(static_cast<int>(points.size()) - 1);
    const Vector2f p = points[idx];
    points.erase(points.begin() + idx);
    return p;
}

Vector2f generateRandomPointAround(const Vector2f &p, float r, DefaultPRNG &generator )
{
    // start with non-uniform distribution
    const float R1 = generator.randomFloat();
    const float R2 = generator.randomFloat();

    // radius should be between MinDist and 2 * MinDist
    const float radius = r * ( R1 + 1.0f );

    // random angle
    const float angle = 2 * 3.141592653589f * R2;

    // the new point is generated around the point (x, y)
    const float x = p.x() + radius * cos( angle );
    const float y = p.y() + radius * sin( angle );

    return Vector2f(x, y);
}

bool isInRectangle(const Vector2f &range_x, const Vector2f &range_y, const Vector2f &p) {
    if (p.x() < range_x.x() || p.x() > range_x.y())
        return false;
    if (p.y() < range_y.x() || p.y() > range_y.y())
        return false;
    return true;
}

vector<Vector2f> SampleAlgorithm::PoissonDiskSampling2D(const Vector2f &range_x, const Vector2f &range_y, float r, int k)
{
    // create the grid
    const float cellSize = r / sqrt( 2.0f );
    cout<<"1"<<endl;
    const float width = range_x.y() - range_x.x();
    const float height = range_y.y() - range_y.x();

    Grid2D grid(range_x, range_y, cellSize);
    cout<<"2"<<endl;
    DefaultPRNG generator;

    Vector2f firstPoint(generator.randomFloat() * range_x.y() - range_x.y(),
                        generator.randomFloat() * range_y.y() - range_y.y());
    cout<<"3"<<endl;
    // update containers
    std::vector<Vector2f> active_list;
    std::vector<Vector2f> samplePoints;
    int x = (int)((firstPoint.x() - range_x.x()) / cellSize);
    int y = (int)((firstPoint.y() - range_y.x()) / cellSize);
    cout<<"width="<<width<<",height="<<height<<endl;
    cout<<"random="<<generator.randomFloat()<<endl;
    cout<<"p="<<firstPoint<<endl;
    cout<<"x="<<x<<",y="<<y<<endl;
    active_list.push_back(firstPoint);
    samplePoints.push_back(firstPoint);
    grid.insert(firstPoint);
    cout<<"4"<<endl;
    // generate new points for each point in the queue
    while (!active_list.empty())
    {
        const Vector2f point = popRandom(active_list, generator);

        for (int i = 0; i < k; i++)
        {
            const Vector2f newPoint = generateRandomPointAround(point, r, generator);
            const bool canFitPoint = isInRectangle(range_x, range_y, newPoint);

            if (canFitPoint && !grid.isInNeighbourhood(newPoint, r, cellSize))
            {
                active_list.push_back(newPoint);
                samplePoints.push_back(newPoint);
                grid.insert(newPoint);
                continue;
            }
        }
    }
    cout<<"5"<<endl;
    return samplePoints;
}


}
