#ifndef SPATIAL_HASHING_H
#define SPATIAL_HASHING_H

#include <eigen3/Eigen/Eigen>
#include <unordered_map>

namespace Vernon {

template <int DIM = 2> struct GridIndexHash {
    std::size_t operator()(const Eigen::Vector<int, DIM> &v) const {
        std::string s;
        for (int i = 0; i < DIM; ++i) {
            s += std::to_string(v(i)) + "_";
        }
        return std::hash<std::string>{}(s);
    }
};

template <typename T, int DIM = 2> class SpatialHashing {
    using GridIndex = Eigen::Vector<int, DIM>;
    using Grid = Eigen::Vector<float, DIM>;

public:
    SpatialHashing() { grid_size = Grid::Ones(); }
    SpatialHashing(const Grid &size) { grid_size = size; }
    void insertVertex(const Eigen::Vector<float, DIM> &pos, T &&value) {
        GridIndex index;
        for (int i = 0; i < DIM; ++i) {
            index[i] = int(pos(i) / grid_size[i]);
        }
        hashing.insert(std::pair(index, value));
    }

private:
    Grid grid_size;
    std::unordered_multimap<GridIndex, T, GridIndexHash<DIM>> hashing;
};

using SpatialHashing3D = SpatialHashing<float, 3>;

} // namespace Vernon

#endif
