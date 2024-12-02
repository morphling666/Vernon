#ifndef SPATIAL_HASHING_H
#define SPATIAL_HASHING_H

#include "bound.hpp"
#include <eigen3/Eigen/Eigen>
#include <unordered_map>
#include <unordered_set>

// #include "boundbox.h"

namespace Vernon {

template <int DIM> struct GridIndexHash {
    std::size_t operator()(const Eigen::Vector<int, DIM> &v) const {
        std::size_t hash_val = 0;
        for (int i = 0; i < DIM; ++i) {
            hash_val ^= std::hash<int>{}(v(i));
        }
        return hash_val;
    }
};

enum class CellType { HCell, PCell };

struct CellHashing {
    size_t hash;
    int obj_id;
    CellType type;
};

struct UnorderedPair {
    struct Hash {
        std::size_t operator()(const UnorderedPair &p) const {
            std::size_t hash_val = 0;
            hash_val ^= std::hash<int>()(p.u);
            hash_val ^= std::hash<int>()(p.v);
            return hash_val;
        }
    };
    bool operator==(const UnorderedPair &pair) const {
        return (u == pair.u && v == pair.v) || (u == pair.v && v == pair.u);
    }
    int u, v;
};

template <int DIM> using GridIndex = Eigen::Vector<int, DIM>;
template <typename T, int DIM> using Grid = Eigen::Vector<T, DIM>;

template <typename T, int DIM, typename InternalT> class SpatialHashing {
public:
    // potential collision pair return by broadphase check
    using PotentialPair = std::pair<InternalT *, InternalT *>;
    struct InternalObject {
        InternalT *obj;
        Geometry::SphereBound<T, DIM> sphere;
    };
    struct GroupInfo {
        int start;
        int h_size;
        int len;
    };
    SpatialHashing() : max_radius(0), pass_num(2 << DIM) {}
    /// \brief build from iteratable container
    template <typename IteratorType, typename GetFunc>
    void buildSptialHashing(IteratorType begin, IteratorType end, GetFunc &&get_func) {
        int idx = 0;
        for (auto it = begin; it != end; ++it, ++idx) {
            InternalT *obj = std::forward<GetFunc>(get_func)(*it);
            const Geometry::SphereBound<T, DIM> *bound = obj->bound().template get<Geometry::SphereBound<T, DIM>>();
            if (bound) {
                const Geometry::SphereBound<T, DIM> &sbb = *bound;
                objects.emplace_back(InternalObject{obj, sbb});
                object_offset[obj] = idx;
                max_radius = max_radius > sbb.radius() ? max_radius : sbb.radius();
            }
        }
        // make sure grid size larger than largest object
        grid_size = (max_radius + epi) * Grid<T, DIM>::Ones();
        for (idx = 0; idx < objects.size(); ++idx) {
            updateGridArray(idx);
        }
        prepareDetectionGroup();
    }
    /// \brief add individual object to add spatial hashing
    void addObject(InternalT *obj) {
        // Geometry::SphereBound<T, DIM> &sbb = obj->template getBound<Geometry::SphereBound<T, DIM>>();
        // int new_idx = objects.size();
        // object_offset[obj] = new_idx;
        // objects.emplace_back(InternalObject{obj, sbb});
        // max_radius = max_radius > sbb.radius() ? max_radius : sbb.radius();
        // // make sure grid size larger than largest object
        // grid_size = (max_radius + epi) * Grid<T, DIM>::Ones();
        // updateGridArray(new_idx);
        // // reprepare checkgroup
        // prepareDetectionGroup();
    }
    void updateObject(InternalT *obj) {
        if (object_offset.count(obj)) {
        }
    }
    void removeObject(InternalT *obj) {}
    std::vector<PotentialPair> broadPhaseCollisionDetection() {
        std::vector<PotentialPair> collide_pairs;
        std::unordered_set<UnorderedPair, UnorderedPair::Hash> visited_pair;
        // TODO: make it parallel for
        for (auto &group : detection_group) {
            for (int i = 0; i < group.h_size; ++i) {
                for (int j = i + 1; j < group.len; ++j) {
                    int obj1 = cell_array[i].obj_id;
                    int obj2 = cell_array[j].obj_id;
                    UnorderedPair p{obj1, obj2};
                    if (visited_pair.count(p) && objects[obj1].sphere.boundIntersection(objects[obj2].sphere)) {
                        visited_pair.insert(p);
                        collide_pairs.emplace_back(PotentialPair{objects[obj1].obj, objects[obj2].obj});
                    }
                }
            }
        }
        return collide_pairs;
    }

private:
    void updateGridArray(int idx) {
        // ObjectHashing<T, DIM> &object = objects[idx];
        Geometry::SphereBound<T, DIM> &sbb = objects[idx].sphere;
        GridIndex<DIM> grid_idx;
        for (int i = 0; i < DIM; ++i) {
            grid_idx(i) = int(sbb.center()(i) / grid_size(i));
        }
        // first grid is H-grid, others are P-grid
        grid_map[grid_idx].insert({idx, CellType::HCell});
        cell_array.emplace_back(CellHashing{GridIndexHash<DIM>{}(grid_idx), idx, CellType::HCell});
        // add P-grid
        GridIndex<DIM> grid = GridIndex<DIM>::Zero();
        addNeighbourGrid(grid_idx, sbb, grid, idx, 0);
    }

    void prepareDetectionGroup() {
        // sort array
        std::sort(cell_array.begin(), cell_array.end(), [this](CellHashing &left, CellHashing &right) {
            if (left.hash == right.hash) {
                // hcell < pcell
                return static_cast<int>(left.type) < static_cast<int>(right.type);
            }
            return left.hash < right.hash;
        });
        detection_group.clear();
        int start = 0;
        int hsize = 0;
        int len = 0;
        for (int i = 0; i < cell_array.size(); ++i) {
            if (i > 0 && cell_array[i].hash != cell_array[i - 1].hash) {
                if (hsize > 0) {
                    // if all pcell, no need to check
                    detection_group.emplace_back(GroupInfo{start, hsize, len});
                }
                start = i;
                len = 0;
                hsize = 0;
            } else {
                len++;
                if (i > 0 && static_cast<int>(cell_array[i].type) != static_cast<int>(cell_array[i - 1].type)) {
                    // hcell != pcell
                    hsize = i - start;
                }
            }
        }
    }
    Geometry::AxisAlignedBound<T, DIM> getBoundBox(const GridIndex<DIM> &grid_idx) {
        Eigen::Vector<T, DIM> min_vertex;
        Eigen::Vector<T, DIM> max_vertex;
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = grid_idx(i) * grid_size(i);
            max_vertex(i) = (grid_idx(i) + 1) * grid_size(i);
        }
        return Geometry::AxisAlignedBound<T, DIM>(min_vertex, max_vertex);
    }
    void addNeighbourGrid(const GridIndex<DIM> &grid_idx, const Geometry::SphereBound<T, DIM> &sbb,
                          GridIndex<DIM> &grid, int obj_id, int dim) {
        if (dim == DIM)
            return;
        for (int i = -1; i <= 1; ++i) {
            grid(dim) = grid_idx(dim) + i;
            addNeighbourGrid(grid_idx, sbb, grid, obj_id, dim + 1);
            if (dim == DIM - 1) {
                Geometry::AxisAlignedBound<T, DIM> aabb = getBoundBox(grid);
                if (aabb.boundIntersection(sbb)) {
                    grid_map[grid].insert({obj_id, CellType::PCell});
                    cell_array.emplace_back(CellHashing{GridIndexHash<DIM>{}(grid), obj_id, CellType::PCell});
                }
            }
        }
    }
    T max_radius;
    T epi = 1e-6;
    Grid<T, DIM> grid_size;
    std::vector<InternalObject> objects;
    std::unordered_map<InternalT *, int> object_offset;
    // <grid, <obj_id, cell_type>>
    std::unordered_map<GridIndex<DIM>, std::unordered_map<int, CellType>, GridIndexHash<DIM>> grid_map;
    std::vector<CellHashing> cell_array;
    // {start, end}
    std::vector<GroupInfo> detection_group;
    // 0 ~ 2^dim for different pass
    int pass_num;
};

template <typename T, typename InternalT> using SpatialHashing3 = SpatialHashing<T, 3, InternalT>;
template <typename T, typename InternalT> using SpatialHashing2 = SpatialHashing<T, 2, InternalT>;

template <typename InternalT> using SpatialHashing3f = SpatialHashing3<float, InternalT>;
template <typename InternalT> using SpatialHashing3d = SpatialHashing3<double, InternalT>;
template <typename InternalT> using SpatialHashing2f = SpatialHashing2<float, InternalT>;
template <typename InternalT> using SpatialHashing2d = SpatialHashing2<double, InternalT>;

} // namespace Vernon

#endif
