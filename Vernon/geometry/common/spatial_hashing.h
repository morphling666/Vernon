#ifndef SPATIAL_HASHING_H
#define SPATIAL_HASHING_H

#include "bound.hpp"
#include <Eigen/Eigen>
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
        size_t operator()(const UnorderedPair &p) const {
            size_t hash_val = 0;
            hash_val ^= std::hash<size_t>()(p.u);
            hash_val ^= std::hash<size_t>()(p.v);
            return hash_val;
        }
    };
    bool operator==(const UnorderedPair &pair) const {
        return (u == pair.u && v == pair.v) || (u == pair.v && v == pair.u);
    }
    size_t u, v;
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
                objects[obj].clear();
                // objects.emplace_back(InternalObject{obj, sbb});
                // object_offset[obj] = idx;
                max_radius = max_radius > sbb.radius() ? max_radius : sbb.radius();
            }
        }
        // make sure grid size larger than largest radius * sqrt(2)
        grid_size = Grid<T, DIM>::Constant(max_radius * std::sqrt(2) + epi);
        // grid_size = (max_radius * std::sqrt(2) + epi) * Grid<T, DIM>::Ones();
        // for (idx = 0; idx < objects.size(); ++idx) {
        //     updateGridArray(idx);
        // }
        for (auto &obj : objects) {
            updateGridArray(obj.first);
        }
        // prepareDetectionGroup();
    }
    /// \brief add individual object to add spatial hashing
    void addObject(InternalT *obj) {
        const Geometry::SphereBound<T, DIM> *bound = obj->bound().template get<Geometry::SphereBound<T, DIM>>();
        if (bound) {
            objects[obj].clear();
            const Geometry::SphereBound<T, DIM> &sbb = *bound;

            if (sbb.radius() > max_radius) {
                max_radius = sbb.radius();
                // make sure grid size larger than largest object, rebuild grids
                grid_size = Grid<T, DIM>::Constant(max_radius * std::sqrt(2) + epi);
                h_cells.clear();
                p_cells.clear();
                for (auto &obj : objects) {
                    updateGridArray(obj.first);
                }
            } else {
                updateGridArray(obj);
            }
            // reprepare checkgroup
            // prepareDetectionGroup();
        }
    }
    void updateObject(InternalT *obj) {
        if (objects.count(obj)) {
            const Geometry::SphereBound<T, DIM> *bound = obj->bound().template get<Geometry::SphereBound<T, DIM>>();
            if (bound) {
                removeObject(obj);
                addObject(obj);
            }
        }
    }
    void removeObject(InternalT *obj) {
        if (objects.count(obj)) {
            for (auto &grid: objects[obj]) {
                h_cells[grid].erase(obj);
                p_cells[grid].erase(obj);
            }
            objects.erase(obj);
        }
    }
    std::vector<PotentialPair> broadPhaseCollisionDetection() {
        std::vector<PotentialPair> collide_pairs;
        std::unordered_set<UnorderedPair, UnorderedPair::Hash> visited_pair;
        // TODO: make it parallel for
        // for (auto &group : detection_group) {
        //     for (int i = 0; i < group.h_size; ++i) {
        //         for (int j = i + 1; j < group.len; ++j) {
        //             int obj1 = cell_array[i].obj_id;
        //             int obj2 = cell_array[j].obj_id;
        //             UnorderedPair p{obj1, obj2};
        //             if (visited_pair.count(p) && objects[obj1].sphere.boundIntersection(objects[obj2].sphere)) {
        //                 visited_pair.insert(p);
        //                 collide_pairs.emplace_back(PotentialPair{objects[obj1].obj, objects[obj2].obj});
        //             }
        //         }
        //     }
        // }
        for (auto &h_cell: h_cells) {
            for (auto first_iter = h_cell.second.begin(); first_iter != h_cell.second.end(); ++first_iter) {
                InternalT *obj1 = *first_iter;
                // std::cout << "First: " << obj1->name() << std::endl;
                // std::cout << "First sbb center " << getSphereBound(obj1).center() << std::endl;
                // std::cout << "First sbb radius " << getSphereBound(obj1).radius() << std::endl;
                for (auto second_iter = std::next(first_iter); second_iter != h_cell.second.end(); ++second_iter) {
                    // Handle first_iter and second_iter here
                    InternalT * obj2 = *second_iter;
                    // std::cout << "Second: " << obj2->name() << std::endl;
                    // std::cout << "Second sbb center " << getSphereBound(obj2).center() << std::endl;
                    // std::cout << "Second sbb radius " << getSphereBound(obj2).radius() << std::endl;
                    UnorderedPair p{reinterpret_cast<size_t>(obj1), reinterpret_cast<size_t>(obj2)};
                    if (!visited_pair.count(p) && getSphereBound(obj1).boundIntersection(getSphereBound(obj2))) {
                        visited_pair.insert(p);
                        collide_pairs.emplace_back(PotentialPair{obj1, obj2});
                    }
                }
                for (auto &p_cell: p_cells[h_cell.first]) {
                    InternalT * obj2 = p_cell;
                    // std::cout << "Second: " << obj2->name() << std::endl;
                    // std::cout << "Second sbb center " << getSphereBound(obj2).center() << std::endl;
                    // std::cout << "Second sbb radius " << getSphereBound(obj2).radius() << std::endl;
                    UnorderedPair p{reinterpret_cast<size_t>(obj1), reinterpret_cast<size_t>(obj2)};
                    if (!visited_pair.count(p) && getSphereBound(obj1).boundIntersection(getSphereBound(obj2))) {
                        visited_pair.insert(p);
                        collide_pairs.emplace_back(PotentialPair{obj1, obj2});
                    }
                }
            }
        }
        return collide_pairs;
    }

private:
    void updateGridArray(InternalT *obj) {
        // ObjectHashing<T, DIM> &object = objects[idx];
        const Geometry::SphereBound<T, DIM> &sbb = getSphereBound(obj);
        GridIndex<DIM> grid_idx;
        for (int i = 0; i < DIM; ++i) {
            grid_idx(i) = int(sbb.center()(i) / grid_size(i));
        }
        // first grid is H-grid, others are P-grid
        h_cells[grid_idx].insert(obj);
        // objects[obj][grid_idx] = CellType::HCell;
        objects[obj].insert(grid_idx);
        // cell_array.emplace_back(CellHashing{GridIndexHash<DIM>{}(grid_idx), idx, CellType::HCell});
        // add P-grid
        GridIndex<DIM> grid = GridIndex<DIM>::Zero();
        addNeighbourGrid(grid_idx, sbb, grid, obj, 0);
    }
    const Geometry::SphereBound<T, DIM> &getSphereBound(InternalT *obj) const {
        return *obj->bound().template get<Geometry::SphereBound<T, DIM>>();
    }


    // void prepareDetectionGroup() {
    //     // sort array
    //     std::sort(cell_array.begin(), cell_array.end(), [this](CellHashing &left, CellHashing &right) {
    //         if (left.hash == right.hash) {
    //             // hcell < pcell
    //             return static_cast<int>(left.type) < static_cast<int>(right.type);
    //         }
    //         return left.hash < right.hash;
    //     });
    //     detection_group.clear();
    //     int start = 0;
    //     int hsize = 0;
    //     int len = 0;
    //     for (int i = 0; i < cell_array.size(); ++i) {
    //         if (i > 0 && cell_array[i].hash != cell_array[i - 1].hash) {
    //             if (hsize > 0) {
    //                 // if all pcell, no need to check
    //                 detection_group.emplace_back(GroupInfo{start, hsize, len});
    //             }
    //             start = i;
    //             len = 0;
    //             hsize = 0;
    //         } else {
    //             len++;
    //             if (i > 0 && static_cast<int>(cell_array[i].type) != static_cast<int>(cell_array[i - 1].type)) {
    //                 // hcell != pcell
    //                 hsize = i - start;
    //             }
    //         }
    //     }
    // }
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
                          GridIndex<DIM> &grid, InternalT *obj, int dim) {
        if (dim == DIM)
            return;
        for (int i = -1; i <= 1; ++i) {
            grid(dim) = grid_idx(dim) + i;
            addNeighbourGrid(grid_idx, sbb, grid, obj, dim + 1);
            if ((dim == DIM - 1) && grid != grid_idx ) {
                Geometry::AxisAlignedBound<T, DIM> aabb = getBoundBox(grid);
                if (aabb.boundIntersection(sbb)) {
                    // grid_map[grid].insert({obj, CellType::PCell});
                    // objects[obj][grid] = CellType::PCell;
                    p_cells[grid].insert(obj);
                    objects[obj].insert(grid);
                    // cell_array.emplace_back(CellHashing{GridIndexHash<DIM>{}(grid), obj_id, CellType::PCell});
                }
            }
        }
    }
    struct GridInfo {
        std::unordered_map<InternalT *, CellType> obj_type;
        std::unordered_map<CellType, std::vector<InternalT *>> cell_objs;
    };
    T max_radius;
    T epi = 1e-6;
    Grid<T, DIM> grid_size;
    // std::vector<InternalObject> objects;
    // std::unordered_map<InternalT *, int> object_offset;
    std::unordered_map<InternalT *, std::unordered_set<GridIndex<DIM>, GridIndexHash<DIM>>> objects;
    // h cells in array
    std::unordered_map<GridIndex<DIM>, std::unordered_set<InternalT *>, GridIndexHash<DIM>> h_cells;

    std::unordered_map<GridIndex<DIM>, std::unordered_set<InternalT *>, GridIndexHash<DIM>> p_cells;

    // std::vector<CellHashing> cell_array;
    // // {start, end}
    // std::vector<GroupInfo> detection_group;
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
