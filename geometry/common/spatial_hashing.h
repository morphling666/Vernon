#ifndef SPATIAL_HASHING_H
#define SPATIAL_HASHING_H

#include <eigen3/Eigen/Eigen>
#include <unordered_map>
#include <unordered_set>

#include "boundbox.h"

namespace Vernon {

class IntersectionHelper {
public:
    template <typename T, int DIM>
    static bool intersect(const Geometry::SphereBoundBox<T, DIM> &sbb, const Geometry::BoundBox<T, DIM> &aabb) {
        T sq_dist = 0.0;
        for (int i = 0; i < DIM; i++) {
            // for each axis count any excess distance outside box extents
            T v = sbb.centroid[i];
            if (v < aabb.minVertex(i))
                sq_dist += (aabb.minVertex[i] - v) * (aabb.minVertex[i] - v);
            if (v > aabb.maxVertex(i))
                sq_dist += (v - aabb.maxVertex(i)) * (v - aabb.maxVertex(i));
        }
        // Sphere and AABB intersect if the (squared) distance between them is
        // less than the (squared) sphere radius.
        return sq_dist <= sbb.radius() * sbb.radius();
    }
    template <typename T, int DIM>
    static bool intersect(const Geometry::BoundBox<T, DIM> &aabb1, const Geometry::BoundBox<T, DIM> &aabb2) {
        bool res = true;
        for (int i = 0; i < DIM; ++i) {
            res = res && (aabb1.minVertex(i) <= aabb2.maxVertex(i) && aabb1.maxVertex(i) >= aabb2.minVertex(i));
        }
        return res;
    }
    template <typename T, int DIM>
    static bool intersect(const Geometry::SphereBoundBox<T, DIM> &sbb1, const Geometry::SphereBoundBox<T, DIM> &sbb2) {
        return (sbb1.centroid - sbb2.centroid).norm() < (sbb1.radius() + sbb2.radius());
    }
};

template <int DIM = 2> struct GridIndexHash {
    std::size_t operator()(const Eigen::Vector<int, DIM> &v) const {
        std::size_t hash_val = 0;
        for (int i = 0; i < DIM; ++i) {
            hash_val ^= std::hash<int>{}(v(i));
        }
        return hash_val;
    }
};

template <typename T, typename ObjType, int DIM = 2> class SpatialHashing {
    using GridIndex = Eigen::Vector<int, DIM>;
    using Grid = Eigen::Vector<T, DIM>;

public:
    SpatialHashing() : pass_num(2 << DIM) { grid_size = Grid::Ones(); }
    SpatialHashing(const Grid &size) : pass_num(2 << DIM) { grid_size = size; }
    template <typename IteratorType, typename ObjFunc>
    void buildSptialHashing(IteratorType begin, IteratorType end, ObjFunc &&get_obj_func) {
        T max_radius = 0;
        T epi = 1e-6;
        int idx = 0;
        for (auto it = begin; it != end; ++it, ++idx) {
            objects[idx] = std::forward<ObjFunc>(get_obj_func)(it);
            Geometry::SphereBoundBox<T, DIM> &sbb = objects[idx]->sbb;
            max_radius = max_radius > sbb.radius() ? max_radius : sbb.radius();
        }
        // make sure grid size larger than largest object
        grid_size = (max_radius + epi) * Grid::Ones();
        for (idx = 0; idx < objects.size(); ++idx) {
            updateObject(idx);
        }
    }
    Geometry::BoundBox<T, DIM> getBoundBox(const GridIndex &grid_idx) {
        Eigen::Vector<T, DIM> min_vertex;
        Eigen::Vector<T, DIM> max_vertex;
        for (int i = 0; i < DIM; ++i) {
            min_vertex(i) = grid_idx(i) * grid_size(i);
            max_vertex(i) = (grid_idx(i) + 1) * grid_size(i);
        }
        return Geometry::BoundBox<T, DIM>(min_vertex, max_vertex);
    }
    void invalidateObject(int obj_id) {
        GridIndex g_id = object_array[obj_id];
        object_array.erase(obj_id);
        grid_array[g_id].erase(obj_id);
    }
    void updateObject(int obj_id) {
        GridIndex grid_idx;
        for (int i = 0; i < DIM; ++i) {
            grid_idx(i) = int(objects[obj_id]->centroid(i) / grid_size(i));
        }
        // first grid is H-grid, others are P-grid
        object_array[obj_id].emplace_back(grid_idx);
        grid_array[grid_idx].emplace_back(obj_id);
        // add P-grid
        recursiveAddGrid(grid_idx, objects[obj_id]->sbb, obj_id, 0);
    }
    std::vector<std::pair<ObjType *, ObjType *>> broadPhaseCollision() {
        std::vector<std::pair<ObjType *, ObjType *>> collide_pairs;
        for (auto it = grid_array.begin(); it != grid_array.end(); ++it) {
            int size = it->second.size();
            for (int i = 0; i < size - 1; ++i) {
                for (int j = i + 1; j < size; ++j) {
                    if (object_array[i][0] == it->first || object_array[j][0] == it->first) {
                        if (IntersectionHelper::intersect<T, DIM>(objects[i]->sbb, objects[i]->sbb))
                            collide_pairs.emplace_back(std::pair<ObjType *, ObjType *>{objects[i], objects[j]});
                    }
                }
            }
        }
        return std::move(collide_pairs);
    }

private:
    void recursiveAddGrid(const GridIndex &grid_idx, const Geometry::SphereBoundBox<T, DIM> &sbb, int obj_id, int dim) {
        if (dim == DIM)
            return;
        for (int i = -1; i <= 1; i += 2) {
            GridIndex g_idx = grid_idx;
            g_idx(dim) += i;
            Geometry::BoundBox<T, DIM> aabb = getBoundBox(g_idx);
            if (IntersectionHelper::intersect<T, DIM>(sbb, aabb)) {
                object_array[obj_id].emplace_back(g_idx);
                grid_array[g_idx].emplace_back(obj_id);
            }
            recursiveAddGrid(g_idx, sbb, obj_id, dim + 1);
        }
    }
    Grid grid_size;
    // min idx
    GridIndex min_index;
    std::unordered_map<int, ObjType *> objects;
    std::unordered_map<int, std::vector<GridIndex>> object_array;
    std::unordered_map<GridIndex, std::vector<int>, GridIndexHash<DIM>> grid_array;
    // 0 ~ 2^dim for different pass
    std::unordered_map<GridIndex, int, GridIndexHash<DIM>> grid_type;
    int pass_num;
};

} // namespace Vernon

#endif
