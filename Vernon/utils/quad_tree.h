#ifndef VERNON_QUAD_TREE_H
#define VERNON_QUAD_TREE_H

#include "types.h"
#include <algorithm>
#include <iostream>
#include <unordered_map>
#include <vector>

namespace vernon::utils {

enum class QuadNodeState : u8 { Invalid, Active, InActive };

struct QuadNodeIndex {
    u32 lod{0};
    u32 u_idx{0};
    u32 v_idx{0};
};

template <typename DT> struct QuadNode {
    QuadNodeIndex index;
    QuadNodeState state{QuadNodeState::Invalid};
    DT data;
};

/// \brief max node will be \sum_{i}{4^i} = (4^{lod}-1)/3
/// Then each node in LOD L is assigned an id: id = base_offset[L] + idx, idx = 0...4^L-1
template <typename DT> class QuadTree {
public:
    QuadTree(u32 lod_num) {
        base_offset_.resize(lod_num);
        base_offset_[0] = 0;
        for (u32 i = 1; i < lod_num; ++i) {
            base_offset_[i] = base_offset_[i - 1] + (1ULL << (i << 1));
        }
    }
    u64 size() const { return nodes_.size(); }

    u32 lodNum() const { return base_offset_.size(); }
    const QuadNode<DT> &root() const { return nodes_.at(0); }

    const QuadNode<DT> &node(const QuadNodeIndex &index) const { return nodes_.at(indexToFlattenId(index)); }

    bool hasNode(const QuadNodeIndex &index) const { return nodes_.count(indexToFlattenId(index)); }

    DT &getNodeData(const QuadNodeIndex &index) { return nodes_[indexToFlattenId(index)].data; }

    const QuadNode<DT> &insert(const QuadNodeIndex &index, DT data, QuadNodeState state = QuadNodeState::Active) {
        u64 flatten_id = indexToFlattenId(index);
        nodes_[flatten_id].index = index;
        nodes_[flatten_id].state = state;
        nodes_[flatten_id].data = std::move(data);
        return nodes_[flatten_id];
    }

    void erase(const QuadNodeIndex &index) { nodes_.erase(indexToFlattenId(index)); }

    std::vector<QuadNodeIndex> children(const QuadNodeIndex &index) const {
        std::vector<QuadNodeIndex> result;

        // No children if already last LOD
        if (index.lod + 1 >= lodNum()) {
            return result; // return default-initialized indices (lod=0,m=0,n=0)
        }
        result.resize(4);
        u32 child_lod = index.lod + 1;
        u32 base_u = index.u_idx << 1;
        u32 base_v = index.v_idx << 1;

        result[0] = {child_lod, base_u, base_v};
        result[1] = {child_lod, base_u, base_v + 1};
        result[2] = {child_lod, base_u + 1, base_v};
        result[3] = {child_lod, base_u + 1, base_v + 1};

        return result;
    }

    QuadNodeIndex parent(const QuadNodeIndex &index) const {
        // Root has no parent
        if (index.lod == 0) {
            return index; // or assert(false)
        }

        return QuadNodeIndex{index.lod - 1, index.u_idx >> 1, index.v_idx >> 1};
    }
    /// \brief default use column major layout
    u64 indexToFlattenId(const QuadNodeIndex &index) const {
        u64 tile_num = 1 << index.lod;
        u64 local_id = index.u_idx * tile_num + index.v_idx;
        return base_offset_[index.lod] + local_id;
    }
    QuadNodeIndex flattenIdToIndex(u64 flatten_id) const {
        if (nodes_.count(flatten_id)) {
            // fast path
            return nodes_.at(flatten_id).index;
        }
        QuadNodeIndex index;
        // 1. find lod via upper_bound
        auto iter = std::upper_bound(base_offset_.begin(), base_offset_.end(), flatten_id);

        // upper_bound returns first element > flatten_id
        // so actual lod is one step back
        index.lod = static_cast<u32>(std::distance(base_offset_.begin(), iter) - 1);

        // 2. compute local id inside this LOD
        u64 local_id = flatten_id - base_offset_[index.lod];

        // 3. decode m_idx / n_idx
        u64 tile_num = 1ULL << index.lod;
        index.u_idx = static_cast<u32>(local_id / tile_num);
        index.v_idx = static_cast<u32>(local_id % tile_num);

        return index;
    }

private:
    std::vector<u64> base_offset_;
    std::unordered_map<u64, QuadNode<DT>> nodes_;
};

} // namespace vernon::utils

#endif // VERNON_QUAD_TREE_H
