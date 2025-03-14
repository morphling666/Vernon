#include "cache_model.h"

void CacheModel::access_with_tile_shape(const std::string &tensor_name, const TensorShape &tile_shape) {
    // utils::println("name={}, tile_shape={}", tensor_name, tile_shape);
    TensorBlock &tensor = tensor_map[tensor_name];
    // if new access pattern is more fine-grained, use new tile shape and update all data structure
    if (should_subdivide(tensor, tile_shape)) {
        projection_to_tile_shape(tensor_name, tile_shape);
    }
    // print_lru_list();
    // print_dirty_list();
}

void CacheModel::projection_to_tile_shape(const std::string &tensor_name, const TensorShape &tile_shape) {
    TensorBlock &tensor = tensor_map[tensor_name];

    std::vector<CacheBlock> cache_blocks = tensor.cache_blocks(tile_shape, _time_stamp);
    // update new cache blocks weight, dirty weight and time stamp
    cacheblock_projection(tensor, tensor_in_cache[tensor.name], cache_blocks);
    utils::println("cache block size={}", cache_blocks.size());
    // use new tile shape in lru and dirty list
    std::vector<CacheBlockInfo> origin_lru;
    for (auto it = lru_list.begin(); it != lru_list.end(); ++it) {
        CacheBlockInfo &origin_cb = *it;
        if (origin_cb.name == tensor_name) {
            origin_lru.emplace_back(origin_cb);
        }
    }
    std::vector<CacheBlockInfo> origin_dirty;
    for (auto it = dirty_list.begin(); it != dirty_list.end(); ++it) {
        CacheBlockInfo &origin_cb = *it;
        if (origin_cb.name == tensor_name) {
            origin_dirty.emplace_back(origin_cb);
        }
    }
    std::unordered_set<size_t> cache_set;
    std::unordered_map<CacheBlockInfo, std::list<size_t>, CacheBlockInfo::Hash> new_lru_cache_block_ids;
    int lru_len = origin_lru.size();
    for (int i = 0; i < lru_len; ++i) {
        // LRUTensorPos origin_pos = lru_pos[origin_lru[i]];
        CacheBlock &cache_block = tensor_in_cache[tensor_name][origin_lru[i].block_id];
        // utils::println("origin lru name={}, shape={}, coord={}", origin_lru[i]->parent_name, origin_lru[i]->shape,
        // origin_lru[i]->coord);
        for (auto &cb : covered_cache_blocks(cache_blocks, cache_block.shape, cache_block.coord)) {
            // utils::println("lru block id={}", cb.block_id);
            if (!cache_set.count(cb.block_id)) {
                new_lru_cache_block_ids[origin_lru[i]].push_back(cb.block_id);
                cache_set.insert(cb.block_id);
            }
        }
    }

    cache_set.clear();
    std::unordered_map<CacheBlockInfo, std::list<size_t>, CacheBlockInfo::Hash> new_dirty_cache_block_ids;
    int dirty_len = origin_dirty.size();
    for (int i = 0; i < dirty_len; ++i) {
        // LRUTensorPos origin_pos = dirty_pos[origin_dirty[i]];
        CacheBlock &cache_block = tensor_in_cache[tensor_name][origin_dirty[i].block_id];
        for (auto &cb : covered_cache_blocks(cache_blocks, cache_block.shape, cache_block.coord)) {
            // utils::println("dirty block id={}", cb.block_id);
            if (!cache_set.count(cb.block_id)) {
                new_dirty_cache_block_ids[origin_dirty[i]].push_back(cb.block_id);
                cache_set.insert(cb.block_id);
            }
        }
    }
    utils::println("2");

    for (int i = 0; i < lru_len; ++i) {
        LRUTensorPos origin_pos = lru_pos[origin_lru[i]];
        for (auto &id : new_lru_cache_block_ids[origin_lru[i]]) {
            // utils::println("cache block id={}", id);
            CacheBlockInfo cbi{tensor.name, id, cache_blocks[id].shape};
            LRUTensorPos new_pos = lru_list.insert(origin_pos, cbi);
            // utils::println("23");
            lru_pos[cbi] = new_pos;
            // utils::println("22 end");
        }
        lru_list.erase(origin_pos);
        lru_pos.erase(origin_lru[i]);
    }

    for (int i = 0; i < dirty_len; ++i) {
        LRUTensorPos origin_pos = dirty_pos[origin_dirty[i]];
        for (auto &id : new_dirty_cache_block_ids[origin_dirty[i]]) {
            CacheBlockInfo cbi{tensor.name, id, cache_blocks[id].shape};
            LRUTensorPos new_pos = dirty_list.insert(origin_pos, cbi);
            dirty_pos[cbi] = new_pos;
        }
        dirty_list.erase(origin_pos);
        dirty_pos.erase(origin_dirty[i]);
    }

    // after store origin shape and coord, change to new cache blocks
    tensor_in_cache[tensor.name] = cache_blocks;
}

void CacheModel::cacheblock_projection(const TensorBlock &tensor_block, std::vector<CacheBlock> &src_cache_blocks,
                                       std::vector<CacheBlock> &dst_cache_blocks) {
    // get src tile shape
    // utils::print("tensor name={}, projection from {} to {}\n", tensor_block.name,
    //    src_cache_blocks[0].parent_name, dst_cache_blocks[0].parent_name);
    TensorShape &src_cache_shape = src_cache_blocks[0].shape;
    // projection all dst cache block to src cache block
    utils::println("dst_cache_blocks size={}", dst_cache_blocks.size());
    for (int i = 0; i < dst_cache_blocks.size(); ++i) {
        CacheBlock &cache_block = dst_cache_blocks[i];
        TensorShape begin_dim = cache_block.begin_dimension();
        TensorShape end_dim = cache_block.end_dimension();
        int dim_len = begin_dim.size();
        TensorIndex begin_index_in_src(dim_len);
        TensorIndex end_index_in_src(dim_len);
        for (int j = 0; j < dim_len; ++j) {
            begin_index_in_src(j) = begin_dim(j) / src_cache_shape(j);
            end_index_in_src(j) = (end_dim(j) - 1) / src_cache_shape(j);
        }
        TensorIndex block_coord(dim_len);
        double dst_tensor_bytes = 0;
        double dst_tensor_dirty_bytes = 0;
        double dst_avg_ts = 0;
        // utils::print("begin index={}\n", begin_index_in_src);
        // utils::print("end index={}\n", end_index_in_src);
        recursive_update_block(block_coord, begin_index_in_src, end_index_in_src, 0,
                               [&src_cache_blocks, &tensor_block, &cache_block, &dst_tensor_bytes,
                                &dst_tensor_dirty_bytes, &dst_avg_ts, this](TensorIndex &index) {
                                   // utils::println("tensor_index={}", index);
                                   const TensorShape &src_shape = src_cache_blocks[0].shape;
                                   size_t linear_id_in_src = tensor_block.linear_id(index, src_shape);
                                   TensorShape begin_dim = cache_block.begin_dimension();
                                   TensorShape end_dim = cache_block.end_dimension();
                                   int dim_len = begin_dim.size();
                                   size_t size = 1;
                                   for (int j = 0; j < dim_len; ++j) {
                                       size_t low = std::max(index(j) * src_shape(j), begin_dim(j));
                                       size_t high = std::min((index(j) + 1) * src_shape(j), end_dim(j));
                                       size *= (high - low);
                                       // utils::print("low={}, high={}\n", low, high);
                                   }
                                   // utils::print("block_coord={}\n", block_coord);
                                   double full_cache_block_bytes =
                                       size * format_bytes(tensor_map[cache_block.parent_name].data_type);
                                   double bytes_in_cache_block =
                                       src_cache_blocks[linear_id_in_src].weight * full_cache_block_bytes;
                                   double dirty_bytes_in_cache_block =
                                       src_cache_blocks[linear_id_in_src].dirty_weight * full_cache_block_bytes;
                                   dst_tensor_bytes += bytes_in_cache_block;
                                   dst_tensor_dirty_bytes += dirty_bytes_in_cache_block;
                                   dst_avg_ts += full_cache_block_bytes * src_cache_blocks[linear_id_in_src].time_stamp;
                               });
        cache_block.weight = dst_tensor_bytes / cache_block.tensor_bytes();
        cache_block.dirty_weight = dst_tensor_dirty_bytes / cache_block.tensor_bytes();
        cache_block.time_stamp = dst_avg_ts / cache_block.tensor_bytes();
        // utils::print("tensor_bytes={}\n", cache_block.tensor_bytes());
        // utils::print("weight={}, time_stamp={}\n", cache_block.weight, cache_block.time_stamp);
    }
}

std::vector<CoveredSpace> CacheModel::covered_cache_blocks(std::vector<CacheBlock> &ref_block,
                                                           const TensorShape &tile_size, const TensorIndex &coord) {
    std::vector<CoveredSpace> cache_blocks;
    const TensorShape &src_cache_shape = ref_block[0].shape;
    TensorShape begin_dim = tile_size.cwiseProduct(coord);
    TensorShape end_dim = begin_dim + tile_size;
    int dim_len = begin_dim.size();
    TensorIndex begin_index(dim_len);
    TensorIndex end_index(dim_len);
    for (int j = 0; j < dim_len; ++j) {
        begin_index(j) = begin_dim(j) / src_cache_shape(j);
        end_index(j) = (end_dim(j) - 1) / src_cache_shape(j);
    }
    // utils::println("begin idx={}", begin_index);
    // utils::println("end idx={}", end_index);
    TensorIndex block_coord(dim_len);
    recursive_update_block(block_coord, begin_index, end_index, 0,
                           [&cache_blocks, &ref_block, &tile_size, &begin_dim, &end_dim, this](TensorIndex &index) {
                               TensorBlock &tensor_block = tensor_map[ref_block[0].parent_name];
                               size_t linear_id = tensor_block.linear_id(index, ref_block[0].shape);
                               // utils::println("shape={}", tensor_block.shape);
                               CoveredSpace space;
                               // space.block = &ref_block[linear_id];
                               space.block_id = linear_id;
                               int dim_len = begin_dim.size();
                               space.begin_dim.resize(dim_len);
                               space.extent_dim.resize(dim_len);
                               const TensorShape &src_shape = ref_block[linear_id].shape;
                               for (int j = 0; j < dim_len; ++j) {
                                   size_t low = std::max(index(j) * src_shape(j), begin_dim(j));
                                   size_t high = std::min((index(j) + 1) * src_shape(j), end_dim(j));
                                   space.begin_dim(j) = low;
                                   space.extent_dim(j) = (high - low);
                               }
                               // utils::println("index={}, linear_id={}", index, linear_id);
                               cache_blocks.emplace_back(space);
                           });
    return cache_blocks;
}

void CacheModel::print_lru_list() {
    utils::println("lru list begin =======================");
    // for (auto &cb: lru_list) {
    //     CacheBlock &cache_block = tensor_in_cache[cb.name][cb.block_id];
    //     utils::println("cache tensor name={}", cb.name);
    //     utils::println("cache shape={}", cache_block.shape);
    //     utils::println("cache coord={}", cache_block.coord);
    //     utils::println("cache weight={}", cache_block.weight);
    //     utils::println("cache dirty weight={}", cache_block.dirty_weight);
    //     utils::println("==================================");
    // }
    for (auto &cb : lru_pos) {
        utils::println("cache tensor name={}", cb.first.name);
        utils::println("cache shape={}", cb.first.shape);
        utils::println("cache id={}", cb.first.block_id);
        utils::println("==================================");
    }
    // utils::println("lru list size={}, lru pos size={}", lru_list.size(), lru_pos.size());
    // utils::println("======================================");
}

void CacheModel::print_dirty_list() {
    utils::println("dirty list begin ======================");
    for (auto &cb : dirty_list) {
        CacheBlock &cache_block = tensor_in_cache[cb.name][cb.block_id];
        utils::println("cache tensor name={}", cb.name);
        utils::println("cache shape={}", cache_block.shape);
        utils::println("cache coord={}", cache_block.coord);
        utils::println("cache weight={}", cache_block.weight);
        utils::println("cache dirty weight={}", cache_block.dirty_weight);
        utils::println("==================================");
    }
    utils::println("dirty list size={}, dirty pos size={}", dirty_list.size(), dirty_pos.size());
    utils::println("======================================");
}
