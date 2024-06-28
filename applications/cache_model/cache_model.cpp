#include "cache_model.h"

void CacheModel::access_with_tile_shape(const std::string &tensor_name, const TensorShape &tile_shape) {
    TensorBlock &tensor = tensor_map[tensor_name];
    // if new access pattern is more fine-grained, use new tile shape and update all data structure
    if (should_subdivide(tensor, tile_shape)) {
        std::vector<CacheBlock> cache_blocks = tensor.cache_blocks(tile_shape, _time_stamp);
        // update new cache blocks weight, dirty weight and time stamp
        cacheblock_projection(tensor, tensor_in_cache[tensor.name], cache_blocks);
        tensor_in_cache[tensor.name] = cache_blocks;
        // use new tile shape in lru and dirty list
        std::unordered_set<CacheBlock *> cache_set;
        int lru_len = lru_list.size();
        auto lru_iter = lru_list.begin();
        for (int i = 0; i < lru_len; ++i) {
            CacheBlock *origin_cb = *lru_iter;
            for (auto &cb : covered_cache_blocks(cache_blocks, origin_cb->shape, origin_cb->coord)) {
                if (!cache_set.count(cb)) {
                    lru_list.push_back(cb);
                    cache_set.insert(cb);
                }
            }
            lru_iter = lru_list.erase(lru_iter);
        }
        cache_set.clear();
        int dirty_len = dirty_list.size();
        auto dirty_iter = dirty_list.begin();
        for (int i = 0; i < dirty_len; ++i) {
            CacheBlock *origin_cb = *dirty_iter;
            for (auto &cb : covered_cache_blocks(cache_blocks, origin_cb->shape, origin_cb->coord)) {
                if (!cache_set.count(cb)) {
                    dirty_list.push_back(cb);
                    cache_set.insert(cb);
                }
            }
            dirty_iter = dirty_list.erase(dirty_iter);
        }
    }
}

void CacheModel::cacheblock_projection(const TensorBlock &tensor_block, std::vector<CacheBlock> &src_cache_blocks,
                            std::vector<CacheBlock> &dst_cache_blocks) {
    // get src tile shape
    // Utils::print("tensor name={}, projection from {} to {}\n", tensor_block.name,
    //    src_cache_blocks[0].parent_name, dst_cache_blocks[0].parent_name);
    TensorShape &src_cache_shape = src_cache_blocks[0].shape;
    // projection all dst cache block to src cache block
    Utils::println("dst_cache_blocks size={}", dst_cache_blocks.size());
    for (int i = 0; i < dst_cache_blocks.size(); ++i) {
        CacheBlock &cache_block = dst_cache_blocks[i];
        TensorShape begin_dim = cache_block.begin_dimension();
        TensorShape end_dim = cache_block.end_dimension();
        int dim_len = begin_dim.size();
        TensorIndex begin_index_in_src(dim_len);
        TensorIndex end_index_in_src(dim_len);
        for (int j = 0; j < dim_len; ++j) {
            begin_index_in_src(j) = begin_dim(j) / src_cache_shape(j);
            end_index_in_src(j) = end_dim(j) / src_cache_shape(j);
        }
        TensorIndex block_coord(dim_len);
        double dst_tensor_bytes = 0;
        double dst_tensor_dirty_bytes = 0;
        double dst_avg_ts = 0;
        // Utils::print("begin index={}\n", begin_index_in_src);
        // Utils::print("end index={}\n", end_index_in_src);
        recursive_update_block(
            block_coord, begin_index_in_src, end_index_in_src, 0,
            [&src_cache_blocks, &tensor_block, &cache_block, &dst_tensor_bytes, &dst_tensor_dirty_bytes,
                &dst_avg_ts, this](TensorIndex &index) {
                // Utils::println("tensor_index={}", index);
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
                    // Utils::print("low={}, high={}\n", low, high);
                }
                // Utils::print("block_coord={}\n", block_coord);
                double full_cache_block_bytes = size * format_bytes(tensor_map[cache_block.parent_name].data_type);
                double bytes_in_cache_block = src_cache_blocks[linear_id_in_src].weight * full_cache_block_bytes;
                double dirty_bytes_in_cache_block =
                    src_cache_blocks[linear_id_in_src].dirty_weight * full_cache_block_bytes;
                dst_tensor_bytes += bytes_in_cache_block;
                dst_tensor_dirty_bytes += dirty_bytes_in_cache_block;
                dst_avg_ts += full_cache_block_bytes * src_cache_blocks[linear_id_in_src].time_stamp;
            });
        cache_block.weight = dst_tensor_bytes / cache_block.tensor_bytes();
        cache_block.dirty_weight = dst_tensor_dirty_bytes / cache_block.tensor_bytes();
        cache_block.time_stamp = dst_avg_ts / cache_block.tensor_bytes();
        // Utils::print("tensor_bytes={}\n", cache_block.tensor_bytes());
        // Utils::print("weight={}, time_stamp={}\n", cache_block.weight, cache_block.time_stamp);
    }
}

std::vector<CacheBlock *> CacheModel::covered_cache_blocks(std::vector<CacheBlock> &ref_block, const TensorShape &tile_size,
                                                const TensorIndex &coord) {
    std::vector<CacheBlock *> cache_blocks;
    const TensorShape &src_cache_shape = ref_block[0].shape;
    TensorShape begin_dim = tile_size.cwiseProduct(coord);
    TensorShape end_dim = begin_dim + tile_size;
    int dim_len = begin_dim.size();
    TensorIndex begin_index(dim_len);
    TensorIndex end_index(dim_len);
    for (int j = 0; j < dim_len; ++j) {
        begin_index(j) = begin_dim(j) / src_cache_shape(j);
        end_index(j) = end_dim(j) / src_cache_shape(j);
    }
    Utils::println("begin idx={}", begin_index);
    Utils::println("end idx={}", end_index);
    TensorIndex block_coord(dim_len);
    recursive_update_block(block_coord, begin_index, end_index, 0,
                            [&cache_blocks, &ref_block, &tile_size, this](TensorIndex &index) {
                                TensorBlock &tensor_block = tensor_map[ref_block[0].parent_name];
                                size_t linear_id = tensor_block.linear_id(index, tile_size);
                                cache_blocks.emplace_back(&ref_block[linear_id]);
                            });
    return cache_blocks;
}
