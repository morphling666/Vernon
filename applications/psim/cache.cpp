#include "logger/logger.h"

#include <eigen3/Eigen/Eigen>
#include <unordered_map>
#include <unordered_set>
#include <vector>
using namespace Vernon;

enum DataType { FP16, FP32 };

std::unordered_map<DataType, int> data_bytes = {{FP16, 2}, {FP32, 4}};

using TensorShape = Eigen::VectorXi;
using TensorIndex = Eigen::VectorXi;

size_t format_bytes(DataType type) { return data_bytes[type]; }
struct CacheBlock {
    struct Hash {
        size_t operator()(const CacheBlock &cache_block) {
            size_t seed = 0;
            return seed;
        }
    };
    bool operator==(const CacheBlock &cache_block) const {
        return parent_name == cache_block.parent_name && coord == cache_block.coord && shape == cache_block.shape;
    }
    TensorShape begin_dimension() const { return coord.cwiseProduct(shape); }
    TensorShape end_dimension() const { return begin_dimension() + shape; }
    size_t tensor_size() const {
        size_t size = 1;
        for (size_t i = 0; i < shape.size(); ++i) {
            size *= shape(i);
        }
        return size;
    }
    size_t tensor_bytes() const { return tensor_size() * format_bytes(data_type); }
    std::string parent_name;
    TensorIndex coord;
    TensorShape shape;
    DataType data_type;
    double weight;
    double dirty_weight;
    double time_stamp;
};

size_t linearize(const TensorIndex &coord, const TensorShape &extent_dim) {
    int dim_len = extent_dim.size();
    size_t linear_id = 0;
    for (int i = 0; i < dim_len; ++i) {
        linear_id += coord(i) * extent_dim.tail(dim_len - i - 1).prod();
    }
    return linear_id;
}

TensorIndex delinearize(size_t linear_id, const TensorShape &extent_dim) {
    int dim_len = extent_dim.size();
    TensorIndex coord(dim_len);
    for (int i = 0; i < dim_len; ++i) {
        size_t prod = extent_dim.tail(dim_len - i - 1).prod();
        coord(i) = linear_id / prod;
        linear_id %= prod;
    }
    return coord;
}

struct TensorBlock {
    std::vector<CacheBlock> cache_blocks(const TensorShape &tile_size, double ts) const {
        int dim_len = shape.size();
        std::vector<CacheBlock> blocks;
        TensorIndex index(dim_len);
        for (int i = 0; i < dim_len; ++i) {
            index(i) = std::ceil(static_cast<double>(shape(i)) / tile_size(i));
        }
        TensorIndex coord(dim_len);
        add_block(blocks, coord, tile_size, index, ts, 0);
        return blocks;
    }
    void add_block(std::vector<CacheBlock> &blocks, TensorIndex &coord, const TensorShape &tile_size,
                   const TensorIndex &index, double ts, int dim) const {
        int size = index.size();
        if (dim == size)
            return;
        for (int i = 0; i < index(dim); ++i) {
            coord(dim) = i;
            add_block(blocks, coord, tile_size, index, ts, dim + 1);
            if (dim == size - 1) {
                blocks.emplace_back(CacheBlock{name, coord, tile_size, data_type, 0, 0, ts});
            }
        }
    }
    size_t calc_block_num(const TensorShape &tile_size) const {
        int dim_len = shape.size();
        size_t num = 1;
        for (int i = 0; i < dim_len; ++i) {
            num *= std::ceil(static_cast<double>(shape(i)) / tile_size(i));
        }
        return num;
    }
    size_t linear_id(const TensorIndex &coord, const TensorShape &tile_size) const {
        int dim_len = coord.size();
        TensorShape extent_dim(dim_len);
        for (int i = 0; i < dim_len; ++i) {
            extent_dim(i) = (shape(i) + tile_size(i) - 1) / tile_size(i);
        }
        return linearize(coord, extent_dim);
    }
    size_t tensor_bytes() const { return tensor_size() * format_bytes(data_type); }
    size_t tensor_size() const {
        size_t size = 1;
        for (size_t i = 0; i < shape.size(); ++i) {
            size *= shape(i);
        }
        return size;
    }
    std::string name;
    TensorShape shape;
    DataType data_type;
};

enum WorkloadType { DRAM_READ, DRAM_WRITE, L2_READ, L2_WRITE };

class CacheMonitor {
public:
    CacheMonitor() : _workload(4, 0) {}
    double &workload(WorkloadType type) { return _workload[type]; }
    void reset() {
        for (auto &w : _workload)
            w = 0;
    }

protected:
    std::vector<double> _workload;
};

class CacheModel {
public:
    CacheModel(double capacity)
        : _monitor(nullptr), _time_stamp(0), _dirty_bytes(0), _cur_bytes(0), _capacity(capacity) {}
    void set_monitor(CacheMonitor *monitor) { _monitor = monitor; }
    void allocate_tensor(const TensorBlock &tensor, double hit_bytes) {
        tensor_map[tensor.name] = tensor;
        tensor_in_cache[tensor.name] = tensor.cache_blocks(tensor.shape, _time_stamp);
        tensor_in_cache[tensor.name][0].weight = hit_bytes / tensor.tensor_bytes();
        _cur_bytes += hit_bytes;
    }
    void access_with_tile_shape(const std::string &tensor_name, const TensorShape &tile_shape) {
        TensorBlock &tensor = tensor_map[tensor_name];
        // if new access pattern is more fine-grained, use new tile shape and update all data structure
        if (tensor.calc_block_num(tile_shape) > tensor_in_cache[tensor.name].size()) {
            std::vector<CacheBlock> cache_blocks = tensor.cache_blocks(tile_shape, _time_stamp);
            cacheblock_projection(tensor.name, tensor_in_cache[tensor.name], cache_blocks);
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
    void deallocate_tensor(const std::string &tensor_name) {
        tensor_map.erase(tensor_name);
        tensor_in_cache.erase(tensor_name);
    }
    void load(const std::string &tensor_name, const TensorShape &tile_size, const TensorIndex &coord) {
        access_with_tile_shape(tensor_name, tile_size);
        int linear_id = tensor_map[tensor_name].linear_id(coord, tile_size);
        CacheBlock &cache_block = tensor_in_cache[tensor_name][linear_id];
        double weight = tensor_in_cache[tensor_name][linear_id].weight;
        size_t tile_bytes = tile_size.prod() * format_bytes(tensor_map[tensor_name].data_type);
        double read_miss = (1 - weight) * tile_bytes;
        _cur_bytes += read_miss;
        _time_stamp += 1;
        tensor_in_cache[tensor_name][linear_id].time_stamp += 1;
        tensor_in_cache[tensor_name][linear_id].weight = 1;
        if (_monitor) {
            // load read miss bytes from DRAM
            _monitor->workload(DRAM_READ) = read_miss;
            _monitor->workload(L2_READ) = tile_bytes;
            if (_cur_bytes > _capacity) {
                // evict bytes from l2
                _monitor->workload(DRAM_WRITE) = _cur_bytes - _capacity;
            }
        }
        std::vector<CacheBlock *> cache_blocks = covered_cache_blocks(tensor_in_cache[tensor_name], tile_size, coord);
        for (auto &cb : cache_blocks) {
            if (lru_pos.count(cb)) {
                auto pos = lru_pos[cb];
                lru_list.erase(pos);
                lru_list.push_front(*pos);
            } else {
                lru_list.push_front(cb);
            }
        }

        LRU_update();
    }
    void store(const std::string &tensor_name, const TensorShape &tile_size, const TensorIndex &coord) {
        access_with_tile_shape(tensor_name, tile_size);
        int linear_id = tensor_map[tensor_name].linear_id(coord, tile_size);
        CacheBlock &cache_block = tensor_in_cache[tensor_name][linear_id];
        size_t tile_bytes = tile_size.prod() * format_bytes(tensor_map[tensor_name].data_type);
        double weight = tensor_in_cache[tensor_name][linear_id].weight;
        double write_miss = (1 - weight) * tile_bytes;
        _dirty_bytes += tile_bytes;
        _cur_bytes += write_miss;
        _time_stamp += 1;

        tensor_in_cache[tensor_name][linear_id].time_stamp += 1;
        tensor_in_cache[tensor_name][linear_id].weight = 1;
        tensor_in_cache[tensor_name][linear_id].dirty_weight = 1;
        if (_monitor) {
            _monitor->workload(L2_WRITE) = tile_bytes;
            if (_dirty_bytes > _dirty_threshold) {
                // evict bytes from l2 when dirty exceed threshold
                _monitor->workload(DRAM_WRITE) = _cur_bytes - _capacity;
            }
        }
        dirty_threshold_check();
        if (_monitor) {
            if (_cur_bytes > _capacity) {
                // evict bytes from l2 when bytes exceed capacity
                _monitor->workload(DRAM_WRITE) = _cur_bytes - _capacity;
            }
        }
        // update LRU cache block list
        std::vector<CacheBlock *> cache_blocks = covered_cache_blocks(tensor_in_cache[tensor_name], tile_size, coord);
        for (auto &cb : cache_blocks) {
            if (lru_pos.count(cb)) {
                auto pos = lru_pos[cb];
                lru_list.erase(pos);
                lru_list.push_front(*pos);
            } else {
                lru_list.push_front(cb);
            }
        }

        LRU_update();
        // update dirty cache block list
        for (auto &cb : cache_blocks) {
            if (dirty_pos.count(cb)) {
                auto pos = dirty_pos[cb];
                dirty_list.erase(pos);
                dirty_list.push_front(*pos);
            } else {
                dirty_list.push_front(cb);
            }
        }
    }
    void cacheblock_projection(const std::string &tensor_name, std::vector<CacheBlock> &src_cache_blocks,
                               std::vector<CacheBlock> &dst_cache_blocks) {
        TensorBlock &tensor_block = tensor_map[tensor_name];
        // get src tile shape
        // Utils::print("tensor name={}, projection from {} to {}\n", tensor_name, src_name, dst_name);
        TensorShape &src_cache_shape = src_cache_blocks[0].shape;
        // projection all dst cache block to src cache block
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
                    dst_avg_ts += bytes_in_cache_block * src_cache_blocks[linear_id_in_src].time_stamp;
                });
            cache_block.weight = dst_tensor_bytes / cache_block.tensor_bytes();
            cache_block.dirty_weight = dst_tensor_dirty_bytes / cache_block.tensor_bytes();
            cache_block.time_stamp = dst_avg_ts / dst_tensor_bytes;
            // Utils::print("weight={}, time_stamp={}\n", cache_block.weight, cache_block.time_stamp);
        }
    }
    void cache_status() {
        for (auto &layer_tensor : tensor_in_cache) {
            Utils::print("tensor name={}\n", layer_tensor.first);
            for (auto &tensor : layer_tensor.second) {
                Utils::print("cache weight={}, dirty weight={}\n", tensor.weight, tensor.dirty_weight);
                Utils::print("cache shape={}\n", tensor.shape);
                Utils::print("cache coord={}\n", tensor.coord);
            }
        }
    }
    template <typename BlockUpdateFunc>
    void recursive_update_block(TensorIndex &block_coord, const TensorIndex &begin_index, const TensorIndex &end_index,
                                int dim, BlockUpdateFunc &&func) {
        int dim_len = begin_index.size();
        if (dim == dim_len)
            return;
        for (int i = begin_index(dim); i <= end_index(dim); ++i) {
            block_coord(dim) = i;
            recursive_update_block(block_coord, begin_index, end_index, dim + 1, std::forward<BlockUpdateFunc>(func));
            if (dim == dim_len - 1) {
                std::forward<BlockUpdateFunc>(func)(block_coord);
            }
        }
    }

protected:
    std::vector<CacheBlock *> covered_cache_blocks(std::vector<CacheBlock> &ref_block, const TensorShape &tile_size,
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
        TensorIndex block_coord(dim_len);
        recursive_update_block(block_coord, begin_index, end_index, 0,
                               [&cache_blocks, &ref_block, &tile_size, this](TensorIndex &index) {
                                   TensorBlock &tensor_block = tensor_map[ref_block[0].parent_name];
                                   size_t linear_id = tensor_block.linear_id(index, tile_size);
                                   cache_blocks.emplace_back(&ref_block[linear_id]);
                               });
        return cache_blocks;
    }
    void LRU_update() {
        while (_cur_bytes > _capacity) {
            CacheBlock *cache_block = lru_list.back();
            double bytes = cache_block->weight * cache_block->tensor_bytes();
            if (_cur_bytes - bytes > _capacity) {
                // remove cache block when not enough
                lru_list.pop_back();
                cache_block->weight = 0;
                _dirty_bytes -= cache_block->dirty_weight * bytes;
                _cur_bytes -= bytes;
            } else {
                double evict_bytes = _cur_bytes - _capacity;
                cache_block->weight = (bytes - evict_bytes) / cache_block->tensor_bytes();
                _cur_bytes = _capacity;
            }
        }
    }
    void dirty_threshold_check() {
        while (_dirty_bytes > _dirty_threshold) {
            CacheBlock *cache_block = dirty_list.front();
            double bytes = cache_block->dirty_weight * cache_block->tensor_bytes();
            if (_dirty_bytes - bytes > _dirty_threshold) {
                // remove cache block when not enough
                dirty_list.pop_front();
                cache_block->weight -= cache_block->dirty_weight;
                cache_block->dirty_weight = 0;
                _dirty_bytes -= bytes;
                _cur_bytes -= bytes;
            } else {
                double evict_bytes = _dirty_threshold - _dirty_bytes;
                cache_block->weight -= evict_bytes / cache_block->tensor_bytes();
                cache_block->dirty_weight = (bytes - evict_bytes) / cache_block->tensor_bytes();
                _cur_bytes -= evict_bytes;
                _dirty_bytes -= evict_bytes;
            }
        }
    }
    // <tensor name, <layer name, CacheBlock>>
    std::unordered_map<std::string, std::vector<CacheBlock>> tensor_in_cache;
    std::unordered_map<std::string, TensorBlock> tensor_map;
    std::list<CacheBlock *> lru_list;
    std::list<CacheBlock *> dirty_list;
    using LRUTensorPos = std::list<CacheBlock *>::iterator;
    using DirtyTensorPos = std::list<CacheBlock *>::iterator;
    std::unordered_map<CacheBlock *, LRUTensorPos> lru_pos;
    std::unordered_map<CacheBlock *, DirtyTensorPos> dirty_pos;
    CacheMonitor *_monitor;
    double epsilon = 1e-10;
    double _time_stamp;
    double _dirty_bytes;
    double _dirty_threshold;
    double _cur_bytes;
    double _capacity;
};

struct LayerConfig {
    std::string name;
    std::unordered_map<std::string, TensorBlock> tensor;
    std::unordered_map<std::string, TensorShape> tile_shape;
};

class Kernel {
public:
    Kernel(CacheModel *cache_model, const LayerConfig &gemm1, const LayerConfig &gemm2)
        : _cache_model(cache_model), _gemm1(gemm1), _gemm2(gemm2) {}
    void device_code() {
        TensorIndex coord_a1(2);
        coord_a1 << 0, 0;
        TensorIndex coord_b1(2);
        coord_b1 << 2, 2;
        TensorIndex coord_c1(2);
        coord_c1 << 1, 1;
        _cache_model->load("A", _gemm1.tile_shape.at("A"), coord_a1);
        _cache_model->load("B1", _gemm1.tile_shape.at("B1"), coord_b1);
        _cache_model->store("C1", _gemm1.tile_shape.at("C1"), coord_c1);
        TensorIndex coord_a2(2);
        coord_a2 << 2, 2;
        TensorIndex coord_b2(2);
        coord_b2 << 2, 2;
        TensorIndex coord_c2(2);
        coord_c2 << 3, 3;
        _cache_model->load("A", _gemm2.tile_shape.at("A"), coord_a2);
        _cache_model->load("B2", _gemm2.tile_shape.at("B2"), coord_b2);
        _cache_model->store("C2", _gemm2.tile_shape.at("C2"), coord_c2);
    }

protected:
    CacheModel *_cache_model;
    const LayerConfig &_gemm1;
    const LayerConfig &_gemm2;
};

// gemm1: A * B1 = C1
// gemm2: A * B2 = C2

int main() {
    double capacity = 16 * 1e6;
    CacheModel cache_model(capacity);
    // gemm 1 tensors
    TensorShape A(2);
    A << 2048, 4096;
    TensorShape B1(2);
    B1 << 4096, 1024;
    TensorShape C1(2);
    C1 << 2048, 1024;
    TensorShape B2(2);
    B2 << 4096, 2048;
    TensorShape C2(2);
    C2 << 2048, 2048;
    TensorBlock A_block{"A", A, FP16};
    TensorBlock B1_block{"B1", B1, FP16};
    TensorBlock C1_block{"C1", C1, FP16};

    TensorBlock B2_block{"B2", B2, FP16};
    TensorBlock C2_block{"C2", C2, FP16};
    cache_model.allocate_tensor(A_block, 0.8 * 2048 * 4096); // 6.7
    cache_model.allocate_tensor(B1_block, 4096 * 1024);      // 4
    cache_model.allocate_tensor(C1_block, 0);                // 4.2
    // gemm 2 tensors
    cache_model.allocate_tensor(B2_block, 0.5 * 4096 * 2048); // 4.2
    cache_model.allocate_tensor(C2_block, 0);                 // 8.3
    Utils::print("import from interlayer cache\n");
    // cache_model.cache_status();
    // gemm1 config
    LayerConfig gemm1;
    gemm1.name = "gemm1";
    gemm1.tensor["A"] = A_block;
    gemm1.tensor["B1"] = B1_block;
    gemm1.tensor["C1"] = C1_block;
    gemm1.tile_shape["A"].resize(2);
    gemm1.tile_shape["A"] << 128, 64;
    gemm1.tile_shape["B1"].resize(2);
    gemm1.tile_shape["B1"] << 64, 256;
    gemm1.tile_shape["C1"].resize(2);
    gemm1.tile_shape["C1"] << 128, 256;
    // gemm 2 config
    LayerConfig gemm2;
    gemm2.name = "gemm2";
    gemm2.tensor["A"] = A_block;
    gemm2.tensor["B2"] = B2_block;
    gemm2.tensor["C2"] = C2_block;
    gemm2.tile_shape["A"].resize(2);
    gemm2.tile_shape["A"] << 256, 64;
    gemm2.tile_shape["B2"].resize(2);
    gemm2.tile_shape["B2"] << 64, 256;
    gemm2.tile_shape["C2"].resize(2);
    gemm2.tile_shape["C2"] << 256, 256;
    Utils::print("kernel init\n");
    Kernel kernel(&cache_model, gemm1, gemm2);
    // kernel.device_code();
    cache_model.cache_status();
    return 0;
}