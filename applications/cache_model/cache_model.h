#include "logger/logger.h"

#include <Eigen/Eigen>
#include <unordered_map>
#include <unordered_set>
#include <vector>
using namespace vernon;

enum DataType { FP16, FP32 };

inline constexpr double operator""_MB(long double value) { return value * (1 << 20); }

inline constexpr double operator""_MB(unsigned long long value) { return value * (1 << 20); }

inline constexpr double operator""_KB(long double value) { return value * (1 << 10); }

inline constexpr double operator""_KB(unsigned long long value) { return value * (1 << 10); }

inline std::unordered_map<DataType, int> data_bytes = {{FP16, 2}, {FP32, 4}};

using Capacity = double;

using TensorShape = Eigen::VectorXi;
using TensorIndex = Eigen::VectorXi;

inline size_t format_bytes(DataType type) { return data_bytes[type]; }

struct CacheBlock {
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

inline size_t linearize(const TensorIndex &coord, const TensorShape &extent_dim) {
    int dim_len = extent_dim.size();
    size_t linear_id = 0;
    for (int i = 0; i < dim_len; ++i) {
        linear_id += coord(i) * extent_dim.tail(dim_len - i - 1).prod();
    }
    return linear_id;
}

inline TensorIndex delinearize(size_t linear_id, const TensorShape &extent_dim) {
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

struct CoveredSpace {
    // CacheBlock *block;
    size_t block_id;
    TensorShape begin_dim;
    TensorShape extent_dim;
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

struct CacheBlockInfo {
    struct Hash {
        size_t operator()(const CacheBlockInfo &cache_block) const {
            size_t seed = 0;
            seed ^= std::hash<std::string>()(cache_block.name);
            seed ^= std::hash<size_t>()(cache_block.block_id);
            for (int i = 0; i < cache_block.shape.size(); ++i)
                seed ^= std::hash<int>()(cache_block.shape(i));
            return seed;
        }
    };
    bool operator==(const CacheBlockInfo &cache_block) const {
        return name == cache_block.name && block_id == cache_block.block_id && shape == cache_block.shape;
    }
    std::string name;
    size_t block_id;
    TensorShape shape;
};

class CacheModel {
public:
    CacheModel(Capacity capacity, double dirty_threshold)
        : _monitor(nullptr), _time_stamp(0), _dirty_bytes(0), _cur_bytes(0), _dirty_threshold(dirty_threshold),
          _capacity(capacity) {}
    void set_monitor(CacheMonitor *monitor) { _monitor = monitor; }
    void allocate_tensor(const TensorBlock &tensor, double hit_bytes) {
        tensor_map[tensor.name] = tensor;
        tensor_in_cache[tensor.name] = tensor.cache_blocks(tensor.shape, _time_stamp);
        tensor_in_cache[tensor.name][0].weight = hit_bytes / tensor.tensor_bytes();
        if (hit_bytes > 0) {
            _cur_bytes += hit_bytes;
            LRUTensorPos pos = lru_list.insert(lru_list.end(), CacheBlockInfo{tensor.name, 0, tensor.shape});
            lru_pos[CacheBlockInfo{tensor.name, 0, tensor.shape}] = pos;
        }
    }
    /// \brief judge whether cache block should be more fine grained
    bool should_subdivide(const TensorBlock &tensor, const TensorShape &tile_shape) const {
        return tensor.calc_block_num(tile_shape) > tensor_in_cache.at(tensor.name).size();
    }
    /// \brief update cache block size if necessary
    /// \param tensor_name: accessed tensor name
    /// \param tile_shape: accessed with tile shape
    void access_with_tile_shape(const std::string &tensor_name, const TensorShape &tile_shape);
    /// \brief force change the cache block size
    /// \param tensor_name: accessed tensor name
    /// \param tile_shape: accessed with tile shape
    void projection_to_tile_shape(const std::string &tensor_name, const TensorShape &tile_shape);

    void deallocate_tensor(const std::string &tensor_name) {
        tensor_map.erase(tensor_name);
        tensor_in_cache.erase(tensor_name);
    }
    void load(const std::string &tensor_name, const TensorShape &tile_size, const TensorIndex &coord, double ts) {
        std::vector<CoveredSpace> cache_blocks = covered_cache_blocks(tensor_in_cache[tensor_name], tile_size, coord);
        double read_miss = 0;
        double read_hit = 0;
        double cur_ts = ts;
        if (ts < 0) {
            cur_ts = _time_stamp;
            _time_stamp += 1;
        }

        for (auto &cb : cache_blocks) {
            // update lru list
            CacheBlockInfo blk_info{tensor_name, cb.block_id, tensor_in_cache[tensor_name][cb.block_id].shape};
            CacheBlock &cache_block = tensor_in_cache[tensor_name][cb.block_id];
            if (lru_pos.count(blk_info)) {
                auto pos = lru_pos[blk_info];
                lru_list.erase(pos);
            }
            lru_list.push_front(blk_info);
            lru_pos[blk_info] = lru_list.begin();
            // update covered cache block
            size_t extent_bytes = cb.extent_dim.prod() * format_bytes(tensor_map[tensor_name].data_type);
            read_miss += (1.0 - cache_block.weight) * extent_bytes;
            read_hit += cache_block.weight * extent_bytes;
            size_t cache_full_bytes = cache_block.tensor_bytes();
            cache_block.weight =
                static_cast<double>((cache_full_bytes - extent_bytes) * cache_block.weight + extent_bytes) /
                cache_full_bytes;
            cache_block.time_stamp += 1;
        }
        _cur_bytes += read_miss;
        utils::println("read miss={}, read_hit={}", read_miss, read_hit);
    }
    void load(const std::string &tensor_name, const TensorShape &tile_size, const TensorIndex &coord) {
        // update grid, lru and dirty blocks
        access_with_tile_shape(tensor_name, tile_size);

        std::vector<CoveredSpace> cache_blocks = covered_cache_blocks(tensor_in_cache[tensor_name], tile_size, coord);
        double read_miss = 0;
        double read_hit = 0;
        _time_stamp += 1;

        for (auto &cb : cache_blocks) {
            // update lru list
            CacheBlockInfo blk_info{tensor_name, cb.block_id, tensor_in_cache[tensor_name][cb.block_id].shape};
            CacheBlock &cache_block = tensor_in_cache[tensor_name][cb.block_id];
            if (lru_pos.count(blk_info)) {
                auto pos = lru_pos[blk_info];
                lru_list.erase(pos);
            }
            lru_list.push_front(blk_info);
            lru_pos[blk_info] = lru_list.begin();
            // update covered cache block
            size_t extent_bytes = cb.extent_dim.prod() * format_bytes(tensor_map[tensor_name].data_type);
            read_miss += (1.0 - cache_block.weight) * extent_bytes;
            read_hit += cache_block.weight * extent_bytes;
            size_t cache_full_bytes = cache_block.tensor_bytes();
            cache_block.weight =
                static_cast<double>((cache_full_bytes - extent_bytes) * cache_block.weight + extent_bytes) /
                cache_full_bytes;
            cache_block.time_stamp += 1;
        }
        _cur_bytes += read_miss;
        utils::println("read miss={}, read_hit={}", read_miss, read_hit);

        size_t tile_bytes = tile_size.prod() * format_bytes(tensor_map[tensor_name].data_type);
        if (_monitor) {
            // load read miss bytes from DRAM
            _monitor->workload(DRAM_READ) = read_miss;
            _monitor->workload(L2_READ) = tile_bytes;
            if (_cur_bytes > _capacity) {
                // evict bytes from l2
                _monitor->workload(DRAM_WRITE) = _cur_bytes - _capacity;
            }
        }
        LRU_update();
    }
    void store(const std::string &tensor_name, const TensorShape &tile_size, const TensorIndex &coord) {
        access_with_tile_shape(tensor_name, tile_size);

        std::vector<CoveredSpace> cache_blocks = covered_cache_blocks(tensor_in_cache[tensor_name], tile_size, coord);
        double write_miss = 0;
        double write_hit = 0;
        // access may hit multiple grid, update dirty cache block list
        for (auto &cb : cache_blocks) {
            // update dirty list
            CacheBlockInfo blk_info{tensor_name, cb.block_id, tensor_in_cache[tensor_name][cb.block_id].shape};
            CacheBlock &cache_block = tensor_in_cache[tensor_name][cb.block_id];
            if (dirty_pos.count(blk_info)) {
                auto pos = dirty_pos[blk_info];
                dirty_list.erase(pos);
            }
            dirty_list.push_front(blk_info);
            dirty_pos[blk_info] = dirty_list.begin();
            // update lru list
            if (lru_pos.count(blk_info)) {
                auto pos = lru_pos[blk_info];
                lru_list.erase(pos);
            }
            lru_list.push_front(blk_info);
            lru_pos[blk_info] = lru_list.begin();
            // update cache block
            size_t extent_bytes = cb.extent_dim.prod() * format_bytes(tensor_map[tensor_name].data_type);
            write_miss += (1.0 - cache_block.weight) * extent_bytes;
            write_hit += cache_block.weight * extent_bytes;
            size_t cache_full_bytes = cache_block.tensor_bytes();
            cache_block.weight =
                static_cast<double>((cache_full_bytes - extent_bytes) * cache_block.weight + extent_bytes) /
                cache_full_bytes;
            cache_block.dirty_weight =
                static_cast<double>((cache_full_bytes - extent_bytes) * cache_block.dirty_weight + extent_bytes) /
                cache_full_bytes;
            cache_block.time_stamp += 1;
        }

        utils::println("write miss={}, write hit={}", write_miss, write_hit);
        size_t tile_bytes = tile_size.prod() * format_bytes(tensor_map[tensor_name].data_type);

        _dirty_bytes += tile_bytes;
        _cur_bytes += write_miss;
        _time_stamp += 1;

        if (_monitor) {
            _monitor->workload(L2_WRITE) = tile_bytes;
            if (_dirty_bytes > _dirty_threshold) {
                // evict bytes from l2 when dirty exceed threshold
                _monitor->workload(DRAM_WRITE) = _dirty_bytes - _dirty_threshold;
            }
        }
        // evict dirty bytes if exceed the dirty_threshold
        evict_dirty_bytes();

        if (_monitor) {
            if (_cur_bytes > _capacity) {
                // evict bytes from l2 when bytes exceed capacity
                _monitor->workload(DRAM_WRITE) = _cur_bytes - _capacity;
            }
        }
        // evict bytes if exceed the capacity, remove the least used data
        LRU_update();
    }
    /// \brief projection cache blocks from src cache blocks to dst cache blocks
    void cacheblock_projection(const TensorBlock &tensor_block, std::vector<CacheBlock> &src_cache_blocks,
                               std::vector<CacheBlock> &dst_cache_blocks);

    void cache_status() {
        for (auto &layer_tensor : tensor_in_cache) {
            utils::println("tensor name={}", layer_tensor.first);
            for (auto &tensor : layer_tensor.second) {
                utils::println("cache weight={}, dirty weight={}, ts={}", tensor.weight, tensor.dirty_weight,
                               tensor.time_stamp);
                utils::println("cache shape={}", tensor.shape);
                utils::println("cache coord={}", tensor.coord);
            }
            utils::println("======================");
        }
    }
    void print_lru_list();
    void print_dirty_list();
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
    /// \brief calculate tile size, coord occupy how many cache blocks
    /// \param ref_block: reference cache blocks
    /// \param tile_size: tile size which occupy cache blocks
    /// \param coord: tile coord which occupy cache blocks
    std::vector<CoveredSpace> covered_cache_blocks(std::vector<CacheBlock> &ref_block, const TensorShape &tile_size,
                                                   const TensorIndex &coord);
    void LRU_update() {
        while (_cur_bytes > _capacity) {
            CacheBlockInfo &block_info = lru_list.back();
            CacheBlock &cache_block = tensor_in_cache[block_info.name][block_info.block_id];
            double bytes = cache_block.weight * cache_block.tensor_bytes();
            double block_dirty_bytes = cache_block.dirty_weight * cache_block.tensor_bytes();
            if (_cur_bytes - bytes > _capacity) {
                // remove cache block when not enough
                lru_pos.erase(block_info);
                lru_list.pop_back();
                if (dirty_pos.count(block_info)) {
                    auto pos = dirty_pos[block_info];
                    dirty_list.erase(pos);
                    dirty_pos.erase(block_info);
                }
                cache_block.weight = 0;
                cache_block.dirty_weight = 0;
                _dirty_bytes -= cache_block.dirty_weight * bytes;
                _cur_bytes -= bytes;
                // utils::println("1 cur_bytes={}, weight={}", _cur_bytes, cache_block.weight);
            } else {
                double evict_bytes = _cur_bytes - _capacity;
                cache_block.weight = (bytes - evict_bytes) / cache_block.tensor_bytes();
                _dirty_bytes -= cache_block.dirty_weight * evict_bytes;
                cache_block.dirty_weight =
                    (block_dirty_bytes - cache_block.dirty_weight * evict_bytes) / cache_block.tensor_bytes();
                _cur_bytes = _capacity;
                // utils::println("2 cur_bytes={}, weight={}", _cur_bytes, cache_block.weight);
            }
        }
    }
    void evict_dirty_bytes() {
        while (_dirty_bytes > _dirty_threshold) {
            CacheBlockInfo &block_info = dirty_list.back();
            CacheBlock &cache_block = tensor_in_cache[block_info.name][block_info.block_id];
            double bytes = cache_block.weight * cache_block.tensor_bytes();
            double block_dirty_bytes = cache_block.dirty_weight * cache_block.tensor_bytes();
            if (_dirty_bytes - block_dirty_bytes > _dirty_threshold) {
                // remove cache block when not enough
                dirty_pos.erase(block_info);
                dirty_list.pop_back();
                if (lru_pos.count(block_info)) {
                    auto pos = lru_pos[block_info];
                    lru_list.erase(pos);
                    lru_pos.erase(block_info);
                }
                cache_block.weight -= cache_block.dirty_weight;
                cache_block.dirty_weight = 0;
                _dirty_bytes -= block_dirty_bytes;
                _cur_bytes -= block_dirty_bytes;
            } else {
                double evict_bytes = _dirty_bytes - _dirty_threshold;
                cache_block.weight -= evict_bytes / cache_block.tensor_bytes();
                cache_block.dirty_weight = (block_dirty_bytes - evict_bytes) / cache_block.tensor_bytes();
                _cur_bytes -= evict_bytes;
                _dirty_bytes -= evict_bytes;
            }
        }
    }

private:
    // <tensor name, std::vector<CacheBlock>>
    std::unordered_map<std::string, std::vector<CacheBlock>> tensor_in_cache;
    // <tensor name, full tensor info>
    std::unordered_map<std::string, TensorBlock> tensor_map;
    std::list<CacheBlockInfo> lru_list;
    std::list<CacheBlockInfo> dirty_list;
    using LRUTensorPos = std::list<CacheBlockInfo>::iterator;
    using DirtyTensorPos = std::list<CacheBlockInfo>::iterator;
    std::unordered_map<CacheBlockInfo, LRUTensorPos, CacheBlockInfo::Hash> lru_pos;
    std::unordered_map<CacheBlockInfo, DirtyTensorPos, CacheBlockInfo::Hash> dirty_pos;
    CacheMonitor *_monitor;
    double epsilon = 1e-10;
    double _time_stamp;
    double _dirty_bytes;
    double _dirty_threshold;
    double _cur_bytes;
    double _capacity;
};
