#include "utils/graph.h"

enum WorkLoadType { DRAM_READ, MATH, DRAM_WRITE };

typedef std::unordered_map<WorkLoadType, double> Workloads;
typedef std::unordered_map<WorkLoadType, double> Resources;

class ISA {
public:
    static void TMALDG(Workloads &workload, int bytes) { workload[DRAM_READ] += bytes; }
    static void HGMMA(Workloads &workload, int macs) { workload[MATH] += macs; }
    static void TMASTG(Workloads &workload, int bytes) { workload[DRAM_WRITE] += bytes; }
};

struct BlockIdx {
    int x;
    int y;
    int z;
    int w;
};

enum PhaseStatus { PHASE_READY, PHASE_INFLIGHT, PHASE_END };
class Phase {
public:
    Phase(const std::string &name) : _name(name), is_exit(false), _priority(0) {
        enter = [&](const BlockIdx &idx) { return true; };
        exit = [&](const BlockIdx &idx) { return true; };
    }
    int priority() { return _priority; }
    const std::string &name() { return _name; }
    PhaseStatus status() const { return _status; }
    void setStatus(PhaseStatus status) { _status = status; }
    BlockIdx blockIdx() const { return block_idx; }
    void setBlockIdx(const BlockIdx &idx) { block_idx = idx; }
    Workloads &workloads() { return _workloads; }
    void pipeExit() { is_exit = true; }
    bool shouldExit() { return is_exit; }
    std::function<bool(const BlockIdx &idx)> enter;
    std::function<bool(const BlockIdx &idx)> exit;

protected:
    BlockIdx block_idx;
    int _priority;
    Workloads _workloads;
    PhaseStatus _status;
    const std::string _name;
    int virtual_pipe_id;
    bool is_exit;
};

class PhaseGraph {
public:
    PhaseGraph() {}
    template <typename PhaseType, typename... Args> void buildPhase(Args &&...args) {
        std::shared_ptr<PhaseType> phase = std::make_shared<PhaseType>(std::forward<Args>(args)...);
        phase_map[phase->name()] = phase;
        graph.addNode(phase->name());
    }
    void addDependency(const std::string &src_name, const std::string &dst_name) { graph.addEdge(src_name, dst_name); }
    std::vector<std::shared_ptr<Phase>> getReadyPhase() {
        std::vector<std::shared_ptr<Phase>> phases;
        for (auto &node : graph.nodes()) {
            if (node.second->in_degree == 0 && phase_map[node.second->identifier]->status() == PHASE_READY) {
                phases.emplace_back(phase_map[node.second->identifier]);
            }
        }
        return phases;
    }
    void deletePhase(const std::shared_ptr<Phase> &phase) {
        graph.deleteNode(phase->name());
        // phase_map.erase(phase->name());
    }
    bool isEmpty() { return graph.nodes().size() ? false : true; }
    std::shared_ptr<Phase> &getPhase(const std::string &name) { return phase_map[name]; }
    void printGraph() { graph.printGraph(); }

protected:
    std::unordered_map<std::string, std::shared_ptr<Phase>> phase_map;
    Vernon::Utils::DirectedGraph<std::string> graph;
};
struct GemmSize {
    int m;
    int n;
    int k;
};

struct TileSize {
    int tile_m;
    int tile_n;
    int tile_k;
};

struct KernelConfig {
    GemmSize gemm_size;
    TileSize tile_size;
};

class DMAPhase : public Phase {
public:
    DMAPhase(const std::string &name, int load_bytes) : Phase(name), _load_bytes(load_bytes) {
        ISA::TMALDG(_workloads, _load_bytes);
    }

protected:
    int _load_bytes;
};

class MMAPhase : public Phase {
public:
    MMAPhase(const std::string &name, int macs) : Phase(name), _macs(macs) { ISA::HGMMA(_workloads, _macs); }

protected:
    int _macs;
};

class EpilogPhase : public Phase {
public:
    EpilogPhase(const std::string &name, int store_bytes) : Phase(name), _store_bytes(store_bytes) {
        ISA::TMASTG(_workloads, _store_bytes);
    }

protected:
    int _store_bytes;
};

class TestKernel {
public:
    TestKernel(const KernelConfig &config) : _config(config) {
        total_tile_num =
            (config.gemm_size.m / config.tile_size.tile_m) * (config.gemm_size.n / config.tile_size.tile_n);
    }
    void kernelLaunch(PhaseGraph &graph) {
        int load_tile_bytes = _config.tile_size.tile_k * (_config.tile_size.tile_m + _config.tile_size.tile_n);
        int k_iter = _config.gemm_size.k / _config.tile_size.tile_k;
        int macs = _config.tile_size.tile_m * _config.tile_size.tile_n;
        int store_bytes = _config.tile_size.tile_m * _config.tile_size.tile_n;
        for (int i = 0; i < total_tile_num; ++i) {
            for (int k = 0; k < k_iter; ++k) {
                graph.buildPhase<DMAPhase>("dma_" + std::to_string(i) + "_" + std::to_string(k), load_tile_bytes);
                graph.buildPhase<DMAPhase>("mma_" + std::to_string(i) + "_" + std::to_string(k), macs);
                graph.addDependency("dma_" + std::to_string(i) + "_" + std::to_string(k),
                                    "mma_" + std::to_string(i) + "_" + std::to_string(k));
                graph.getPhase("dma_" + std::to_string(i) + "_" + std::to_string(k))->enter =
                    [i, k, &graph](const BlockIdx &idx) {
                        bool same_cta = true;
                        if (k > 0) {
                            std::shared_ptr<Phase> phase =
                                graph.getPhase("dma_" + std::to_string(i) + "_" + std::to_string(k - 1));
                            same_cta = phase->blockIdx().x == idx.x && phase->blockIdx().y == idx.y &&
                                       phase->blockIdx().z == idx.z;
                        }
                        return same_cta && idx.w == 0;
                    };
                graph.getPhase("mma_" + std::to_string(i) + "_" + std::to_string(k))->enter = [i, k, &graph](
                                                                                                  const BlockIdx &idx) {
                    std::shared_ptr<Phase> phase = graph.getPhase("dma_" + std::to_string(i) + "_" + std::to_string(k));
                    bool same_cta =
                        phase->blockIdx().x == idx.x && phase->blockIdx().y == idx.y && phase->blockIdx().z == idx.z;
                    return same_cta && idx.w != 0;
                };
                if (k) {
                    graph.addDependency("dma_" + std::to_string(i) + "_" + std::to_string(k - 1),
                                        "dma_" + std::to_string(i) + "_" + std::to_string(k));
                    graph.addDependency("mma_" + std::to_string(i) + "_" + std::to_string(k - 1),
                                        "mma_" + std::to_string(i) + "_" + std::to_string(k));
                }
            }
            graph.buildPhase<DMAPhase>("epilog_" + std::to_string(i), store_bytes);
            graph.getPhase("epilog_" + std::to_string(i))->enter = [i, k_iter, &graph](const BlockIdx &idx) {
                std::shared_ptr<Phase> phase =
                    graph.getPhase("mma_" + std::to_string(i) + "_" + std::to_string(k_iter - 1));
                bool same_cta =
                    phase->blockIdx().x == idx.x && phase->blockIdx().y == idx.y && phase->blockIdx().z == idx.z;
                return same_cta && idx.w == phase->blockIdx().w;
            };
            graph.addDependency("mma_" + std::to_string(i) + "_" + std::to_string(k_iter - 1),
                                "epilog_" + std::to_string(i));
        }
    }

protected:
    int total_tile_num;
    KernelConfig _config;
};

struct Pipe {
    Pipe() : is_free(true) {}
    void registerPhase(const std::shared_ptr<Phase> &p) {
        phase = p;
        remain = p->workloads();
        is_free = false;
        p->setBlockIdx(idx);
    }
    void launchPhase() {
        double max_time = 0;
        for (auto &w : remain) {
            if (w.second / resources[w.first] > max_time)
                max_time = w.second / resources[w.first];
        }
        time_cost = max_time;
    }
    void step(double time) {
        if (time >= time_cost) {
            release();
            return;
        }
        for (auto &w : remain) {
            double consume = time * resources[w.first];
            if (w.second <= consume)
                remain[w.first] = 0;
            else
                remain[w.first] -= consume;
        }
    }
    void release() { is_free = true; }
    void printWorkload() {
        for (auto &w : remain) {
            std::cout << "resource name: " << w.first << std::endl;
            std::cout << "resource name: " << w.second << std::endl;
        }
    }
    double time_cost;
    bool is_free;
    std::shared_ptr<Phase> phase;
    Resources resources;
    Workloads remain;
    BlockIdx idx;
};

struct SM {
    SM(int pipes_no = 3) { pipes.resize(pipes_no); }
    void assignPipeId() {
        for (int i = 0; i < pipes.size(); ++i) {
            pipes[i].idx.x = id;
            pipes[i].idx.y = 0;
            pipes[i].idx.z = 0;
            pipes[i].idx.w = i;
        }
    }
    void allocateResource() {
        Workloads workloads;
        for (auto &p : pipes) {
            for (auto &w : p.remain) {
                workloads[w.first] += w.second;
            }
        }
        for (auto &p : pipes) {
            for (auto &w : p.remain) {
                double ratio = w.second / workloads[w.first];
                p.resources[w.first] = ratio * resources[w.first];
            }
        }
    }
    void step(double time) {
        for (auto &p : pipes) {
            if (!p.is_free) {
                p.step(time);
            }
        }
    }
    std::vector<Pipe> pipes;
    Resources resources;
    int id;
};

class GPU {
public:
    GPU(int sm_no) {
        resources[DRAM_READ] = 10000;
        resources[MATH] = 10000;
        resources[DRAM_WRITE] = 10000;
        int index = 0;
        sms.resize(sm_no);
        for (auto &sm : sms) {
            sm.id = index++;
            sm.assignPipeId();
            sm.resources[DRAM_READ] = resources[DRAM_READ] / sm_no;
            sm.resources[MATH] = resources[MATH] / sm_no;
            sm.resources[DRAM_WRITE] = resources[DRAM_WRITE] / sm_no;
        }
    }
    std::vector<Pipe *> getFreePipe() {
        std::vector<Pipe *> pipes;
        for (auto &sm : sms) {
            for (auto &p : sm.pipes) {
                if (p.is_free) {
                    pipes.emplace_back(&p);
                }
            }
        }
        return pipes;
    }
    void allocateResource() {
        for (auto &sm : sms) {
            sm.allocateResource();
        }
    }
    double launch() {
        double min_cost = 10000;
        for (auto &sm : sms) {
            for (auto &p : sm.pipes) {
                if (!p.is_free) {
                    p.launchPhase();
                    if (p.time_cost < min_cost)
                        min_cost = p.time_cost;
                }
            }
        }
        return min_cost;
    }
    void step(double time) {
        for (auto &sm : sms) {
            sm.step(time);
        }
    }
    std::vector<SM> sms;
    Resources resources;
};

class GPUProfiler {
public:
    GPUProfiler(const GPU &gpu, const TestKernel &kernel) : _gpu(gpu), _kernel(kernel) {}
    double exec() {
        PhaseGraph graph;
        _kernel.kernelLaunch(graph);
        double time = 0;
        while (!graph.isEmpty()) {
            std::vector<std::shared_ptr<Phase>> ready_phase = graph.getReadyPhase();
            std::vector<Pipe *> free_pipes = _gpu.getFreePipe();
            std::cout << "start schedule:" << std::endl;
            for (int i = 0; i < ready_phase.size(); ++i) {
                for (int j = 0; j < free_pipes.size(); ++j) {
                    if (free_pipes[j]->is_free && ready_phase[i]->enter(free_pipes[j]->idx)) {
                        std::cout << "schedule " << ready_phase[i]->name() << " on x=" << free_pipes[j]->idx.x
                                  << ",y=" << free_pipes[j]->idx.y << ",z=" << free_pipes[j]->idx.z
                                  << ",w=" << free_pipes[j]->idx.w << std::endl;
                        free_pipes[j]->registerPhase(ready_phase[i]);
                        break;
                    }
                }
            }
            _gpu.allocateResource();
            double min_cost = _gpu.launch();
            _gpu.step(min_cost);
            time += min_cost;
            for (auto &p : free_pipes) {
                if (p->is_free && p->phase) {
                    graph.deletePhase(p->phase);
                    p->phase = nullptr;
                } else if (!p->is_free && p->phase) {
                    p->phase->setStatus(PHASE_INFLIGHT);
                }
            }
        }
        return time;
    }

protected:
    GPU _gpu;
    TestKernel _kernel;
};

int main() {
    GPU gpu(10);
    KernelConfig config;
    // config.gemm_size.m = 1024;
    // config.gemm_size.n = 512;
    // config.gemm_size.k = 1024;
    config.gemm_size.m = 256;
    config.gemm_size.n = 256;
    config.gemm_size.k = 128;
    config.tile_size.tile_m = 128;
    config.tile_size.tile_n = 128;
    config.tile_size.tile_k = 64;
    GPUProfiler profiler(gpu, TestKernel(config));
    double sim_time = profiler.exec();
    std::cout << "sim time=" << sim_time << std::endl;
    return 0;
}