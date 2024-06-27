#include "cache_model.h"
#include "arch/ui_system/application.h"

using namespace Vernon;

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

class CacheVisualizer: public Application {
public:
    CacheVisualizer(Capacity capacity): Application("Cache Model", 1280, 980), cache_model(capacity, 1_MB) {
        int dock_id = buildDockSpace();
        visual_window = std::make_shared<Window>("visual");
        buildWindow(visual_window, dock_id);

    }
    // gemm1: A * B1 = C1
    // gemm2: A * B2 = C2
    void initProblem() {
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
    }
private:
    std::shared_ptr<Window> visual_window;
    CacheModel cache_model;
};

int main() {
    CacheVisualizer visual(32_MB);
    visual.run();
    return 0;
}