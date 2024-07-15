#include "cache_model.h"
#include "arch/ui_system/application.h"

using namespace Vernon;

class CacheVisualizer: public Application {
public:
    CacheVisualizer(Capacity capacity): Application("Cache Model", 1280, 980), cache_model(capacity, 1_MB) {
        int dock_id = buildDockSpace();
        visual_window = std::make_shared<Window>("visual");
        buildWindow(visual_window, dock_id);
    }
private:
    std::shared_ptr<Window> visual_window;
    CacheModel cache_model;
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
        Utils::println("1");
        _cache_model->load("A", _gemm1.tile_shape.at("A"), coord_a1);
        Utils::println("2");
        _cache_model->load("B1", _gemm1.tile_shape.at("B1"), coord_b1);
        Utils::println("3");
        _cache_model->store("C1", _gemm1.tile_shape.at("C1"), coord_c1);
        Utils::println("4");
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

void initProblem() {
    CacheModel cache_model(32_MB, 4_KB);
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


void gemmKernel() {
    CacheModel cache_model(2_MB, 4_KB);
    // gemm 1 tensors
    TensorShape A(2);
    A << 2048, 4096;
    TensorShape B(2);
    B << 4096, 1024;
    TensorShape C(2);
    C << 2048, 1024;
    TensorBlock A_block{"A", A, FP16};
    TensorBlock B_block{"B", B, FP16};
    TensorBlock C_block{"C", C, FP16};
    cache_model.allocate_tensor(A_block, 0.8 * 2048 * 4096); // 6.7
    cache_model.allocate_tensor(B_block, 4096 * 1024);      // 4
    cache_model.allocate_tensor(C_block, 0);                // 4.2
    Utils::println("import from interlayer cache");
    // cache_model.cache_status();
    // gemm1 config
    LayerConfig gemm1;
    gemm1.name = "gemm1";
    gemm1.tensor["A"] = A_block;
    gemm1.tensor["B"] = B_block;
    gemm1.tensor["C"] = C_block;
    gemm1.tile_shape["A"].resize(2);
    gemm1.tile_shape["A"] << 128, 64;
    gemm1.tile_shape["B"].resize(2);
    gemm1.tile_shape["B"] << 64, 256;
    gemm1.tile_shape["C"].resize(2);
    gemm1.tile_shape["C"] << 128, 256;

    Utils::println("kernel init");
    TensorIndex coord_a1(2);
    coord_a1 << 0, 0;
    TensorIndex coord_b1(2);
    coord_b1 << 2, 2;
    TensorIndex coord_c1(2);
    coord_c1 << 1, 1;

    int tile_m_num = C(0) / gemm1.tile_shape["C"](0);
    int tile_n_num = C(1) / gemm1.tile_shape["C"](1);

    int kblock_num = A(1) / gemm1.tile_shape["A"](1);
    // Utils::println("tile_m_num={}, tile_n_num={}, kblock_num={}", tile_m_num, tile_n_num, kblock_num);
    for (int i = 0; i < tile_m_num; ++i) {
        for (int j = 0; j < tile_n_num; ++j) {
            TensorIndex coord_c(2);
            coord_c << i, j;
            for (int k = 0; k < kblock_num; ++k) {
                // load A
                TensorIndex coord_a(2);
                coord_a << i, k;
                cache_model.load("A", gemm1.tile_shape.at("A"), coord_a);
                // load B
                TensorIndex coord_b(2);
                coord_b << k, j;
                cache_model.load("B", gemm1.tile_shape.at("B"), coord_b);
            }
            cache_model.store("C", gemm1.tile_shape.at("C"), coord_c);
        }
    }
    // load A
    // cache_model.load("A", gemm1.tile_shape.at("A"), coord_a1);
    // // load B
    // cache_model.load("B", gemm1.tile_shape.at("B"), coord_b1);
    // // store C
    // cache_model.store("C", gemm1.tile_shape.at("C"), coord_c1);
    // cache_model.cache_status();
}

int main() {
    gemmKernel();
    return 0;
}