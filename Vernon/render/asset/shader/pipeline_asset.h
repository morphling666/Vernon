#ifndef VERNON_PIPELINE_ASSET_H
#define VERNON_PIPELINE_ASSET_H

#include "asset/asset_provider.h"
#include "render/renderer.h"
#include "render/texture.h"
#include "utils/result.hpp"

#include <VernonRuntime.h>

#include <deque>
#include <filesystem>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::render {

class PipelineRuntimeState;
class PipelineTensor;

struct PipelineParameter {
    u32 slot{};
    std::string name;
    VernonPipelineArgumentKind kind{};
    VernonDataType dtype{};
    VernonValueAccess access{};
    std::vector<u64> static_shape;
};

struct PipelineOutput {
    std::string name;
    VernonPipelineArgumentKind kind{};
    VernonDataType dtype{};
    VernonValueAccess access{};
    std::vector<u64> static_shape;
    u32 location{};
};

class LoadedPipelineAsset {
public:
    LoadedPipelineAsset(const LoadedPipelineAsset &) = delete;
    LoadedPipelineAsset &operator=(const LoadedPipelineAsset &) = delete;
    ~LoadedPipelineAsset();

    VernonLoadedPipeline *native() const { return pipeline_; }
    VernonRuntimeBackend backend() const;
    const std::vector<PipelineParameter> &parameters() const { return parameters_; }
    const std::vector<PipelineOutput> &outputs() const { return outputs_; }
    const PipelineParameter *findParameter(const std::string &name) const;
    const PipelineOutput *findOutput(const std::string &name) const;

    Result<PipelineTensor, std::string> createTensor(const std::string &parameter, std::vector<u64> shape,
                                                     const void *initial_data = nullptr, usize initial_size = 0) const;
    Result<PipelineTensor, std::string> createTensor(VernonDataType dtype, std::vector<u64> shape,
                                                     VernonValueAccess access, const void *initial_data = nullptr,
                                                     usize initial_size = 0) const;
    Result<Unit, std::string> synchronize() const;

private:
    friend class PipelineAsset;
    friend class PipelineInvocation;
    LoadedPipelineAsset(std::shared_ptr<PipelineRuntimeState> runtime, VernonLoadedPipeline *pipeline,
                        std::vector<PipelineParameter> parameters, std::vector<PipelineOutput> outputs);

    std::shared_ptr<PipelineRuntimeState> runtime_;
    VernonLoadedPipeline *pipeline_{};
    std::vector<PipelineParameter> parameters_;
    std::vector<PipelineOutput> outputs_;
};

class PipelineAsset {
public:
    PipelineAsset(std::string id, std::shared_ptr<PipelineRuntimeState> runtime, VernonPipelineBundle *bundle);
    PipelineAsset(const PipelineAsset &) = delete;
    PipelineAsset &operator=(const PipelineAsset &) = delete;
    ~PipelineAsset();

    const std::string &id() const { return id_; }
    Result<std::shared_ptr<LoadedPipelineAsset>, std::string> resolve(const std::set<std::string> &features) const;

private:
    std::string id_;
    std::shared_ptr<PipelineRuntimeState> runtime_;
    VernonPipelineBundle *bundle_{};
};

class PipelineProvider final : public asset::TypedAssetProvider<PipelineAsset> {
public:
    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<PipelineAsset>, std::string> load(const asset::AssetId &asset_id,
                                                                const asset::AssetLoadOptions &) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

private:
    Result<std::shared_ptr<PipelineRuntimeState>, std::string> runtimeForTarget(VernonRuntimeBackend target);

    std::unordered_map<std::string, std::shared_ptr<PipelineAsset>> assets_;
    std::shared_ptr<PipelineRuntimeState> graphics_runtime_;
    std::shared_ptr<PipelineRuntimeState> cpu_runtime_;
#if defined(VERNON_HAS_CUDA_RUNTIME)
    std::shared_ptr<PipelineRuntimeState> cuda_runtime_;
#endif
};

class PipelineTensor {
public:
    PipelineTensor(const PipelineTensor &) = delete;
    PipelineTensor &operator=(const PipelineTensor &) = delete;
    PipelineTensor(PipelineTensor &&other) noexcept;
    PipelineTensor &operator=(PipelineTensor &&other) noexcept;
    ~PipelineTensor();

    VernonDataType dtype() const { return dtype_; }
    VernonValueAccess access() const { return access_; }
    const std::vector<u64> &shape() const { return shape_; }
    const std::vector<u64> &byteStrides() const { return byte_strides_; }
    usize byteSize() const { return byte_size_; }
    Result<Unit, std::string> upload(const void *data, usize size, usize byte_offset = 0);
    Result<Unit, std::string> download(void *data, usize size, usize byte_offset = 0) const;

private:
    friend class LoadedPipelineAsset;
    friend class PipelineInvocation;
    PipelineTensor(std::shared_ptr<PipelineRuntimeState> runtime, VernonDeviceBuffer *buffer, VernonDataType dtype,
                   VernonValueAccess access, std::vector<u64> shape, std::vector<u64> byte_strides, usize byte_size);
    void release();

    std::shared_ptr<PipelineRuntimeState> runtime_;
    VernonDeviceBuffer *buffer_{};
    VernonDataType dtype_{};
    VernonValueAccess access_{};
    std::vector<u64> shape_;
    std::vector<u64> byte_strides_;
    usize byte_size_{};
};

class PipelineInvocation {
public:
    explicit PipelineInvocation(const LoadedPipelineAsset &pipeline);
    PipelineInvocation(const PipelineInvocation &) = delete;
    PipelineInvocation &operator=(const PipelineInvocation &) = delete;
    ~PipelineInvocation();

    Result<Unit, std::string> bind(const std::string &name, const PipelineTensor &tensor);
    Result<Unit, std::string> bind(const std::string &name, const StreamBufferObject &buffer);
    Result<Unit, std::string> bind(const std::string &name, float value);
    Result<Unit, std::string> inlineValue(const std::string &name, VernonDataType dtype, std::vector<u64> shape,
                                          const void *data, usize size);
    Result<Unit, std::string> target(const Texture2D &texture);
    Result<Unit, std::string> target(const std::string &name, const Texture2D &texture);
    Result<Unit, std::string> target(u32 location, const Texture2D &texture);
    Result<Unit, std::string> indices(const IndexBufferObject &buffer, u32 count, usize byte_offset = 0);

    void setTopology(VernonPrimitiveTopology topology) { invocation_.topology = topology; }
    void setComputeGrid(u32 x, u32 y = 1, u32 z = 1) { invocation_.compute_grid = {x, y, z}; }
    void setVertexCount(u32 count) { invocation_.vertex_count = count; }
    void setInstanceCount(u32 count) { invocation_.instance_count = count; }

    Result<Unit, std::string> invoke();

private:
    Result<Unit, std::string> bindTensor(const PipelineParameter &parameter, VernonDeviceBuffer *buffer,
                                         VernonDataType dtype, VernonValueAccess access, std::vector<u64> shape,
                                         std::vector<u64> byte_strides, bool allow_leading_dimension = false);
    Result<Unit, std::string> validateParameter(const PipelineParameter &parameter, VernonPipelineArgumentKind kind,
                                                VernonDataType dtype, VernonValueAccess access,
                                                const std::vector<u64> &shape,
                                                bool allow_leading_dimension = false) const;
    void refreshPointers();

    const LoadedPipelineAsset &pipeline_;
    std::shared_ptr<PipelineRuntimeState> runtime_state_;
    VernonRuntimeContext *runtime_{};
    VernonPipelineInvocation invocation_{};
    std::vector<VernonPipelineArgument> arguments_;
    std::deque<std::vector<u64>> shapes_;
    std::deque<std::vector<u64>> strides_;
    std::deque<std::vector<u8>> inline_data_;
    std::vector<VernonDeviceBuffer *> imported_buffers_;
    std::vector<VernonDeviceTexture *> imported_textures_;
    std::vector<VernonColorAttachment> targets_;
    VernonIndexBinding index_{};
    bool has_index_{false};
};

using PipelineInvocationBuilder = PipelineInvocation;

} // namespace vernon::render

#endif
