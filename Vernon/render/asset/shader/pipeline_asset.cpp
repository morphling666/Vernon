#include "pipeline_asset.h"

#include "render/graphics_runtime.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <limits>
#include <utility>

namespace vernon::render {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

Result<std::vector<u8>, std::string> readBundle(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open pipeline bundle: " + path.string());
    }
    std::vector<u8> bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    if (bytes.empty()) {
        return Err("Pipeline bundle is empty: " + path.string());
    }
    return Ok(std::move(bytes));
}

std::string stringView(VernonStringView view) {
    return view.data != nullptr ? std::string(view.data, view.size) : std::string{};
}

usize dataTypeSize(VernonDataType dtype) {
    switch (dtype) {
    case VERNON_DATA_BOOL:
        return 1;
    case VERNON_DATA_F16:
        return 2;
    case VERNON_DATA_I32:
    case VERNON_DATA_U32:
    case VERNON_DATA_F32:
        return 4;
    case VERNON_DATA_F64:
        return 8;
    }
    return 0;
}

Result<std::pair<std::vector<u64>, usize>, std::string> contiguousLayout(VernonDataType dtype,
                                                                         const std::vector<u64> &shape) {
    if (shape.empty()) {
        return Err("Pipeline Tensor shape must not be empty");
    }
    usize bytes = dataTypeSize(dtype);
    if (bytes == 0) {
        return Err("Pipeline Tensor has an unsupported data type");
    }
    std::vector<u64> strides(shape.size());
    for (usize index = shape.size(); index-- > 0;) {
        if (shape[index] == 0) {
            return Err("Pipeline Tensor dimensions must be non-zero");
        }
        strides[index] = bytes;
        if (shape[index] > std::numeric_limits<usize>::max() / bytes) {
            return Err("Pipeline Tensor shape overflows its byte size");
        }
        bytes *= static_cast<usize>(shape[index]);
    }
    return Ok(std::make_pair(std::move(strides), bytes));
}

bool shapeMatches(const std::vector<u64> &expected, const std::vector<u64> &actual, bool allow_leading_dimension) {
    if (expected.empty()) {
        return true;
    }
    const usize offset = allow_leading_dimension && actual.size() == expected.size() + 1 ? 1 : 0;
    if (actual.size() != expected.size() + offset) {
        return false;
    }
    for (usize index = 0; index < expected.size(); ++index) {
        if (expected[index] != 0 && expected[index] != actual[index + offset]) {
            return false;
        }
    }
    return true;
}

std::vector<u64> copyShape(const u64 *shape, u32 rank) {
    return rank == 0 ? std::vector<u64>{} : std::vector<u64>(shape, shape + rank);
}

Result<std::vector<PipelineParameter>, std::string> reflectParameters(VernonLoadedPipeline *pipeline) {
    std::vector<PipelineParameter> parameters;
    const usize count = vernonRuntimeLoadedPipelineGetParameterCount(pipeline);
    parameters.reserve(count);
    for (usize index = 0; index < count; ++index) {
        VernonPipelineParameterView view{};
        if (vernonRuntimeLoadedPipelineGetParameterByIndex(pipeline, index, &view) != VERNON_STATUS_OK) {
            return Err("Failed to inspect loaded pipeline parameters");
        }
        parameters.push_back({view.slot, stringView(view.name), view.kind, view.dtype, view.access,
                              copyShape(view.static_shape, view.rank)});
    }
    return Ok(std::move(parameters));
}

Result<std::vector<PipelineOutput>, std::string> reflectOutputs(VernonLoadedPipeline *pipeline) {
    std::vector<PipelineOutput> outputs;
    const usize count = vernonRuntimeLoadedPipelineGetOutputCount(pipeline);
    outputs.reserve(count);
    for (usize index = 0; index < count; ++index) {
        VernonPipelineOutputView view{};
        if (vernonRuntimeLoadedPipelineGetOutputByIndex(pipeline, index, &view) != VERNON_STATUS_OK) {
            return Err("Failed to inspect loaded pipeline outputs");
        }
        outputs.push_back({stringView(view.name), view.kind, view.dtype, view.access,
                           copyShape(view.static_shape, view.rank), view.location});
    }
    return Ok(std::move(outputs));
}

} // namespace

LoadedPipelineAsset::LoadedPipelineAsset(std::shared_ptr<PipelineRuntimeState> runtime, VernonLoadedPipeline *pipeline,
                                         std::vector<PipelineParameter> parameters, std::vector<PipelineOutput> outputs)
    : runtime_(std::move(runtime)), pipeline_(pipeline), parameters_(std::move(parameters)),
      outputs_(std::move(outputs)) {}

LoadedPipelineAsset::~LoadedPipelineAsset() { vernonRuntimeLoadedPipelineDestroy(pipeline_); }

VernonRuntimeBackend LoadedPipelineAsset::backend() const { return runtime_->backend(); }

const PipelineParameter *LoadedPipelineAsset::findParameter(const std::string &name) const {
    const auto found = std::find_if(parameters_.begin(), parameters_.end(),
                                    [&](const PipelineParameter &parameter) { return parameter.name == name; });
    return found != parameters_.end() ? &*found : nullptr;
}

const PipelineOutput *LoadedPipelineAsset::findOutput(const std::string &name) const {
    const auto found = std::find_if(outputs_.begin(), outputs_.end(),
                                    [&](const PipelineOutput &output) { return output.name == name; });
    return found != outputs_.end() ? &*found : nullptr;
}

Result<PipelineTensor, std::string> LoadedPipelineAsset::createTensor(const std::string &parameter,
                                                                      std::vector<u64> shape, const void *initial_data,
                                                                      usize initial_size) const {
    const PipelineParameter *reflection = findParameter(parameter);
    if (reflection == nullptr) {
        return Err("Unknown pipeline parameter: " + parameter);
    }
    if (reflection->kind != VERNON_PIPELINE_TENSOR) {
        return Err("Pipeline parameter is not a Tensor: " + parameter);
    }
    if (!shapeMatches(reflection->static_shape, shape, false)) {
        return Err("Pipeline Tensor shape does not match parameter: " + parameter);
    }
    return createTensor(reflection->dtype, std::move(shape), reflection->access, initial_data, initial_size);
}

Result<PipelineTensor, std::string> LoadedPipelineAsset::createTensor(VernonDataType dtype, std::vector<u64> shape,
                                                                      VernonValueAccess access,
                                                                      const void *initial_data,
                                                                      usize initial_size) const {
    if (runtime_->backend() == VERNON_RUNTIME_OPENGL || runtime_->backend() == VERNON_RUNTIME_OPENGL_ES) {
        return Err("Persistent PipelineTensor allocation is unavailable for OpenGL; bind an engine buffer instead");
    }
    auto layout = contiguousLayout(dtype, shape);
    if (!layout) {
        return Err(std::move(layout).unwrap_err());
    }
    auto [strides, byte_size] = std::move(layout).unwrap();
    if ((initial_data == nullptr) != (initial_size == 0) || (initial_size != 0 && initial_size != byte_size)) {
        return Err("Pipeline Tensor initial upload must exactly match its byte size");
    }
    // CUDA module reflection may require vector alignment larger than the scalar dtype.
    // Driver allocations satisfy this conservative bound, and the runtime records it for launch validation.
    constexpr usize runtime_buffer_alignment = 256;
    VernonDeviceBuffer *buffer = vernonRuntimeBufferAllocate(runtime_->context(), byte_size, runtime_buffer_alignment);
    if (buffer == nullptr) {
        return Err(runtimeError(runtime_->context(), "Failed to allocate Pipeline Tensor"));
    }
    PipelineTensor tensor(runtime_, buffer, dtype, access, std::move(shape), std::move(strides), byte_size);
    if (initial_data != nullptr) {
        auto uploaded = tensor.upload(initial_data, initial_size);
        if (!uploaded) {
            return Err(std::move(uploaded).unwrap_err());
        }
    }
    return Ok(std::move(tensor));
}

Result<Unit, std::string> LoadedPipelineAsset::synchronize() const {
    if (vernonRuntimeSynchronize(runtime_->context()) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_->context(), "Failed to synchronize pipeline runtime"));
    }
    return Ok(unit);
}

PipelineAsset::PipelineAsset(std::string id, std::shared_ptr<PipelineRuntimeState> runtime,
                             VernonPipelineBundle *bundle)
    : id_(std::move(id)), runtime_(std::move(runtime)), bundle_(bundle) {}

PipelineAsset::~PipelineAsset() { vernonRuntimePipelineBundleDestroy(bundle_); }

Result<std::shared_ptr<LoadedPipelineAsset>, std::string>
PipelineAsset::resolve(const std::set<std::string> &features) const {
    std::vector<const char *> names;
    names.reserve(features.size());
    for (const std::string &feature : features) {
        names.push_back(feature.c_str());
    }
    VernonLoadedPipeline *loaded = vernonRuntimeResolvePipeline(bundle_, {names.data(), names.size()});
    if (loaded == nullptr) {
        return Err(runtimeError(runtime_->context(), "Failed to resolve pipeline variant"));
    }
    auto parameters = reflectParameters(loaded);
    auto outputs = reflectOutputs(loaded);
    if (!parameters || !outputs) {
        vernonRuntimeLoadedPipelineDestroy(loaded);
        return Err(!parameters ? std::move(parameters).unwrap_err() : std::move(outputs).unwrap_err());
    }
    return Ok(std::shared_ptr<LoadedPipelineAsset>(
        new LoadedPipelineAsset(runtime_, loaded, std::move(parameters).unwrap(), std::move(outputs).unwrap())));
}

Result<Unit, std::string> PipelineProvider::initialize() { return Ok(unit); }

Result<std::shared_ptr<PipelineRuntimeState>, std::string>
PipelineProvider::runtimeForTarget(VernonRuntimeBackend target) {
    if (target == VERNON_RUNTIME_OPENGL || target == VERNON_RUNTIME_OPENGL_ES) {
        if (!GraphicsRuntime::initialized()) {
            return Err("OpenGL pipeline bundles require an initialized GraphicsRuntime");
        }
        if (graphics_runtime_ == nullptr) {
            graphics_runtime_ = GraphicsRuntime::pipelineRuntimeState();
        }
        return Ok(graphics_runtime_);
    }
    if (target == VERNON_RUNTIME_CPU) {
        if (cpu_runtime_ == nullptr) {
            VernonRuntimeContext *context = vernonRuntimeCreate(VERNON_RUNTIME_CPU, 0);
            if (context == nullptr) {
                return Err("Failed to create CPU pipeline runtime");
            }
            cpu_runtime_ = std::make_shared<PipelineRuntimeState>(context, VERNON_RUNTIME_CPU);
        }
        return Ok(cpu_runtime_);
    }
#if defined(VERNON_HAS_CUDA_RUNTIME)
    if (target == VERNON_RUNTIME_CUDA) {
        if (cuda_runtime_ == nullptr) {
            const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CUDA);
            if (!capabilities.available) {
                return Err("CUDA pipeline runtime is unavailable: " + stringView(capabilities.diagnostic));
            }
            VernonRuntimeContext *context = vernonRuntimeCreate(VERNON_RUNTIME_CUDA, 0);
            if (context == nullptr) {
                return Err("Failed to create CUDA pipeline runtime");
            }
            cuda_runtime_ = std::make_shared<PipelineRuntimeState>(context, VERNON_RUNTIME_CUDA);
        }
        return Ok(cuda_runtime_);
    }
#endif
    return Err("Pipeline provider does not support the bundle target");
}

Result<Unit, std::string> PipelineProvider::mount(const std::filesystem::path &asset_root) {
    if (!std::filesystem::is_directory(asset_root)) {
        return Err("Pipeline asset root does not exist: " + asset_root.string());
    }
    std::vector<std::filesystem::path> manifests;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator iterator(asset_root, error), end; iterator != end;
         iterator.increment(error)) {
        if (error) {
            return Err("Failed to scan pipeline asset root: " + error.message());
        }
        if (!iterator->is_regular_file()) {
            continue;
        }
        const std::filesystem::path &path = iterator->path();
        const std::string filename = path.filename().string();
        constexpr const char *pipeline_manifest_suffix = ".pipeline.json";
        const bool pipeline_manifest =
            filename.size() >= std::char_traits<char>::length(pipeline_manifest_suffix) &&
            filename.compare(filename.size() - std::char_traits<char>::length(pipeline_manifest_suffix),
                             std::char_traits<char>::length(pipeline_manifest_suffix), pipeline_manifest_suffix) == 0;
        if (pipeline_manifest) {
            manifests.push_back(path);
        }
    }

    std::sort(manifests.begin(), manifests.end());

    for (const std::filesystem::path &manifest : manifests) {
        auto bytes = readBundle(manifest);
        if (!bytes) {
            return Err(std::move(bytes).unwrap_err());
        }
        const std::vector<u8> &data = bytes.unwrap();
        VernonRuntimeBackend target{};
        if (vernonRuntimePipelineBundleInspectTarget(data.data(), data.size(), &target) != VERNON_STATUS_OK) {
            return Err("Failed to inspect pipeline bundle target: " + manifest.string());
        }
        auto runtime = runtimeForTarget(target);
        if (!runtime) {
            return Err(std::move(runtime).unwrap_err());
        }
        const std::string directory = manifest.parent_path().u8string();
        VernonPipelineBundleLoadOptions options{};
        options.struct_size = sizeof(options);
        options.bundle_directory = directory.c_str();
        VernonPipelineBundle *native =
            vernonRuntimeLoadPipelineBundleWithOptions(runtime.unwrap()->context(), data.data(), data.size(), &options);
        if (native == nullptr) {
            return Err(
                runtimeError(runtime.unwrap()->context(), "Failed to load pipeline bundle: " + manifest.string()));
        }
        const VernonStringView id_view = vernonRuntimePipelineBundleGetId(native);
        const std::string id(id_view.data != nullptr ? id_view.data : "", id_view.size);
        if (id.empty() || assets_.count(id) != 0) {
            vernonRuntimePipelineBundleDestroy(native);
            return Err(id.empty() ? "Pipeline bundle has an empty asset id" : "Duplicate pipeline asset id: " + id);
        }
        assets_[id] = std::make_shared<PipelineAsset>(id, runtime.unwrap(), native);
    }
    return Ok(unit);
}

Result<asset::AssetHandle<PipelineAsset>, std::string> PipelineProvider::load(const asset::AssetId &asset_id,
                                                                              const asset::AssetLoadOptions &) {
    auto valid = asset_id.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const auto found = assets_.find(asset_id.string());
    if (found == assets_.end()) {
        return Err("Unknown Pipeline asset id: " + asset_id.string());
    }
    return Ok(asset::AssetHandle<PipelineAsset>(asset_id, found->second));
}

Result<Unit, std::string> PipelineProvider::validate() const {
    for (const auto &[id, asset] : assets_) {
        if (id.empty() || asset == nullptr || asset->id() != id) {
            return Err("Pipeline provider contains an invalid asset");
        }
    }
    return Ok(unit);
}

void PipelineProvider::clear() { assets_.clear(); }

void PipelineProvider::shutdown() {
    clear();
#if defined(VERNON_HAS_CUDA_RUNTIME)
    cuda_runtime_.reset();
#endif
    cpu_runtime_.reset();
    graphics_runtime_.reset();
}

PipelineTensor::PipelineTensor(std::shared_ptr<PipelineRuntimeState> runtime, VernonDeviceBuffer *buffer,
                               VernonDataType dtype, VernonValueAccess access, std::vector<u64> shape,
                               std::vector<u64> byte_strides, usize byte_size)
    : runtime_(std::move(runtime)), buffer_(buffer), dtype_(dtype), access_(access), shape_(std::move(shape)),
      byte_strides_(std::move(byte_strides)), byte_size_(byte_size) {}

PipelineTensor::PipelineTensor(PipelineTensor &&other) noexcept { *this = std::move(other); }

PipelineTensor &PipelineTensor::operator=(PipelineTensor &&other) noexcept {
    if (this != &other) {
        release();
        runtime_ = std::move(other.runtime_);
        buffer_ = std::exchange(other.buffer_, nullptr);
        dtype_ = other.dtype_;
        access_ = other.access_;
        shape_ = std::move(other.shape_);
        byte_strides_ = std::move(other.byte_strides_);
        byte_size_ = std::exchange(other.byte_size_, 0);
    }
    return *this;
}

PipelineTensor::~PipelineTensor() { release(); }

void PipelineTensor::release() {
    if (buffer_ != nullptr) {
        vernonRuntimeBufferFree(buffer_);
        buffer_ = nullptr;
    }
}

Result<Unit, std::string> PipelineTensor::upload(const void *data, usize size, usize byte_offset) {
    if (data == nullptr || size == 0 || byte_offset > byte_size_ || size > byte_size_ - byte_offset) {
        return Err("Pipeline Tensor upload range is invalid");
    }
    if (vernonRuntimeCopyFromHost(buffer_, byte_offset, data, size) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_->context(), "Pipeline Tensor upload failed"));
    }
    return Ok(unit);
}

Result<Unit, std::string> PipelineTensor::download(void *data, usize size, usize byte_offset) const {
    if (data == nullptr || size == 0 || byte_offset > byte_size_ || size > byte_size_ - byte_offset) {
        return Err("Pipeline Tensor download range is invalid");
    }
    if (vernonRuntimeCopyToHost(buffer_, byte_offset, data, size) != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_->context(), "Pipeline Tensor download failed"));
    }
    return Ok(unit);
}

PipelineInvocation::PipelineInvocation(const LoadedPipelineAsset &pipeline)
    : pipeline_(pipeline), runtime_state_(pipeline.runtime_), runtime_(pipeline.runtime_->context()) {
    invocation_.struct_size = sizeof(invocation_);
    invocation_.abi_version = VERNON_PIPELINE_INVOCATION_ABI_VERSION;
    invocation_.instance_count = 1;
    invocation_.topology = VERNON_TOPOLOGY_TRIANGLE_LIST;
}

PipelineInvocation::~PipelineInvocation() {
    for (VernonDeviceTexture *texture : imported_textures_) {
        vernonRuntimeTextureFree(texture);
    }
    for (VernonDeviceBuffer *buffer : imported_buffers_) {
        vernonRuntimeBufferFree(buffer);
    }
}

Result<Unit, std::string> PipelineInvocation::validateParameter(const PipelineParameter &parameter,
                                                                VernonPipelineArgumentKind kind, VernonDataType dtype,
                                                                VernonValueAccess access, const std::vector<u64> &shape,
                                                                bool allow_leading_dimension) const {
    if (parameter.kind != kind) {
        return Err("Pipeline parameter kind does not match: " + parameter.name);
    }
    if (parameter.dtype != dtype) {
        return Err("Pipeline parameter data type does not match: " + parameter.name);
    }
    if (parameter.access != access) {
        return Err("Pipeline parameter access does not match: " + parameter.name);
    }
    if (!shapeMatches(parameter.static_shape, shape, allow_leading_dimension)) {
        return Err("Pipeline parameter shape does not match: " + parameter.name);
    }
    if (std::any_of(arguments_.begin(), arguments_.end(),
                    [&](const VernonPipelineArgument &argument) { return argument.slot == parameter.slot; })) {
        return Err("Pipeline parameter is already bound: " + parameter.name);
    }
    return Ok(unit);
}

Result<Unit, std::string> PipelineInvocation::bindTensor(const PipelineParameter &parameter, VernonDeviceBuffer *buffer,
                                                         VernonDataType dtype, VernonValueAccess access,
                                                         std::vector<u64> shape, std::vector<u64> byte_strides,
                                                         bool allow_leading_dimension) {
    if (buffer == nullptr || shape.empty() || shape.size() != byte_strides.size()) {
        return Err("Pipeline Tensor requires a valid buffer and matching shape/strides");
    }
    auto valid = validateParameter(parameter, VERNON_PIPELINE_TENSOR, dtype, access, shape, allow_leading_dimension);
    if (!valid) {
        return valid;
    }
    shapes_.push_back(std::move(shape));
    strides_.push_back(std::move(byte_strides));
    VernonPipelineArgument argument{};
    argument.slot = parameter.slot;
    argument.kind = VERNON_PIPELINE_TENSOR;
    argument.tensor = {
        buffer, dtype, access, static_cast<u32>(shapes_.back().size()), shapes_.back().data(), strides_.back().data(),
        0};
    arguments_.push_back(argument);
    return Ok(unit);
}

Result<Unit, std::string> PipelineInvocation::bind(const std::string &name, const PipelineTensor &tensor) {
    const PipelineParameter *parameter = pipeline_.findParameter(name);
    if (parameter == nullptr) {
        return Err("Unknown pipeline parameter: " + name);
    }
    if (tensor.runtime_ != runtime_state_) {
        return Err("Pipeline Tensor belongs to a different runtime context");
    }
    return bindTensor(*parameter, tensor.buffer_, tensor.dtype_, tensor.access_, tensor.shape_, tensor.byte_strides_);
}

Result<Unit, std::string> PipelineInvocation::bind(const std::string &name, const StreamBufferObject &buffer) {
    const PipelineParameter *parameter = pipeline_.findParameter(name);
    if (parameter == nullptr) {
        return Err("Unknown pipeline parameter: " + name);
    }
    if (runtime_state_->backend() != VERNON_RUNTIME_OPENGL && runtime_state_->backend() != VERNON_RUNTIME_OPENGL_ES) {
        return Err("Engine StreamBufferObject binding is only available to OpenGL pipelines");
    }
    const AttributeStream &stream = buffer.streamBuffer();
    if (!buffer.valid() || stream.layout.count == 0 || stream.layout.stride == 0 ||
        stream.layout.stride % sizeof(float) != 0) {
        return Err("Pipeline stream binding requires a valid f32 AttributeStream");
    }
    if (!parameter->static_shape.empty()) {
        auto reflected_layout = contiguousLayout(VERNON_DATA_F32, parameter->static_shape);
        if (!reflected_layout || reflected_layout.unwrap().second != stream.layout.stride) {
            return Err("AttributeStream stride does not match reflected parameter shape: " + name);
        }
    }
    std::vector<u64> shape;
    shape.push_back(stream.layout.count);
    if (parameter->static_shape.empty()) {
        shape.push_back(stream.layout.stride / sizeof(float));
    } else {
        shape.insert(shape.end(), parameter->static_shape.begin(), parameter->static_shape.end());
    }
    std::vector<u64> strides(shape.size());
    strides[0] = stream.layout.stride;
    u64 stride = sizeof(float);
    for (usize index = shape.size(); index-- > 1;) {
        strides[index] = stride;
        stride *= shape[index];
    }
    VernonDeviceBuffer *imported =
        vernonRuntimeImportOpenGLBuffer(runtime_, buffer.getBufferId(), buffer.byteSize(), alignof(float));
    if (imported == nullptr) {
        return Err(runtimeError(runtime_, "Failed to import OpenGL stream buffer"));
    }
    auto bound = bindTensor(*parameter, imported, VERNON_DATA_F32, parameter->access, std::move(shape),
                            std::move(strides), true);
    if (!bound) {
        vernonRuntimeBufferFree(imported);
        return bound;
    }
    imported_buffers_.push_back(imported);
    return Ok(unit);
}

Result<Unit, std::string> PipelineInvocation::bind(const std::string &name, float value) {
    return inlineValue(name, VERNON_DATA_F32, {}, &value, sizeof(value));
}

Result<Unit, std::string> PipelineInvocation::inlineValue(const std::string &name, VernonDataType dtype,
                                                          std::vector<u64> shape, const void *data, usize size) {
    const PipelineParameter *parameter = pipeline_.findParameter(name);
    if (parameter == nullptr) {
        return Err("Unknown pipeline parameter: " + name);
    }
    if (data == nullptr || size == 0) {
        return Err("Pipeline inline value must not be empty");
    }
    auto valid = validateParameter(*parameter, VERNON_PIPELINE_INLINE_VALUE, dtype, parameter->access, shape);
    if (!valid) {
        return valid;
    }
    shapes_.push_back(std::move(shape));
    inline_data_.emplace_back(static_cast<const u8 *>(data), static_cast<const u8 *>(data) + size);
    VernonPipelineArgument argument{};
    argument.slot = parameter->slot;
    argument.kind = VERNON_PIPELINE_INLINE_VALUE;
    argument.inline_value = {dtype, static_cast<u32>(shapes_.back().size()), shapes_.back().data(),
                             inline_data_.back().data(), inline_data_.back().size()};
    arguments_.push_back(argument);
    return Ok(unit);
}

Result<Unit, std::string> PipelineInvocation::target(const Texture2D &texture) {
    if (pipeline_.outputs().size() != 1) {
        return Err("Pipeline target location is ambiguous");
    }
    return target(pipeline_.outputs().front().location, texture);
}

Result<Unit, std::string> PipelineInvocation::target(const std::string &name, const Texture2D &texture) {
    const PipelineOutput *output = pipeline_.findOutput(name);
    if (output == nullptr) {
        return Err("Unknown pipeline output: " + name);
    }
    return target(output->location, texture);
}

Result<Unit, std::string> PipelineInvocation::target(u32 location, const Texture2D &texture) {
    const auto output = std::find_if(pipeline_.outputs().begin(), pipeline_.outputs().end(),
                                     [&](const PipelineOutput &value) { return value.location == location; });
    if (output == pipeline_.outputs().end() || output->kind != VERNON_PIPELINE_TEXTURE ||
        output->access == VERNON_ACCESS_READ) {
        return Err("Pipeline output location is not a writable texture target");
    }
    if (!texture.valid() ||
        (texture.descriptor().format != TextureFormat::RGBA && texture.descriptor().format != TextureFormat::RGBA8) ||
        texture.descriptor().data_type != TextureDataType::UInt8) {
        return Err("Pipeline targets currently require an RGBA8 Texture2D");
    }
    VernonDeviceTexture *imported =
        vernonRuntimeImportOpenGLTexture2D(runtime_, texture.textureId(), texture.descriptor().size[0],
                                           texture.descriptor().size[1], VERNON_TEXTURE_RGBA8_UNORM);
    if (imported == nullptr) {
        return Err(runtimeError(runtime_, "Failed to import OpenGL texture"));
    }
    imported_textures_.push_back(imported);
    targets_.push_back({location, imported});
    return Ok(unit);
}

Result<Unit, std::string> PipelineInvocation::indices(const IndexBufferObject &buffer, u32 count, usize byte_offset) {
    if (runtime_state_->backend() != VERNON_RUNTIME_OPENGL && runtime_state_->backend() != VERNON_RUNTIME_OPENGL_ES) {
        return Err("Engine index buffer binding is only available to OpenGL pipelines");
    }
    if (!buffer.valid() || count == 0) {
        return Err("Pipeline indices require a valid non-empty index buffer");
    }
    VernonDeviceBuffer *imported =
        vernonRuntimeImportOpenGLBuffer(runtime_, buffer.getBufferId(), buffer.byteSize(), alignof(u32));
    if (imported == nullptr) {
        return Err(runtimeError(runtime_, "Failed to import OpenGL index buffer"));
    }
    imported_buffers_.push_back(imported);
    index_ = {imported, VERNON_INDEX_U32, byte_offset, count};
    has_index_ = true;
    return Ok(unit);
}

void PipelineInvocation::refreshPointers() {
    invocation_.arguments = arguments_.data();
    invocation_.argument_count = arguments_.size();
    invocation_.index_binding = has_index_ ? &index_ : nullptr;
    invocation_.color_attachments = targets_.data();
    invocation_.color_attachment_count = targets_.size();
}

Result<Unit, std::string> PipelineInvocation::invoke() {
    if (arguments_.size() != pipeline_.parameters().size()) {
        return Err("Pipeline invocation has missing arguments");
    }
    refreshPointers();
    const VernonStatus status = vernonRuntimePipelineInvoke(pipeline_.native(), &invocation_);
    if (status != VERNON_STATUS_OK) {
        return Err(runtimeError(runtime_, "Pipeline invocation failed"));
    }
    return Ok(unit);
}

} // namespace vernon::render
