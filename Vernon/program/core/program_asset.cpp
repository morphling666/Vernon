#include "program_asset.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <utility>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

std::string stringView(VernonStringView view) {
    return view.data != nullptr ? std::string(view.data, view.size) : std::string{};
}

usize dataTypeSize(VernonDataType dtype) {
    switch (dtype) {
    case VERNON_DATA_BOOL:
    case VERNON_DATA_U8:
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

Result<std::pair<std::vector<i64>, usize>, std::string> contiguousLayout(VernonDataType dtype,
                                                                         const std::vector<u64> &shape) {
    usize bytes = dataTypeSize(dtype);
    if (bytes == 0) {
        return Err("Program Tensor has an unsupported data type");
    }
    std::vector<i64> strides(shape.size());
    for (usize index = shape.size(); index-- > 0;) {
        if (shape[index] == 0) {
            return Err("Program Tensor dimensions must be non-zero");
        }
        if (bytes > static_cast<usize>(std::numeric_limits<i64>::max())) {
            return Err("Program Tensor stride exceeds the runtime representation");
        }
        strides[index] = static_cast<i64>(bytes);
        if (shape[index] > std::numeric_limits<usize>::max() / bytes) {
            return Err("Program Tensor shape overflows its byte size");
        }
        bytes *= static_cast<usize>(shape[index]);
    }
    return Ok(std::make_pair(std::move(strides), bytes));
}

bool shapeMatches(const std::vector<u64> &expected, const std::vector<u64> &actual) {
    if (expected.empty()) {
        return true;
    }
    if (expected.size() != actual.size()) {
        return false;
    }
    for (usize index = 0; index < expected.size(); ++index) {
        if (expected[index] != 0 && expected[index] != actual[index]) {
            return false;
        }
    }
    return true;
}

std::vector<u64> copyShape(const u64 *shape, u32 rank) {
    return rank == 0 || shape == nullptr ? std::vector<u64>{} : std::vector<u64>(shape, shape + rank);
}

Result<ProgramValueLayout, std::string> reflectValueLayout(VernonProgramExecutable *executable,
                                                           const VernonProgramParameterView &parameter) {
    ProgramValueLayout layout;
    layout.byte_size = parameter.element_layout.byte_size;
    layout.alignment = parameter.element_layout.alignment;
    layout.layout_hash = stringView(parameter.element_layout.layout_hash);
    for (usize index = 0;; ++index) {
        VernonProgramValueLeafView view{};
        view.struct_size = sizeof(view);
        if (vernonRuntimeProgramExecutableGetParameterValueLeaf(executable, parameter.name, index, &view) !=
            VERNON_STATUS_OK) {
            break;
        }
        ProgramValueLeaf leaf;
        leaf.dtype = static_cast<VernonDataType>(view.value.dtype);
        leaf.scalar_count = view.value.scalar_count;
        leaf.byte_offset = view.value.byte_offset;
        leaf.shape = copyShape(view.static_shape, view.static_rank);
        for (usize component = 0; component < view.path_count; ++component) {
            const VernonValuePathComponentView &path = view.path[component];
            leaf.path.push_back(path.kind == VERNON_VALUE_PATH_FIELD
                                    ? ProgramValuePathComponent{stringView(path.field), none}
                                    : ProgramValuePathComponent{{}, Option<u64>(path.index)});
        }
        layout.leaves.push_back(std::move(leaf));
    }
    if (layout.leaves.empty()) {
        return Err("Program Tensor parameter has no reflected value leaves: " + stringView(parameter.name));
    }
    return Ok(std::move(layout));
}

Result<std::vector<ProgramParameter>, std::string> reflectParameters(VernonProgramExecutable *executable) {
    std::vector<ProgramParameter> parameters;
    const usize count = vernonRuntimeProgramExecutableGetParameterCount(executable);
    parameters.reserve(count);
    for (usize index = 0; index < count; ++index) {
        VernonProgramParameterView view{};
        if (vernonRuntimeProgramExecutableGetParameterByIndex(executable, index, &view) != VERNON_STATUS_OK) {
            return Err("Failed to inspect Program parameters");
        }
        ProgramParameter parameter{view.slot,      stringView(view.name), view.kind,
                                   VERNON_DATA_U8, view.access,           copyShape(view.static_shape, view.rank),
                                   std::nullopt};
        if (view.kind == VERNON_PROGRAM_TENSOR) {
            auto layout = reflectValueLayout(executable, view);
            if (!layout) {
                return Err(std::move(layout).unwrap_err());
            }
            parameter.value_layout = std::move(layout).unwrap();
            parameter.dtype = parameter.value_layout.leaves.front().dtype;
            parameter.element_layout = view.element_layout;
        } else if (view.kind == VERNON_PROGRAM_IMAGE) {
            VernonProgramImageConstraintView constraint{};
            constraint.struct_size = sizeof(constraint);
            if (vernonRuntimeProgramExecutableGetImageConstraintByParameterIndex(executable, index, &constraint) !=
                VERNON_STATUS_OK) {
                return Err("Failed to inspect Program image constraint: " + parameter.name);
            }
            parameter.image_constraint = constraint;
        }
        parameters.push_back(std::move(parameter));
    }
    return Ok(std::move(parameters));
}

Result<std::vector<VernonProgramGraphicsControlsView>, std::string>
reflectGraphicsControls(VernonProgramExecutable *executable) {
    std::vector<VernonProgramGraphicsControlsView> controls(
        vernonRuntimeProgramExecutableGetGraphicsNodeCount(executable));
    for (usize index = 0; index < controls.size(); ++index) {
        controls[index].struct_size = sizeof(VernonProgramGraphicsControlsView);
        if (vernonRuntimeProgramExecutableGetGraphicsControlsByIndex(executable, index, &controls[index]) !=
            VERNON_STATUS_OK) {
            return Err("Failed to inspect Program graphics controls");
        }
    }
    return Ok(std::move(controls));
}

} // namespace

Result<Unit, std::string> ProgramVariant::setValue(std::string name, VernonProgramSpecializationKind kind,
                                                   Value value) {
    if (name.empty()) {
        return Err("Program specialization name must not be empty");
    }
    const auto duplicate =
        std::find_if(entries_.begin(), entries_.end(), [&](const Entry &entry) { return entry.name == name; });
    if (duplicate != entries_.end()) {
        return Err("Duplicate Program specialization: " + name);
    }
    entries_.push_back({std::move(name), kind, std::move(value)});
    return Ok(unit);
}

Result<Unit, std::string> ProgramVariant::set(std::string name, bool value) {
    return setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_BOOL, value);
}

Result<Unit, std::string> ProgramVariant::set(std::string name, i32 value) {
    return setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_I32, value);
}

Result<Unit, std::string> ProgramVariant::set(std::string name, u32 value) {
    return setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_U32, value);
}

Result<Unit, std::string> ProgramVariant::set(std::string name, f32 value) {
    return std::isfinite(value) ? setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_F32, value)
                                : Err("Program specialization must be finite");
}

Result<Unit, std::string> ProgramVariant::set(std::string name, f64 value) {
    return std::isfinite(value) ? setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_F64, value)
                                : Err("Program specialization must be finite");
}

Result<Unit, std::string> ProgramVariant::set(std::string name, ProgramTypeValue value) {
    return !value.identity.empty() ? setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_TYPE, std::move(value))
                                   : Err("Program type specialization requires a type identity");
}

Result<Unit, std::string> ProgramVariant::set(std::string name, VernonTextureFormat value) {
    return setValue(std::move(name), VERNON_PROGRAM_SPECIALIZATION_FORMAT, value);
}

std::vector<VernonProgramSpecialization> ProgramVariant::nativeSpecializations() const {
    std::vector<VernonProgramSpecialization> specializations;
    specializations.reserve(entries_.size());
    for (const Entry &entry : entries_) {
        VernonProgramSpecialization specialization{};
        specialization.struct_size = sizeof(specialization);
        specialization.name = {entry.name.data(), entry.name.size()};
        specialization.kind = entry.kind;
        std::visit(
            [&](const auto &value) {
                using T = std::decay_t<decltype(value)>;
                if constexpr (std::is_same_v<T, bool>) {
                    specialization.value.boolean_value = value ? 1 : 0;
                } else if constexpr (std::is_same_v<T, i32>) {
                    specialization.value.i32_value = value;
                } else if constexpr (std::is_same_v<T, u32>) {
                    specialization.value.u32_value = value;
                } else if constexpr (std::is_same_v<T, f32>) {
                    specialization.value.f32_value = value;
                } else if constexpr (std::is_same_v<T, f64>) {
                    specialization.value.f64_value = value;
                } else if constexpr (std::is_same_v<T, VernonTextureFormat>) {
                    specialization.value.format_value = value;
                } else {
                    specialization.value.type_value = {value.identity.data(), value.identity.size()};
                }
            },
            entry.value);
        specializations.push_back(specialization);
    }
    return specializations;
}

ProgramTensorView::ProgramTensorView(const void *host_data, VernonDataType dtype, VernonValueAccess access,
                                     std::vector<u64> shape, std::vector<i64> byte_strides, usize byte_offset,
                                     usize byte_size)
    : host_data_(host_data), dtype_(dtype), access_(access), shape_(std::move(shape)),
      byte_strides_(std::move(byte_strides)), byte_offset_(byte_offset), byte_size_(byte_size) {}

ProgramTensorView ProgramTensorView::host(const void *data, VernonDataType dtype, VernonValueAccess access,
                                          std::vector<u64> shape, std::vector<i64> byte_strides, usize byte_size,
                                          usize byte_offset) {
    return ProgramTensorView(data, dtype, access, std::move(shape), std::move(byte_strides), byte_offset, byte_size);
}

ProgramTensor::ProgramTensor(backend::SharedDeviceRuntime runtime, VernonDataType dtype, VernonValueAccess access,
                             std::vector<u64> shape, std::vector<i64> byte_strides, usize byte_size)
    : runtime_(std::move(runtime)), storage_(std::make_shared<std::vector<std::max_align_t>>(
                                        (byte_size + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t))),
      dtype_(dtype), access_(access), shape_(std::move(shape)), byte_strides_(std::move(byte_strides)),
      byte_size_(byte_size) {}

ProgramTensorView ProgramTensor::view() const {
    return ProgramTensorView(storage_->data(), dtype_, access_, shape_, byte_strides_, 0, byte_size_);
}

Result<Unit, std::string> ProgramTensor::upload(const void *data, usize size, usize byte_offset) {
    if (data == nullptr || size == 0 || byte_offset > byte_size_ || size > byte_size_ - byte_offset) {
        return Err("Program Tensor upload range is invalid");
    }
    std::memcpy(reinterpret_cast<u8 *>(storage_->data()) + byte_offset, data, size);
    return Ok(unit);
}

Result<Unit, std::string> ProgramTensor::download(void *data, usize size, usize byte_offset) const {
    if (data == nullptr || size == 0 || byte_offset > byte_size_ || size > byte_size_ - byte_offset) {
        return Err("Program Tensor download range is invalid");
    }
    std::memcpy(data, reinterpret_cast<const u8 *>(storage_->data()) + byte_offset, size);
    return Ok(unit);
}

ProgramExecutable::ProgramExecutable(backend::SharedDeviceRuntime runtime, VernonProgramExecutable *executable,
                                     std::vector<ProgramParameter> parameters,
                                     std::vector<VernonProgramGraphicsControlsView> graphics_controls,
                                     std::shared_ptr<ProgramGraphState> graph_state)
    : runtime_(std::move(runtime)), executable_(executable), parameters_(std::move(parameters)),
      graphics_controls_(std::move(graphics_controls)), graph_state_(std::move(graph_state)) {}

ProgramExecutable::~ProgramExecutable() { vernonRuntimeProgramExecutableDestroy(executable_); }

Result<std::shared_ptr<ProgramExecutable>, std::string>
ProgramExecutable::create(backend::SharedDeviceRuntime runtime, VernonProgramExecutable *executable,
                          std::shared_ptr<ProgramGraphState> graph_state) {
    auto parameters = reflectParameters(executable);
    auto controls = reflectGraphicsControls(executable);
    if (!parameters || !controls) {
        vernonRuntimeProgramExecutableDestroy(executable);
        return Err(!parameters ? std::move(parameters).unwrap_err() : std::move(controls).unwrap_err());
    }
    return Ok(std::shared_ptr<ProgramExecutable>(
        new ProgramExecutable(std::move(runtime), executable, std::move(parameters).unwrap(),
                              std::move(controls).unwrap(), std::move(graph_state))));
}

const ProgramParameter *ProgramExecutable::findParameter(const std::string &name) const {
    const auto found = std::find_if(parameters_.begin(), parameters_.end(),
                                    [&](const ProgramParameter &parameter) { return parameter.name == name; });
    return found != parameters_.end() ? &*found : nullptr;
}

const VernonProgramGraphicsControlsView *ProgramExecutable::graphicsControls(usize index) const {
    return index < graphics_controls_.size() ? &graphics_controls_[index] : nullptr;
}

Result<ProgramTensor, std::string> ProgramExecutable::createTensor(const std::string &parameter, std::vector<u64> shape,
                                                                   const void *initial_data, usize initial_size) const {
    const ProgramParameter *reflection = findParameter(parameter);
    if (reflection == nullptr) {
        return Err("Unknown Program parameter: " + parameter);
    }
    if (reflection->kind != VERNON_PROGRAM_TENSOR) {
        return Err("Program parameter is not a Tensor: " + parameter);
    }
    if (!shapeMatches(reflection->static_shape, shape)) {
        return Err("Program Tensor shape does not match parameter: " + parameter);
    }
    return createTensor(reflection->dtype, std::move(shape), reflection->access, initial_data, initial_size);
}

Result<ProgramTensor, std::string> ProgramExecutable::createTensor(VernonDataType dtype, std::vector<u64> shape,
                                                                   VernonValueAccess access, const void *initial_data,
                                                                   usize initial_size) const {
    auto layout = contiguousLayout(dtype, shape);
    if (!layout) {
        return Err(std::move(layout).unwrap_err());
    }
    auto [strides, byte_size] = std::move(layout).unwrap();
    if ((initial_data == nullptr) != (initial_size == 0) || (initial_size != 0 && initial_size != byte_size)) {
        return Err("Program Tensor initial upload must exactly match its byte size");
    }
    ProgramTensor tensor(runtime_, dtype, access, std::move(shape), std::move(strides), byte_size);
    if (initial_data != nullptr) {
        auto uploaded = tensor.upload(initial_data, initial_size);
        if (!uploaded) {
            return Err(std::move(uploaded).unwrap_err());
        }
    }
    return Ok(std::move(tensor));
}

ProgramAsset::ProgramAsset(std::string id, backend::SharedDeviceRuntime runtime, VernonProgramBundle *bundle)
    : id_(std::move(id)), runtime_(std::move(runtime)), bundle_(bundle) {}

ProgramAsset::~ProgramAsset() { vernonRuntimeProgramBundleDestroy(bundle_); }

Result<std::shared_ptr<ProgramExecutable>, std::string> ProgramAsset::resolve() const { return resolve(nullptr); }

Result<std::shared_ptr<ProgramExecutable>, std::string> ProgramAsset::resolve(const ProgramVariant &variant) const {
    const std::vector<VernonProgramSpecialization> specializations = variant.nativeSpecializations();
    VernonProgramVariantSelector selector{};
    selector.struct_size = sizeof(selector);
    selector.specializations = specializations.data();
    selector.specialization_count = specializations.size();
    return resolve(&selector);
}

Result<std::shared_ptr<ProgramExecutable>, std::string>
ProgramAsset::resolve(const VernonProgramVariantSelector *selector) const {
    VernonProgramExecutable *executable = nullptr;
    if (vernonRuntimeResolveProgramResult(bundle_, selector, &executable) != VERNON_RUNTIME_OPERATION_OK) {
        return Err(runtimeError(runtime_->context(), "Failed to resolve Program variant"));
    }
    return ProgramExecutable::create(runtime_, executable);
}

} // namespace vernon::program
