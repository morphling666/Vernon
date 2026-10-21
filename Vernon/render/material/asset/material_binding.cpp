#include "material_binding.h"

#include "asset/asset_service.h"
#include "render/texture/texture_binding.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <utility>

namespace vernon::render::material {
namespace {

using program::ProgramParameter;
using program::ProgramValueLeaf;
using program::ProgramValuePathComponent;
using ValuePath = std::vector<ProgramValuePathComponent>;

bool sameComponent(const ProgramValuePathComponent &left, const ProgramValuePathComponent &right) {
    if (left.index.has_value() || right.index.has_value()) {
        return left.index.has_value() && right.index.has_value() && *left.index == *right.index;
    }
    return left.field == right.field;
}

bool startsWith(const ValuePath &path, const ValuePath &prefix) {
    return prefix.size() <= path.size() && std::equal(prefix.begin(), prefix.end(), path.begin(), sameComponent);
}

std::string describe(const std::string &parameter, const ValuePath &path) {
    std::string text = parameter;
    for (const ProgramValuePathComponent &component : path) {
        text += component.index.has_value() ? "[" + std::to_string(*component.index) + "]" : "." + component.field;
    }
    return text;
}

usize scalarSize(VernonDataType dtype) {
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

/// Rejects JSON members no leaf reads; missing members are reported while packing.
Result<Unit, std::string> checkValueMembers(const nlohmann::json &node, const ValuePath &path,
                                            const std::vector<ProgramValueLeaf> &leaves, const std::string &name) {
    const auto is_leaf = [&](const ValuePath &candidate) {
        return std::any_of(leaves.begin(), leaves.end(), [&](const ProgramValueLeaf &leaf) {
            return leaf.path.size() == candidate.size() && startsWith(leaf.path, candidate);
        });
    };
    const auto is_prefix = [&](const ValuePath &candidate) {
        return std::any_of(leaves.begin(), leaves.end(),
                           [&](const ProgramValueLeaf &leaf) { return startsWith(leaf.path, candidate); });
    };
    if (is_leaf(path)) {
        return Ok(unit);
    }
    if (node.is_object()) {
        for (const auto &[key, value] : node.items()) {
            ValuePath member = path;
            member.push_back({key, none});
            if (!is_prefix(member)) {
                return Err("material parameter '" + describe(name, member) + "' is not a field of its Struct");
            }
            auto checked = checkValueMembers(value, member, leaves, name);
            if (!checked) {
                return checked;
            }
        }
        return Ok(unit);
    }
    if (node.is_array()) {
        for (usize index = 0; index < node.size(); ++index) {
            ValuePath element = path;
            element.push_back({{}, Option<u64>(index)});
            if (!is_prefix(element)) {
                return Err("material parameter '" + describe(name, element) + "' is out of range");
            }
            auto checked = checkValueMembers(node[index], element, leaves, name);
            if (!checked) {
                return checked;
            }
        }
        return Ok(unit);
    }
    return Err("material parameter '" + describe(name, path) + "' must be a Struct or array");
}

void flatten(const nlohmann::json &node, const std::vector<u64> &shape, usize axis,
             std::vector<const nlohmann::json *> &scalars, bool &shaped) {
    if (axis == shape.size()) {
        scalars.push_back(&node);
        return;
    }
    if (!node.is_array() || node.size() != shape[axis]) {
        shaped = false;
        return;
    }
    for (const nlohmann::json &element : node) {
        flatten(element, shape, axis + 1, scalars, shaped);
    }
}

Result<Unit, std::string> writeScalar(const nlohmann::json &value, VernonDataType dtype, u8 *target) {
    const auto integer = [&](i64 minimum, i64 maximum) -> Option<i64> {
        if (!value.is_number_integer()) {
            return none;
        }
        if (value.is_number_unsigned()) {
            const u64 unsigned_value = value.get<u64>();
            return unsigned_value <= static_cast<u64>(maximum) ? Option<i64>(static_cast<i64>(unsigned_value)) : none;
        }
        const i64 signed_value = value.get<i64>();
        return signed_value >= minimum && signed_value <= maximum ? Option<i64>(signed_value) : none;
    };
    switch (dtype) {
    case VERNON_DATA_F32:
    case VERNON_DATA_F64:
        if (!value.is_number()) {
            return Err("must be a number");
        }
        if (dtype == VERNON_DATA_F32) {
            const f32 scalar = value.get<f32>();
            std::memcpy(target, &scalar, sizeof(scalar));
        } else {
            const f64 scalar = value.get<f64>();
            std::memcpy(target, &scalar, sizeof(scalar));
        }
        return Ok(unit);
    case VERNON_DATA_I32:
    case VERNON_DATA_U32:
    case VERNON_DATA_U8: {
        const bool is_signed = dtype == VERNON_DATA_I32;
        const i64 maximum = dtype == VERNON_DATA_I32   ? std::numeric_limits<i32>::max()
                            : dtype == VERNON_DATA_U32 ? std::numeric_limits<u32>::max()
                                                       : std::numeric_limits<u8>::max();
        const Option<i64> scalar = integer(is_signed ? std::numeric_limits<i32>::min() : 0, maximum);
        if (!scalar) {
            return Err(is_signed ? "must be an i32" : dtype == VERNON_DATA_U32 ? "must be a u32" : "must be a u8");
        }
        if (dtype == VERNON_DATA_I32) {
            const i32 narrowed = static_cast<i32>(*scalar);
            std::memcpy(target, &narrowed, sizeof(narrowed));
        } else if (dtype == VERNON_DATA_U32) {
            const u32 narrowed = static_cast<u32>(*scalar);
            std::memcpy(target, &narrowed, sizeof(narrowed));
        } else {
            *target = static_cast<u8>(*scalar);
        }
        return Ok(unit);
    }
    case VERNON_DATA_BOOL:
        if (!value.is_boolean()) {
            return Err("must be a boolean");
        }
        *target = value.get<bool>() ? 1 : 0;
        return Ok(unit);
    case VERNON_DATA_F16:
        break;
    }
    return Err("has a data type materials cannot author");
}

Result<std::vector<u8>, std::string> packValue(const ProgramParameter &parameter, const nlohmann::json &value,
                                               const std::string &name) {
    const program::ProgramValueLayout &layout = parameter.value_layout;
    auto members = checkValueMembers(value, {}, layout.leaves, name);
    if (!members) {
        return Err(std::move(members).unwrap_err());
    }
    std::vector<u8> bytes(layout.byte_size, 0);
    for (const ProgramValueLeaf &leaf : layout.leaves) {
        const std::string leaf_name = describe(name, leaf.path);
        const nlohmann::json *node = &value;
        for (const ProgramValuePathComponent &component : leaf.path) {
            if (component.index.has_value()) {
                node = node->is_array() && *component.index < node->size() ? &(*node)[*component.index] : nullptr;
            } else {
                const auto found = node->is_object() ? node->find(component.field) : node->end();
                node = node->is_object() && found != node->end() ? &*found : nullptr;
            }
            if (node == nullptr) {
                return Err("material parameter '" + leaf_name + "' is missing");
            }
        }
        std::vector<const nlohmann::json *> scalars;
        bool shaped = true;
        flatten(*node, leaf.shape, 0, scalars, shaped);
        if (!shaped || scalars.size() != leaf.scalar_count) {
            std::string shape;
            for (u64 extent : leaf.shape) {
                shape += (shape.empty() ? "" : "x") + std::to_string(extent);
            }
            return Err("material parameter '" + leaf_name + "' must have shape [" + shape + "]");
        }
        const usize size = scalarSize(leaf.dtype);
        if (size == 0 || leaf.byte_offset + (size * scalars.size()) > bytes.size()) {
            return Err("material parameter '" + leaf_name + "' has an inconsistent reflected layout");
        }
        for (usize index = 0; index < scalars.size(); ++index) {
            auto written = writeScalar(*scalars[index], leaf.dtype, bytes.data() + leaf.byte_offset + (index * size));
            if (!written) {
                return Err("material parameter '" + leaf_name + "' " + written.unwrap_err());
            }
        }
    }
    return Ok(std::move(bytes));
}

template <typename Enum, usize Size>
Result<Enum, std::string> samplerField(const nlohmann::json &json, const char *key, Enum fallback,
                                       const std::array<std::pair<std::string_view, Enum>, Size> &names) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(fallback);
    }
    if (found->is_string()) {
        for (const auto &[name, item] : names) {
            if (name == found->get_ref<const std::string &>()) {
                return Ok(item);
            }
        }
    }
    std::string message = std::string(key) + " must be one of";
    for (const auto &[name, item] : names) {
        message += " '" + std::string(name) + "'";
    }
    return Err(std::move(message));
}

constexpr std::array<std::pair<std::string_view, SamplerAddressMode>, 3> address_modes = {{
    {"repeat", SamplerAddressMode::Repeat},
    {"clamp_to_edge", SamplerAddressMode::ClampToEdge},
    {"mirrored_repeat", SamplerAddressMode::MirroredRepeat},
}};
constexpr std::array<std::pair<std::string_view, SamplerFilter>, 2> filters = {{
    {"nearest", SamplerFilter::Nearest},
    {"linear", SamplerFilter::Linear},
}};
constexpr std::array<std::pair<std::string_view, SamplerMipmapMode>, 2> mipmap_modes = {{
    {"nearest", SamplerMipmapMode::Nearest},
    {"linear", SamplerMipmapMode::Linear},
}};

template <typename Enum, usize Size>
std::string samplerName(Enum value, const std::array<std::pair<std::string_view, Enum>, Size> &names) {
    for (const auto &[name, item] : names) {
        if (item == value) {
            return std::string(name);
        }
    }
    return {};
}

/// Same fields and defaults as the `sampler` object of `*.texture.json`.
Result<SamplerDescriptor2D, std::string> parseSampler(const nlohmann::json &json) {
    if (!json.is_object()) {
        return Err("must be a sampler object");
    }
    constexpr std::array<std::string_view, 6> keys = {"address_u",  "address_v",   "min_filter",
                                                      "mag_filter", "mipmap_mode", "max_anisotropy"};
    for (const auto &[key, value] : json.items()) {
        if (std::find(keys.begin(), keys.end(), key) == keys.end()) {
            return Err("has unknown sampler field '" + key + "'");
        }
    }
    SamplerDescriptor2D sampler;
    for (usize axis = 0; axis < sampler.address_modes.size(); ++axis) {
        auto mode =
            samplerField(json, axis == 0 ? "address_u" : "address_v", SamplerAddressMode::Repeat, address_modes);
        if (!mode) {
            return Err(std::move(mode).unwrap_err());
        }
        sampler.address_modes[axis] = mode.unwrap();
    }
    auto min_filter = samplerField(json, "min_filter", SamplerFilter::Linear, filters);
    if (!min_filter) {
        return Err(std::move(min_filter).unwrap_err());
    }
    sampler.min_filter = min_filter.unwrap();
    auto mag_filter = samplerField(json, "mag_filter", SamplerFilter::Linear, filters);
    if (!mag_filter) {
        return Err(std::move(mag_filter).unwrap_err());
    }
    sampler.mag_filter = mag_filter.unwrap();
    auto mipmap_mode = samplerField(json, "mipmap_mode", SamplerMipmapMode::Linear, mipmap_modes);
    if (!mipmap_mode) {
        return Err(std::move(mipmap_mode).unwrap_err());
    }
    sampler.mipmap_mode = mipmap_mode.unwrap();
    const auto anisotropy = json.find("max_anisotropy");
    if (anisotropy != json.end()) {
        if (!anisotropy->is_number() || anisotropy->get<f64>() < 1.0 || anisotropy->get<f64>() > 16.0) {
            return Err("max_anisotropy must be a number in [1, 16]");
        }
        sampler.max_anisotropy = anisotropy->get<f32>();
    }
    return Ok(sampler);
}

bool isMaterialSlot(const ProgramParameter &parameter) {
    return parameter.name.compare(0, material_slot_prefix.size(), material_slot_prefix) == 0;
}

/// Binding-group fields nest as JSON objects, so `material.layer.params` is `parameters["layer"]["params"]`.
Result<Unit, std::string> checkGroupMembers(const nlohmann::json &group, const std::string &prefix,
                                            const std::vector<const ProgramParameter *> &slots) {
    for (const auto &[key, value] : group.items()) {
        const std::string path = prefix + key;
        const std::string slot = std::string(material_slot_prefix) + path;
        const bool exact = std::any_of(slots.begin(), slots.end(),
                                       [&](const ProgramParameter *parameter) { return parameter->name == slot; });
        if (exact) {
            continue;
        }
        const bool nested = std::any_of(slots.begin(), slots.end(), [&](const ProgramParameter *parameter) {
            return parameter->name.compare(0, slot.size() + 1, slot + ".") == 0;
        });
        if (!nested) {
            return Err("material parameter '" + path + "' names no field of the surface type");
        }
        if (!value.is_object()) {
            return Err("material parameter '" + path + "' must be an object of binding-group fields");
        }
        auto checked = checkGroupMembers(value, path + ".", slots);
        if (!checked) {
            return checked;
        }
    }
    return Ok(unit);
}

const nlohmann::json *groupMember(const nlohmann::json &parameters, const std::string &path) {
    const nlohmann::json *node = &parameters;
    usize begin = 0;
    while (true) {
        const usize dot = path.find('.', begin);
        const std::string key = path.substr(begin, dot == std::string::npos ? std::string::npos : dot - begin);
        if (!node->is_object()) {
            return nullptr;
        }
        const auto found = node->find(key);
        if (found == node->end()) {
            return nullptr;
        }
        node = &*found;
        if (dot == std::string::npos) {
            return node;
        }
        begin = dot + 1;
    }
}

} // namespace

nlohmann::json samplerJson(const SamplerDescriptor2D &sampler) {
    return {
        {"address_u", samplerName(sampler.address_modes[0], address_modes)},
        {"address_v", samplerName(sampler.address_modes[1], address_modes)},
        {"min_filter", samplerName(sampler.min_filter, filters)},
        {"mag_filter", samplerName(sampler.mag_filter, filters)},
        {"mipmap_mode", samplerName(sampler.mipmap_mode, mipmap_modes)},
        {"max_anisotropy", sampler.max_anisotropy},
    };
}

Result<program::ProgramVariant, std::string> materialProgramVariant(const GeometryIdentity &geometry,
                                                                    const std::string *surface) {
    program::ProgramVariant variant;
    auto geometry_set = variant.set("GEOMETRY", program::ProgramTypeValue{std::string(geometry.geometry)});
    if (!geometry_set) {
        return Err(std::move(geometry_set).unwrap_err());
    }
    if (surface == nullptr) {
        return Ok(std::move(variant));
    }
    for (auto set : {variant.set("MATERIAL", program::ProgramTypeValue{*surface}),
                     variant.set("GEOMETRY_DATA", program::ProgramTypeValue{std::string(geometry.surface_data)})}) {
        if (!set) {
            return Err(std::move(set).unwrap_err());
        }
    }
    return Ok(std::move(variant));
}

Result<std::shared_ptr<program::ProgramExecutable>, std::string>
resolveMaterialProgram(MaterialContext context, const Material &material, const GeometryIdentity &geometry) {
    const asset::AssetId id = materialProgramId(context, material.surface());
    auto asset = asset::AssetService::load<program::ProgramAsset>(id);
    if (!asset) {
        return Err("material " + material.id().string() + " needs Program " + id.string() + ": " + asset.unwrap_err());
    }
    auto variant = materialProgramVariant(geometry, contextReadsSurface(context) ? &material.surface() : nullptr);
    if (!variant) {
        return Err(std::move(variant).unwrap_err());
    }
    auto executable = asset.unwrap()->resolve(variant.unwrap());
    if (!executable) {
        return Err("Program " + id.string() + " has no variant for geometry " + std::string(geometry.geometry) + ": " +
                   executable.unwrap_err());
    }
    return executable;
}

Result<MaterialBindings, std::string> MaterialBindings::compile(const program::ProgramExecutable &program,
                                                                const nlohmann::json &parameters) {
    if (!parameters.is_object()) {
        return Err("material parameters must be an object");
    }
    std::vector<const ProgramParameter *> slots;
    for (const ProgramParameter &parameter : program.parameters()) {
        if (isMaterialSlot(parameter)) {
            slots.push_back(&parameter);
        }
    }
    auto members = checkGroupMembers(parameters, "", slots);
    if (!members) {
        return Err(std::move(members).unwrap_err());
    }
    MaterialBindings bindings;
    for (const ProgramParameter *slot : slots) {
        const std::string path = slot->name.substr(material_slot_prefix.size());
        const nlohmann::json *value = groupMember(parameters, path);
        if (value == nullptr) {
            return Err("material parameter '" + path + "' is missing");
        }
        switch (slot->kind) {
        case VERNON_PROGRAM_TENSOR: {
            if (!slot->static_shape.empty() || slot->access != VERNON_ACCESS_READ) {
                return Err("material parameter '" + path +
                           "' is a storage view; materials provide only values, textures and samplers");
            }
            auto bytes = packValue(*slot, *value, path);
            if (!bytes) {
                return Err(std::move(bytes).unwrap_err());
            }
            bindings.values_.push_back({slot->name, std::move(bytes).unwrap()});
            break;
        }
        case VERNON_PROGRAM_IMAGE: {
            if (!value->is_string()) {
                return Err("material parameter '" + path + "' must be a texture asset id");
            }
            asset::AssetId texture(value->get<std::string>());
            auto valid = texture.validate();
            if (!valid) {
                return Err("material parameter '" + path + "': " + valid.unwrap_err());
            }
            const VernonTextureDimension dimension =
                slot->image_constraint ? slot->image_constraint->dimension : VERNON_TEXTURE_2D;
            bindings.images_.push_back({slot->name, std::move(texture), dimension});
            break;
        }
        case VERNON_PROGRAM_SAMPLER: {
            auto sampler = parseSampler(*value);
            if (!sampler) {
                return Err("material parameter '" + path + "' " + sampler.unwrap_err());
            }
            bindings.samplers_.push_back({slot->name, sampler.unwrap()});
            break;
        }
        }
    }
    return Ok(std::move(bindings));
}

namespace {

template <typename TextureType>
Result<program::ProgramImageBinding, std::string> loadedImage(const asset::AssetId &texture) {
    auto loaded = asset::AssetService::load<TextureType>(texture);
    if (!loaded) {
        return Err("texture " + texture.string() + ": " + loaded.unwrap_err());
    }
    auto binding = programImageBinding(*loaded.unwrap());
    if (!binding) {
        return Err("texture " + texture.string() + ": " + binding.unwrap_err());
    }
    return binding;
}

} // namespace

Result<program::ProgramImageBinding, std::string>
AssetMaterialResourceResolver::image(const asset::AssetId &texture, VernonTextureDimension dimension) {
    switch (dimension) {
    case VERNON_TEXTURE_2D:
        return loadedImage<Texture2D>(texture);
    case VERNON_TEXTURE_2D_ARRAY:
        return loadedImage<Texture2DArray>(texture);
    default:
        return Err("texture " + texture.string() + ": materials bind only 2d and 2d_array textures");
    }
}

Result<program::ProgramSamplerBinding, std::string>
AssetMaterialResourceResolver::sampler(const SamplerDescriptor2D &descriptor) {
    auto acquired = samplers_.acquire(descriptor);
    if (!acquired) {
        return Err(std::move(acquired).unwrap_err());
    }
    program::ProgramSamplerBinding binding;
    binding.sampler = *acquired.unwrap();
    binding.retained_resource = acquired.unwrap();
    return Ok(std::move(binding));
}

Result<Unit, std::string> bindMaterial(program::ProgramBindingSet &bindings, const MaterialBindings &material,
                                       MaterialResourceResolver &resources) {
    for (const MaterialBindings::Value &value : material.values()) {
        auto bound = bindings.bindValue(value.parameter, value.bytes.data(), value.bytes.size());
        if (!bound) {
            return bound;
        }
    }
    for (const MaterialBindings::Image &image : material.images()) {
        auto resolved = resources.image(image.texture, image.dimension);
        if (!resolved) {
            return Err(image.parameter + ": " + resolved.unwrap_err());
        }
        auto bound = bindings.bind(image.parameter, resolved.unwrap());
        if (!bound) {
            return bound;
        }
    }
    for (const MaterialBindings::Sampler &sampler : material.samplers()) {
        auto resolved = resources.sampler(sampler.descriptor);
        if (!resolved) {
            return Err(sampler.parameter + ": " + resolved.unwrap_err());
        }
        auto bound = bindings.bind(sampler.parameter, resolved.unwrap());
        if (!bound) {
            return bound;
        }
    }
    return Ok(unit);
}

} // namespace vernon::render::material
