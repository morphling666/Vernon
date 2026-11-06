#include "render/frame/render_graph.h"

#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "program/core/program_graph.h"
#include "program/core/program_schedule.h"
#include "render/texture/sampler_cache.h"
#include "render/texture/texture_binding.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <numeric>
#include <utility>

namespace vernon::render {
namespace {

std::atomic<u64> retire_wait_nanoseconds{0};

struct ParameterDeclaration {
    enum class Kind : u8 { Texture, Sampler, Value, PerDraw, Buffer };
    Kind kind{};
    /// The parameter, or the prefix of a per-draw group.
    std::string name;
    GraphTexture texture;
    SamplerDescriptor3D sampler;
    program::ProgramBufferBinding buffer;
    PlaceholderBinder binder;
};

struct PassDeclaration {
    GraphPassDesc desc;
    std::vector<ParameterDeclaration> parameters;
    std::vector<GraphColorAttachment> colors;
    /// At most one, which compile checks.
    std::vector<GraphDepthAttachment> depths;
};

struct TextureDeclaration {
    GraphTextureDesc desc;
    bool imported{false};
};

/// One texture a pass touches. `requires_contents` marks a read of what earlier passes wrote: a sampled or storage
/// read, or an attachment that loads. A read-write storage binding reads only what its own pass wrote, so it is a
/// write and a read but requires nothing.
struct TextureAccess {
    u32 texture{};
    bool reads{};
    bool writes{};
    bool requires_contents{};
    TextureUsage usage{TextureUsage::None};
    /// The exported parameter for a binding; empty for an attachment.
    std::string parameter;
};

using Image = std::variant<Texture2D, Texture3D, TextureCubeMap>;

const TextureTrait &trait(const Image &image) {
    return std::visit([](const auto &texture) -> const TextureTrait & { return texture; }, image);
}

bool startsWith(std::string_view text, std::string_view prefix) { return text.substr(0, prefix.size()) == prefix; }

/// A handle is only ever minted by the graph's builder, so one out of range is a caller bug.
template <typename Items> auto &checkedAt(Items &items, u32 index, const char *kind) {
    if (index >= items.size()) {
        utils::raw_panic(std::string("a ") + kind + " handle names nothing in this render graph");
    }
    return items[index];
}

bool isGraphics(const GraphPassDesc &desc) { return desc.kind != GraphPassKind::Compute; }

std::array<u32, 3> textureSize(const GraphTextureDesc &desc, std::array<u32, 2> extent) {
    if (const auto *fixed = std::get_if<std::array<u32, 3>>(&desc.extent)) {
        return *fixed;
    }
    const u32 divisor = std::get<FrameRelative>(desc.extent).divisor;
    return {(extent[0] + divisor - 1) / divisor, (extent[1] + divisor - 1) / divisor, 1};
}

/// The upload type and texel size of a format a texture can start at zero in.
Option<std::pair<TextureDataType, usize>> zeroTexel(TextureFormat format) {
    switch (format) {
    case TextureFormat::RGBA8UNorm:
        return std::pair{TextureDataType::UInt8, usize{4}};
    case TextureFormat::RGBA16Float:
        return std::pair{TextureDataType::Float16, usize{8}};
    case TextureFormat::RGBA32Float:
        return std::pair{TextureDataType::Float32, usize{16}};
    default:
        return none;
    }
}

template <typename Typed>
Result<Image, std::string> createTyped(const TextureCreateInfo &info, const std::vector<TextureUpload> &uploads) {
    Typed texture;
    auto created = texture.createTexture(defaultResidentStorage(), info, TextureUploads{uploads.data(), uploads.size()},
                                         samplerDescriptor3D(Typed::defaultTextureSampler()));
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    return Ok(Image(std::move(texture)));
}

Result<Image, std::string> createImage(const GraphTextureDesc &desc, std::array<u32, 3> size, TextureUsage usage,
                                       bool zero) {
    TextureCreateInfo info;
    info.dimension = desc.dimension;
    info.extent = size;
    info.array_layers = desc.dimension == TextureDimension::Cube ? static_cast<u32>(texture_cube_face_count) : 1;
    info.format = desc.format;
    info.usage = usage;
    std::vector<u8> zeros;
    std::vector<TextureUpload> uploads;
    if (zero) {
        const auto texel = zeroTexel(desc.format);
        if (!texel) {
            return Err("texture " + desc.name +
                       " starts at zero, which needs an RGBA8UNorm, RGBA16Float or "
                       "RGBA32Float format");
        }
        zeros.assign(static_cast<usize>(size[0]) * size[1] * size[2] * texel->second, 0);
        for (u32 layer = 0; layer < info.array_layers; ++layer) {
            TextureUpload upload;
            upload.array_layer = layer;
            upload.size = size;
            upload.data_type = texel->first;
            upload.data = zeros.data();
            uploads.push_back(upload);
        }
    }
    Result<Image, std::string> created =
        Err("texture " + desc.name + " has a dimension the render graph cannot create");
    switch (desc.dimension) {
    case TextureDimension::Texture2D:
        created = createTyped<Texture2D>(info, uploads);
        break;
    case TextureDimension::Texture3D:
        created = createTyped<Texture3D>(info, uploads);
        break;
    case TextureDimension::Cube:
        created = createTyped<TextureCubeMap>(info, uploads);
        break;
    default:
        break;
    }
    if (!created) {
        return Err("texture " + desc.name + ": " + created.unwrap_err());
    }
    return created;
}

Result<Unit, std::string> checkTexture(const TextureDeclaration &texture) {
    const GraphTextureDesc &desc = texture.desc;
    if (desc.name.empty()) {
        return Err("a render graph texture needs a name");
    }
    if (texture.imported && desc.dimension == TextureDimension::Texture3D) {
        return Err("imported texture " + desc.name + " is 3D, but only 2D and cube textures can be supplied");
    }
    if (const auto *relative = std::get_if<FrameRelative>(&desc.extent)) {
        if (relative->divisor == 0) {
            return Err("texture " + desc.name + " divides the frame extent by zero");
        }
        if (desc.dimension != TextureDimension::Texture2D) {
            return Err("texture " + desc.name + " is frame-relative, which only 2D textures can be");
        }
        return Ok(unit);
    }
    const auto &size = std::get<std::array<u32, 3>>(desc.extent);
    const bool flat = desc.dimension != TextureDimension::Texture3D;
    if (size[0] == 0 || size[1] == 0 || size[2] == 0 || (flat && size[2] != 1) ||
        (desc.dimension == TextureDimension::Cube && size[0] != size[1])) {
        return Err("texture " + desc.name + " has an extent its dimension cannot have");
    }
    return Ok(unit);
}

} // namespace

const FramePassTiming *FrameTimings::find(std::string_view pass) const {
    const auto span = std::find_if(spans.begin(), spans.end(), [&](const FramePassTiming &timing) {
        return std::find(timing.passes.begin(), timing.passes.end(), pass) != timing.passes.end();
    });
    return span == spans.end() ? nullptr : &*span;
}

Option<FramePassTelemetry> RenderGraphTelemetry::pass(std::string_view label) const {
    const auto found = std::find_if(passes.begin(), passes.end(),
                                    [&](const FramePassTelemetry &entry) { return entry.pass == label; });
    return found == passes.end() ? Option<FramePassTelemetry>(none) : Option<FramePassTelemetry>(*found);
}

struct RenderGraphBuilder::Declarations {
    std::vector<TextureDeclaration> textures;
    std::vector<PassDeclaration> passes;
};

template <typename Add> PassBuilder &PassBuilder::declare(Add &&add) {
    std::vector<PassDeclaration> &passes = builder_->declarations_->passes;
    if (pass_.index >= passes.size()) {
        utils::raw_panic("a pass builder was used after its render graph compiled");
    }
    add(passes[pass_.index]);
    return *this;
}

PassBuilder &PassBuilder::texture(std::string parameter, GraphTexture texture) {
    return declare([&](PassDeclaration &pass) {
        ParameterDeclaration declaration;
        declaration.kind = ParameterDeclaration::Kind::Texture;
        declaration.name = std::move(parameter);
        declaration.texture = texture;
        pass.parameters.push_back(std::move(declaration));
    });
}

PassBuilder &PassBuilder::sampler(std::string parameter, const SamplerDescriptor3D &descriptor) {
    return declare([&](PassDeclaration &pass) {
        ParameterDeclaration declaration;
        declaration.kind = ParameterDeclaration::Kind::Sampler;
        declaration.name = std::move(parameter);
        declaration.sampler = descriptor;
        pass.parameters.push_back(std::move(declaration));
    });
}

PassBuilder &PassBuilder::value(std::string parameter) {
    return declare([&](PassDeclaration &pass) {
        ParameterDeclaration declaration;
        declaration.kind = ParameterDeclaration::Kind::Value;
        declaration.name = std::move(parameter);
        pass.parameters.push_back(std::move(declaration));
    });
}

PassBuilder &PassBuilder::buffer(std::string parameter, program::ProgramBufferBinding initial) {
    return declare([&](PassDeclaration &pass) {
        ParameterDeclaration declaration;
        declaration.kind = ParameterDeclaration::Kind::Buffer;
        declaration.name = std::move(parameter);
        declaration.buffer = std::move(initial);
        pass.parameters.push_back(std::move(declaration));
    });
}

PassBuilder &PassBuilder::perDraw(std::string prefix, PlaceholderBinder binder) {
    return declare([&](PassDeclaration &pass) {
        ParameterDeclaration declaration;
        declaration.kind = ParameterDeclaration::Kind::PerDraw;
        declaration.name = std::move(prefix);
        declaration.binder = std::move(binder);
        pass.parameters.push_back(std::move(declaration));
    });
}

PassBuilder &PassBuilder::color(const GraphColorAttachment &attachment) {
    return declare([&](PassDeclaration &pass) { pass.colors.push_back(attachment); });
}

PassBuilder &PassBuilder::depth(const GraphDepthAttachment &attachment) {
    return declare([&](PassDeclaration &pass) { pass.depths.push_back(attachment); });
}

RenderGraphBuilder::RenderGraphBuilder() : declarations_(std::make_unique<Declarations>()) {}

RenderGraphBuilder::~RenderGraphBuilder() = default;

GraphTexture RenderGraphBuilder::createTexture(GraphTextureDesc desc) {
    declarations_->textures.push_back({std::move(desc), false});
    return {static_cast<u32>(declarations_->textures.size() - 1)};
}

GraphTexture RenderGraphBuilder::importTexture(std::string name, TextureDimension dimension, TextureFormat format) {
    GraphTextureDesc desc;
    desc.name = std::move(name);
    desc.dimension = dimension;
    desc.format = format;
    // The extent of the zero placeholder bound until the first frame supplies the texture.
    desc.extent = std::array<u32, 3>{1, 1, 1};
    declarations_->textures.push_back({std::move(desc), true});
    return {static_cast<u32>(declarations_->textures.size() - 1)};
}

PassBuilder RenderGraphBuilder::addPass(GraphPassDesc desc) {
    declarations_->passes.push_back({std::move(desc), {}, {}, {}});
    return {*this, {static_cast<u32>(declarations_->passes.size() - 1)}};
}

struct RenderGraph::State {
    struct TextureState {
        GraphTextureDesc desc;
        bool imported{false};
        TextureUsage usage{TextureUsage::None};
        /// A pass attaches it.
        bool attachment{false};
        /// A pass binds it to a parameter.
        bool binding{false};
        /// Graph-owned, or an imported texture's zero placeholder; none exactly for an import without a binding.
        Option<Image> image;
        /// What the caller supplied for the coming frame.
        Option<Image> provided;
        /// The exported parameters bound to the texture, which resize and a newly supplied import rebind.
        std::vector<std::string> bound_parameters;
        /// The resource `bound_parameters` are bound to.
        std::shared_ptr<TextureResource> bound;
    };

    struct PassState {
        PassDeclaration declaration;
        std::string prefix;
        std::shared_ptr<program::ProgramExecutable> program;
        /// The ordinal among the graphics nodes, which names the pass to pipelines, targets, recordings and telemetry.
        Option<usize> graphics;
        std::vector<TextureAccess> accesses;
        /// What every frame draws; created by the first `record`.
        std::shared_ptr<program::ProgramRecording> recording;
    };

    /// A frame the linked schedule called.
    struct PendingFrame {
        u64 frame{};
        program::ProgramScheduleCall call;
    };

    std::vector<TextureState> textures;
    // In declaration order, which `GraphPass` indexes; `order` is the execution order.
    std::vector<PassState> passes;
    std::vector<usize> order;
    std::array<u32, 2> extent{};
    std::shared_ptr<program::ProgramExecutable> frame;
    /// The frame linked once (VernonDSL `architecture_v2.md` section 16.2), which every frame calls.
    std::unique_ptr<program::ProgramSchedule> schedule;
    std::unique_ptr<program::ProgramBindingSet> bindings;
    std::unique_ptr<SamplerCache> samplers;
    RenderGraphTelemetry telemetry;
    // Frame f is pending in slot f % frames_in_flight.
    std::array<Option<PendingFrame>, frames_in_flight> in_flight;
    u64 submitted_frames{};

    Result<Unit, std::string> compile(RenderGraphBuilder::Declarations declarations, std::array<u32, 2> size) {
        if (size[0] == 0 || size[1] == 0) {
            return Err("frame extent must be non-zero");
        }
        if (declarations.passes.empty()) {
            return Err("a render graph needs at least one pass");
        }
        extent = size;
        for (TextureDeclaration &texture : declarations.textures) {
            auto checked = checkTexture(texture);
            if (!checked) {
                return checked;
            }
            textures.push_back({std::move(texture.desc), texture.imported});
        }
        for (PassDeclaration &pass : declarations.passes) {
            std::string prefix = pass.desc.label + ".";
            passes.push_back({std::move(pass), std::move(prefix)});
        }
        order.resize(passes.size());
        std::iota(order.begin(), order.end(), usize{0});
        std::stable_sort(order.begin(), order.end(), [&](usize left, usize right) {
            return passes[left].declaration.desc.stage < passes[right].declaration.desc.stage;
        });
        auto checked = checkPasses();
        if (!checked) {
            return checked;
        }
        auto linked = link();
        if (!linked) {
            return linked;
        }
        auto resolved = resolveAccesses();
        if (!resolved) {
            return resolved;
        }
        auto accessed = checkAccesses();
        if (!accessed) {
            return accessed;
        }
        auto created = createTextures();
        if (!created) {
            return created;
        }
        auto bound = bind();
        if (!bound) {
            return bound;
        }
        auto linked_frame = program::ProgramSchedule::link(frame);
        if (!linked_frame) {
            return Err("the frame does not link as a schedule: " + linked_frame.unwrap_err());
        }
        schedule = std::move(linked_frame).unwrap();
        // A device that cannot time its calls reports no timings.
        return schedule->setTimings(true);
    }

    Result<Unit, std::string> checkPasses() const {
        for (usize index = 0; index < passes.size(); ++index) {
            const PassDeclaration &pass = passes[index].declaration;
            const std::string &label = pass.desc.label;
            if (label.empty() || label.find('.') != std::string::npos) {
                return Err("a render graph pass needs a label without '.'");
            }
            for (usize other = 0; other < index; ++other) {
                if (passes[other].declaration.desc.label == label) {
                    return Err("two passes are labelled " + label);
                }
            }
            const bool graphics = isGraphics(pass.desc);
            if (!graphics && (!pass.colors.empty() || !pass.depths.empty())) {
                return Err("compute pass " + label + " declares attachments");
            }
            if (graphics && pass.colors.empty() && pass.depths.empty()) {
                return Err("graphics pass " + label + " declares no attachment");
            }
            if (pass.depths.size() > 1) {
                return Err("pass " + label + " declares more than one depth attachment");
            }
            if ((pass.desc.kind == GraphPassKind::Bound) != (pass.desc.vertices != 0)) {
                return Err("pass " + label + " must draw a vertex count exactly when it is a bound pass");
            }
            std::vector<GraphTexture> attached;
            for (const GraphColorAttachment &color : pass.colors) {
                if (std::any_of(pass.colors.begin(), pass.colors.end(), [&](const GraphColorAttachment &other) {
                        return &other != &color && other.location == color.location;
                    })) {
                    return Err("pass " + label + " declares two color attachments at one location");
                }
                attached.push_back(color.texture);
            }
            for (const GraphDepthAttachment &depth : pass.depths) {
                attached.push_back(depth.texture);
            }
            const auto isAttached = [&](GraphTexture texture) {
                return std::any_of(attached.begin(), attached.end(),
                                   [&](GraphTexture other) { return other.index == texture.index; });
            };
            for (usize position = 0; position < attached.size(); ++position) {
                const GraphTexture texture = attached[position];
                if (texture.index >= textures.size() ||
                    textures[texture.index].desc.dimension != TextureDimension::Texture2D) {
                    return Err("pass " + label + " attaches a texture that is not a 2D texture this graph declares");
                }
                if (std::any_of(attached.begin(), attached.begin() + static_cast<std::ptrdiff_t>(position),
                                [&](GraphTexture other) { return other.index == texture.index; })) {
                    return Err("pass " + label + " attaches texture " + textures[texture.index].desc.name + " twice");
                }
            }
            for (const ParameterDeclaration &parameter : pass.parameters) {
                if (parameter.kind == ParameterDeclaration::Kind::PerDraw &&
                    (parameter.name.empty() || parameter.name.back() != '.')) {
                    return Err("pass " + label + " declares per-draw group '" + parameter.name +
                               "', which must end in '.'");
                }
                if (parameter.kind != ParameterDeclaration::Kind::Texture) {
                    continue;
                }
                if (parameter.texture.index >= textures.size()) {
                    return Err("pass " + label + " binds '" + parameter.name +
                               "' to a texture this graph does not declare");
                }
                if (isAttached(parameter.texture)) {
                    return Err("pass " + label + " binds '" + parameter.name + "' to texture " +
                               textures[parameter.texture.index].desc.name + ", which it also attaches");
                }
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> link() {
        std::vector<asset::AssetHandle<program::ProgramAsset>> assets;
        for (const usize index : order) {
            const std::string &id = passes[index].declaration.desc.program;
            auto loaded = asset::AssetService::load<program::ProgramAsset>(id);
            if (!loaded) {
                return Err("render graph needs Program " + id + ": " + loaded.unwrap_err());
            }
            assets.push_back(std::move(loaded).unwrap());
        }
        auto created = program::ProgramGraph::create(*assets.front());
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        program::ProgramGraph graph = std::move(created).unwrap();
        // Shared images are bound, not linked (frame_graph.md section 3), so the order nodes are added is the only
        // thing that orders a pass's writes before the later passes that read them.
        usize graphics_nodes = 0;
        for (usize position = 0; position < order.size(); ++position) {
            PassState &pass = passes[order[position]];
            const GraphPassDesc &desc = pass.declaration.desc;
            const program::ProgramAsset &asset = *assets[position];
            auto added = desc.variant ? graph.add(asset, *desc.variant, desc.label) : graph.add(asset, desc.label);
            auto program = desc.variant ? asset.resolve(*desc.variant) : asset.resolve();
            if (!added || !program) {
                return Err("pass " + desc.label + ": " + (!added ? added.unwrap_err() : program.unwrap_err()));
            }
            pass.program = std::move(program).unwrap();
            if (isGraphics(desc)) {
                pass.graphics = graphics_nodes++;
            }
            for (const program::ProgramParameter &parameter : pass.program->parameters()) {
                auto boundary = added.unwrap().boundary(VERNON_PROGRAM_BOUNDARY_INPUT, parameter.name);
                if (!boundary) {
                    return Err(pass.prefix + parameter.name + ": " + boundary.unwrap_err());
                }
                auto exported = graph.exportBoundary(boundary.unwrap(), pass.prefix + parameter.name);
                if (!exported) {
                    return exported;
                }
            }
        }
        auto resolved = graph.resolve();
        if (!resolved) {
            return Err(std::move(resolved).unwrap_err());
        }
        frame = std::move(resolved).unwrap();
        if (frame->graphicsNodeCount() != graphics_nodes) {
            return Err("the passes declared as graphics differ from the graphics nodes of their Programs");
        }
        return Ok(unit);
    }

    /// Matches every Program parameter with its one declaration and derives the texture accesses from reflection.
    Result<Unit, std::string> resolveAccesses() {
        for (PassState &pass : passes) {
            const std::string &label = pass.declaration.desc.label;
            const std::vector<ParameterDeclaration> &declared = pass.declaration.parameters;
            std::vector<bool> used(declared.size(), false);
            for (const program::ProgramParameter &parameter : pass.program->parameters()) {
                Option<usize> match;
                for (usize index = 0; index < declared.size(); ++index) {
                    const ParameterDeclaration &declaration = declared[index];
                    const bool matches = declaration.kind == ParameterDeclaration::Kind::PerDraw
                                             ? startsWith(parameter.name, declaration.name)
                                             : parameter.name == declaration.name;
                    if (!matches) {
                        continue;
                    }
                    if (match) {
                        return Err("pass " + label + " declares parameter '" + parameter.name + "' more than once");
                    }
                    match = index;
                }
                if (!match) {
                    return Err("pass " + label + " has parameter '" + parameter.name + "', which it does not declare");
                }
                used[*match] = true;
                auto access = resolveAccess(pass, declared[*match], parameter);
                if (!access) {
                    return Err(std::move(access).unwrap_err());
                }
                if (access.unwrap()) {
                    textures[access.unwrap()->texture].binding = true;
                    pass.accesses.push_back(std::move(*access.unwrap()));
                }
            }
            for (usize index = 0; index < declared.size(); ++index) {
                if (!used[index]) {
                    return Err("pass " + label + " declares '" + declared[index].name + "', which its Program lacks");
                }
            }
            const auto attachment = [&](GraphTexture texture, program::ProgramAttachmentLoadOperation load,
                                        TextureUsage usage) {
                const bool loads = load == program::ProgramAttachmentLoadOperation::Preserve;
                pass.accesses.push_back({texture.index, loads, true, loads, usage, {}});
                textures[texture.index].attachment = true;
            };
            for (const GraphColorAttachment &color : pass.declaration.colors) {
                attachment(color.texture, color.load, TextureUsage::ColorAttachment);
            }
            for (const GraphDepthAttachment &depth : pass.declaration.depths) {
                attachment(depth.texture, depth.load, TextureUsage::DepthStencilAttachment);
            }
        }
        return Ok(unit);
    }

    Result<Option<TextureAccess>, std::string> resolveAccess(const PassState &pass,
                                                             const ParameterDeclaration &declaration,
                                                             const program::ProgramParameter &parameter) const {
        const std::string described = "pass " + pass.declaration.desc.label + " parameter '" + parameter.name + "'";
        switch (declaration.kind) {
        case ParameterDeclaration::Kind::Texture: {
            if (parameter.kind != VERNON_PROGRAM_IMAGE || !parameter.image_constraint) {
                return Err(described + " is declared a texture but is not an image");
            }
            TextureAccess access;
            access.texture = declaration.texture.index;
            access.parameter = pass.prefix + parameter.name;
            const VernonProgramImageConstraintView &constraint = *parameter.image_constraint;
            // A storage binding the Program also samples needs both usages: the sample result class is NONE only for
            // an image that is never sampled (VernonDSL specs/runtime/image_resources.md section 3).
            const TextureUsage sampled =
                constraint.sample_result_class != VERNON_IMAGE_SAMPLE_NONE ? TextureUsage::Sampled : TextureUsage::None;
            if (constraint.binding_role == VERNON_IMAGE_BINDING_SAMPLED) {
                access.reads = true;
                access.requires_contents = true;
                access.usage = TextureUsage::Sampled;
            } else if (constraint.binding_role == VERNON_IMAGE_BINDING_STORAGE) {
                access.reads = parameter.access != VERNON_ACCESS_WRITE;
                access.writes = parameter.access != VERNON_ACCESS_READ;
                access.requires_contents = parameter.access == VERNON_ACCESS_READ;
                access.usage = TextureUsage::Storage | sampled;
            } else {
                return Err(described + " binds an image in a role the render graph does not bind");
            }
            return Ok(Option<TextureAccess>(std::move(access)));
        }
        case ParameterDeclaration::Kind::Sampler:
            if (parameter.kind != VERNON_PROGRAM_SAMPLER) {
                return Err(described + " is declared a sampler but is not one");
            }
            return Ok(Option<TextureAccess>(none));
        case ParameterDeclaration::Kind::Value:
            if (parameter.kind != VERNON_PROGRAM_TENSOR || parameter.value_layout.byte_size == 0) {
                return Err(described + " is declared a value but is not one");
            }
            return Ok(Option<TextureAccess>(none));
        case ParameterDeclaration::Kind::PerDraw:
            if (!declaration.binder &&
                (parameter.kind != VERNON_PROGRAM_TENSOR || parameter.value_layout.byte_size == 0)) {
                return Err(described + " is not a value, so its per-draw group needs a placeholder binder");
            }
            return Ok(Option<TextureAccess>(none));
        case ParameterDeclaration::Kind::Buffer:
            if (parameter.kind != VERNON_PROGRAM_TENSOR) {
                return Err(described + " is declared a buffer but is not a Tensor");
            }
            return Ok(Option<TextureAccess>(none));
        }
        return Err(described + " has an unknown declaration");
    }

    Result<Unit, std::string> checkAccesses() {
        std::vector<bool> written(textures.size(), false);
        std::vector<bool> read(textures.size(), false);
        for (const usize index : order) {
            const PassState &pass = passes[index];
            for (const TextureAccess &access : pass.accesses) {
                const TextureState &texture = textures[access.texture];
                if (access.requires_contents && !texture.imported && texture.desc.lifetime == TextureLifetime::Frame &&
                    !written[access.texture]) {
                    return Err("pass " + pass.declaration.desc.label + " reads texture " + texture.desc.name +
                               " before any pass writes it");
                }
            }
            for (const TextureAccess &access : pass.accesses) {
                written[access.texture] = written[access.texture] || access.writes;
                read[access.texture] = read[access.texture] || access.reads;
                textures[access.texture].usage = textures[access.texture].usage | access.usage;
            }
        }
        for (usize index = 0; index < textures.size(); ++index) {
            const TextureState &texture = textures[index];
            if (!texture.imported && texture.desc.lifetime == TextureLifetime::Frame && !read[index] &&
                !texture.desc.exported) {
                return Err("texture " + texture.desc.name + " is never read");
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> createTextures() {
        for (usize index = 0; index < textures.size(); ++index) {
            TextureState &texture = textures[index];
            if (texture.imported && !texture.binding) {
                continue;
            }
            TextureUsage usage = texture.usage;
            if (texture.desc.exported) {
                usage = usage | TextureUsage::TransferSource;
            }
            const bool zero = texture.imported || texture.desc.lifetime == TextureLifetime::Persistent;
            if (zero) {
                usage = usage | TextureUsage::TransferDestination;
            }
            auto created = createImage(texture.desc, textureSize(texture.desc, extent), usage, zero);
            if (!created) {
                return Err(std::move(created).unwrap_err());
            }
            texture.usage = usage;
            texture.image = std::move(created).unwrap();
        }
        for (const usize index : order) {
            auto sized = attachmentExtent(passes[index], {});
            if (!sized) {
                return Err(std::move(sized).unwrap_err());
            }
        }
        return Ok(unit);
    }

    /// The image an access binds or attaches this frame: what the caller supplied for an import, else the graph's.
    /// None for an import the caller has not supplied.
    const Image *image(u32 texture, const std::vector<Option<Image>> &provided) const {
        const TextureState &state = textures[texture];
        if (!state.imported) {
            return &*state.image;
        }
        return texture < provided.size() && provided[texture] ? &*provided[texture] : nullptr;
    }

    /// The one extent of a graphics pass's attachments. Imports without a supplied texture are left out, so compile
    /// checks the graph's own attachments and invoke checks all of them.
    Result<Option<std::array<u32, 2>>, std::string> attachmentExtent(const PassState &pass,
                                                                     const std::vector<Option<Image>> &provided) const {
        Option<std::array<u32, 2>> common;
        for (const TextureAccess &access : pass.accesses) {
            if (!access.parameter.empty()) {
                continue;
            }
            const Image *attached = image(access.texture, provided);
            if (attached == nullptr) {
                continue;
            }
            const auto *flat = std::get_if<Texture2D>(attached);
            if (flat == nullptr) {
                return Err("pass " + pass.declaration.desc.label + " attaches " + textures[access.texture].desc.name +
                           ", which is not a 2D texture");
            }
            const std::array<u32, 2> size = flat->descriptor().size;
            if (common && *common != size) {
                return Err("pass " + pass.declaration.desc.label + " has attachments of different extents");
            }
            common = size;
        }
        return Ok(common);
    }

    Result<program::ProgramSamplerBinding, std::string> sampler(const SamplerDescriptor3D &descriptor) {
        auto acquired = samplers->acquire(descriptor);
        if (!acquired) {
            return Err(std::move(acquired).unwrap_err());
        }
        program::ProgramSamplerBinding binding;
        binding.sampler = *acquired.unwrap();
        binding.retained_resource = acquired.unwrap();
        return Ok(std::move(binding));
    }

    Result<Unit, std::string> bindZeros(const PassState &pass, const program::ProgramParameter &parameter) {
        const std::vector<u8> zeros(parameter.value_layout.byte_size);
        return bindings->bindValue(pass.prefix + parameter.name, zeros.data(), zeros.size());
    }

    /// Binds every exported parameter: textures, samplers, zero values and the per-draw placeholders (frame_graph.md
    /// section 8, decision 1).
    Result<Unit, std::string> bind() {
        samplers = std::make_unique<SamplerCache>(backend::Runtime::halDevice());
        bindings = std::make_unique<program::ProgramBindingSet>(frame);
        for (const usize index : order) {
            const PassState &pass = passes[index];
            for (const ParameterDeclaration &declaration : pass.declaration.parameters) {
                Result<Unit, std::string> bound = Ok(unit);
                const std::string name = pass.prefix + declaration.name;
                switch (declaration.kind) {
                case ParameterDeclaration::Kind::Texture: {
                    TextureState &texture = textures[declaration.texture.index];
                    auto source = programImageBinding(trait(*texture.image));
                    bound = source ? bindings->bind(name, source.unwrap()) : Err(source.unwrap_err());
                    texture.bound_parameters.push_back(name);
                    texture.bound = trait(*texture.image).resource();
                    break;
                }
                case ParameterDeclaration::Kind::Sampler: {
                    auto acquired = sampler(declaration.sampler);
                    bound = acquired ? bindings->bind(name, acquired.unwrap()) : Err(acquired.unwrap_err());
                    break;
                }
                case ParameterDeclaration::Kind::Value:
                    bound = bindZeros(pass, *pass.program->findParameter(declaration.name));
                    break;
                case ParameterDeclaration::Kind::Buffer:
                    bound = bindings->bind(name, declaration.buffer);
                    break;
                case ParameterDeclaration::Kind::PerDraw:
                    if (declaration.binder) {
                        bound = declaration.binder(*bindings, *pass.program, pass.prefix);
                        break;
                    }
                    for (const program::ProgramParameter &parameter : pass.program->parameters()) {
                        if (bound && startsWith(parameter.name, declaration.name)) {
                            bound = bindZeros(pass, parameter);
                        }
                    }
                    break;
                }
                if (!bound) {
                    return Err("pass " + pass.declaration.desc.label + ": " + bound.unwrap_err());
                }
            }
        }
        return bindings->validate();
    }

    Result<Unit, std::string> rebind(TextureState &texture, const TextureTrait &image) {
        auto source = programImageBinding(image);
        if (!source) {
            return Err(std::move(source).unwrap_err());
        }
        for (const std::string &name : texture.bound_parameters) {
            auto updated = bindings->update(name, source.unwrap());
            if (!updated) {
                return updated;
            }
        }
        texture.bound = image.resource();
        return Ok(unit);
    }

    Result<Unit, std::string> resize(std::array<u32, 2> size) {
        if (size[0] == 0 || size[1] == 0) {
            return Err("frame extent must be non-zero");
        }
        if (size == extent) {
            return Ok(unit);
        }
        // Every replacement exists before any binding changes, so a failed creation leaves the frame as it was.
        std::vector<std::pair<usize, Image>> replaced;
        for (usize index = 0; index < textures.size(); ++index) {
            const TextureState &texture = textures[index];
            if (texture.imported || !std::holds_alternative<FrameRelative>(texture.desc.extent)) {
                continue;
            }
            auto created = createImage(texture.desc, textureSize(texture.desc, size), texture.usage,
                                       texture.desc.lifetime == TextureLifetime::Persistent);
            if (!created) {
                return Err(std::move(created).unwrap_err());
            }
            replaced.emplace_back(index, std::move(created).unwrap());
        }
        extent = size;
        for (auto &[index, replacement] : replaced) {
            TextureState &texture = textures[index];
            // Rebound first, so a texture whose rebinding fails keeps the image its parameters are bound to.
            auto rebound = rebind(texture, trait(replacement));
            if (!rebound) {
                return rebound;
            }
            texture.image = std::move(replacement);
        }
        return Ok(unit);
    }

    Result<FramePassTiming, std::string> graphicsTiming(const std::vector<program::ProgramScopeTiming> &timed,
                                                        const PassState &pass) const {
        const VernonProgramNodeId node = frame->graphicsControls(*pass.graphics)->node;
        const auto scope = std::find_if(timed.begin(), timed.end(), [&](const program::ProgramScopeTiming &run) {
            return node >= run.first_node && node - run.first_node < run.node_count;
        });
        if (scope == timed.end()) {
            return Err(pass.declaration.desc.label + " pass has no timed scope");
        }
        return Ok(FramePassTiming{{pass.declaration.desc.label}, scope->begin_nanoseconds, scope->end_nanoseconds});
    }

    /// The graph numbers canonical nodes in the order passes were added to it, so the scopes of a run of compute
    /// passes are exactly those that begin between the graphics nodes around it.
    static Result<FramePassTiming, std::string> computeTiming(const std::vector<program::ProgramScopeTiming> &timed,
                                                              std::vector<std::string> run,
                                                              Option<VernonProgramNodeId> after,
                                                              Option<VernonProgramNodeId> before) {
        Option<FramePassTiming> span;
        for (const program::ProgramScopeTiming &scope : timed) {
            if ((after && scope.first_node <= *after) || (before && scope.first_node >= *before)) {
                continue;
            }
            span = span ? FramePassTiming{{},
                                          std::min(span->begin_nanoseconds, scope.begin_nanoseconds),
                                          std::max(span->end_nanoseconds, scope.end_nanoseconds)}
                        : FramePassTiming{{}, scope.begin_nanoseconds, scope.end_nanoseconds};
        }
        if (!span) {
            std::string labels;
            for (const std::string &label : run) {
                labels += (labels.empty() ? "" : "+") + label;
            }
            return Err(labels + " passes have no timed scope");
        }
        span->passes = std::move(run);
        return Ok(std::move(*span));
    }

    Result<Option<FrameTimings>, std::string> passTimings(const PendingFrame &finished) const {
        auto scopes = schedule->scopeTimings(finished.call.point());
        if (!scopes) {
            return Err(std::move(scopes).unwrap_err());
        }
        if (!scopes.unwrap()) {
            return Ok(Option<FrameTimings>(none));
        }
        const std::vector<program::ProgramScopeTiming> &timed = *scopes.unwrap();
        FrameTimings timings{finished.frame, {}};
        std::vector<std::string> run;
        Option<VernonProgramNodeId> previous;
        const auto closeRun = [&](Option<VernonProgramNodeId> before) -> Result<Unit, std::string> {
            if (run.empty()) {
                return Ok(unit);
            }
            auto span = computeTiming(timed, std::exchange(run, {}), previous, before);
            if (!span) {
                return Err(std::move(span).unwrap_err());
            }
            timings.spans.push_back(std::move(span).unwrap());
            return Ok(unit);
        };
        for (const usize index : order) {
            const PassState &pass = passes[index];
            if (!pass.graphics) {
                run.push_back(pass.declaration.desc.label);
                continue;
            }
            const VernonProgramNodeId node = frame->graphicsControls(*pass.graphics)->node;
            auto closed = closeRun(node);
            if (!closed) {
                return Err(std::move(closed).unwrap_err());
            }
            auto span = graphicsTiming(timed, pass);
            if (!span) {
                return Err(std::move(span).unwrap_err());
            }
            timings.spans.push_back(std::move(span).unwrap());
            previous = node;
        }
        auto closed = closeRun(none);
        if (!closed) {
            return Err(std::move(closed).unwrap_err());
        }
        return Ok(Option<FrameTimings>(std::move(timings)));
    }

    Result<Unit, std::string> retire(Option<PendingFrame> &pending) {
        if (!pending) {
            return Ok(unit);
        }
        PendingFrame finished = std::move(*pending);
        pending.reset();
        const std::string name = "frame " + std::to_string(finished.frame);
        auto waited = finished.call.wait();
        if (!waited) {
            return Err(name + " failed on the device: " + waited.unwrap_err());
        }
        auto timings = passTimings(finished);
        if (!timings) {
            return Err(name + " timings are unreadable: " + timings.unwrap_err());
        }
        telemetry.timings = timings.unwrap();

        return Ok(unit);
    }

    Result<Unit, std::string> target(program::ProgramInvocation &invocation, const PassState &pass,
                                     const std::vector<Option<Image>> &provided, std::array<u32, 2> size) const {
        const PassDeclaration &declaration = pass.declaration;
        for (const GraphDepthAttachment &attachment : declaration.depths) {
            const TextureTrait &texture = trait(*image(attachment.texture.index, provided));
            auto view = texture.deviceViewHandle();
            if (!view) {
                return Err(std::move(view).unwrap_err());
            }
            program::ProgramDepthTargetBinding depth;
            depth.view = view.unwrap();
            depth.extent = size;
            depth.depth_load_operation = attachment.load;
            depth.retained_resource = texture.resource();
            auto targeted = invocation.depthTarget(std::move(depth), *pass.graphics);
            if (!targeted) {
                return targeted;
            }
        }
        for (const GraphColorAttachment &attachment : declaration.colors) {
            const TextureTrait &texture = trait(*image(attachment.texture.index, provided));
            auto view = texture.deviceViewHandle();
            if (!view) {
                return Err(std::move(view).unwrap_err());
            }
            program::ProgramColorTargetBinding color;
            color.location = attachment.location;
            color.view = view.unwrap();
            color.extent = size;
            color.load_operation = attachment.load;
            color.clear_color = attachment.clear;
            color.retained_resource = texture.resource();
            auto targeted = invocation.target(std::move(color), *pass.graphics);
            if (!targeted) {
                return targeted;
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> invoke() {
        // All taken before any check, so a frame that fails leaves none of its imports to the next one.
        std::vector<Option<Image>> provided;
        for (TextureState &texture : textures) {
            provided.push_back(std::exchange(texture.provided, none));
        }
        for (usize index = 0; index < passes.size(); ++index) {
            const GraphPassDesc &desc = passes[index].declaration.desc;
            if (desc.kind == GraphPassKind::Recorded && passes[index].recording == nullptr) {
                return Err("pass " + desc.label + " has not been recorded");
            }
        }
        for (usize index = 0; index < textures.size(); ++index) {
            const TextureState &texture = textures[index];
            if (texture.imported && (texture.attachment || texture.binding) && !provided[index]) {
                return Err("imported texture " + texture.desc.name + " was not supplied for this frame");
            }
        }
        Option<PendingFrame> &slot = in_flight[submitted_frames % frames_in_flight];
        const auto retire_begin = std::chrono::steady_clock::now();
        auto retired = retire(slot);
        retire_wait_nanoseconds.fetch_add(static_cast<u64>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                               std::chrono::steady_clock::now() - retire_begin)
                                                               .count()),
                                          std::memory_order_relaxed);
        if (!retired) {
            return retired;
        }
        for (usize index = 0; index < textures.size(); ++index) {
            TextureState &texture = textures[index];
            if (texture.imported && texture.binding && trait(*provided[index]).resource() != texture.bound) {
                auto rebound = rebind(texture, trait(*provided[index]));
                if (!rebound) {
                    return rebound;
                }
            }
        }
        program::ProgramInvocation invocation(*bindings);
        {
            for (const usize index : order) {
                const PassState &pass = passes[index];
                if (!pass.graphics) {
                    continue;
                }
                auto size = attachmentExtent(pass, provided);
                if (!size) {
                    return Err(std::move(size).unwrap_err());
                }
                auto targeted = target(invocation, pass, provided, *size.unwrap());
                if (!targeted) {
                    return targeted;
                }
                auto drawn = pass.declaration.desc.kind == GraphPassKind::Recorded
                                 ? invocation.bindRecording(pass.recording)
                                 : invocation.setVertexCount(pass.declaration.desc.vertices, *pass.graphics);
                if (!drawn) {
                    return drawn;
                }
            }
        }
        auto called = invocation.call(*schedule);
        if (!called) {
            return Err(std::move(called).unwrap_err());
        }
        slot = PendingFrame{submitted_frames++, std::move(called).unwrap()};
        telemetry.passes.clear();
        for (const usize index : order) {
            const PassState &pass = passes[index];
            if (pass.graphics && pass.recording != nullptr) {
                telemetry.passes.push_back(
                    {pass.declaration.desc.label, pass.recording->telemetry(), pass.recording->records()});
            }
        }
        return Ok(unit);
    }

    /// Oldest first, so the failure reported is the earliest pending frame's.
    Result<Unit, std::string> finish() {
        Result<Unit, std::string> finished = Ok(unit);
        for (usize offset = 0; offset < frames_in_flight; ++offset) {
            auto retired = retire(in_flight[(submitted_frames + offset) % frames_in_flight]);
            if (!retired && finished) {
                finished = std::move(retired);
            }
        }
        return finished;
    }

    Result<Unit, std::string> validate() const {
        if (frame == nullptr || bindings == nullptr || schedule == nullptr) {
            return Err("render graph is not linked");
        }
        auto bound = bindings->validate();
        if (!bound) {
            return bound;
        }
        usize graphics_nodes = 0;
        for (usize position = 0; position < order.size(); ++position) {
            const PassState &pass = passes[order[position]];
            if (position > 0 && pass.declaration.desc.stage < passes[order[position - 1]].declaration.desc.stage) {
                return Err("pass " + pass.declaration.desc.label + " runs before a pass of an earlier stage");
            }
            const bool graphics_matches = isGraphics(pass.declaration.desc)
                                              ? pass.graphics && *pass.graphics == graphics_nodes++
                                              : !pass.graphics;
            if (pass.program == nullptr || !graphics_matches) {
                return Err("pass " + pass.declaration.desc.label + " is out of place among the graphics nodes");
            }
        }
        if (frame->graphicsNodeCount() != graphics_nodes || order.size() != passes.size()) {
            return Err("render graph nodes differ from its passes");
        }
        for (const TextureState &texture : textures) {
            if (texture.imported) {
                continue;
            }
            const std::array<u32, 3> size = textureSize(texture.desc, extent);
            const bool sized =
                texture.image && std::visit(
                                     [&](const auto &image) {
                                         using Typed = std::decay_t<decltype(image)>;
                                         if constexpr (std::is_same_v<Typed, Texture2D>) {
                                             return image.descriptor().size == std::array<u32, 2>{size[0], size[1]};
                                         } else if constexpr (std::is_same_v<Typed, Texture3D>) {
                                             return image.descriptor().size == size;
                                         } else {
                                             return image.descriptor().size[0] == size[0];
                                         }
                                     },
                                     *texture.image);
            if (!sized || !trait(*texture.image).valid()) {
                return Err("texture " + texture.desc.name + " is not sized for the frame's extent");
            }
        }
        for (const TextureState &texture : textures) {
            if (texture.imported && texture.image.has_value() != texture.binding) {
                return Err("imported texture " + texture.desc.name +
                           " has a placeholder but no binding, or the reverse");
            }
            if (texture.binding == texture.bound_parameters.empty() || (texture.binding && texture.bound == nullptr) ||
                (texture.binding && !texture.imported && texture.bound != trait(*texture.image).resource())) {
                return Err("texture " + texture.desc.name + "'s parameters are not bound to its image");
            }
        }
        for (usize slot = 0; slot < in_flight.size(); ++slot) {
            const Option<PendingFrame> &pending = in_flight[slot];
            if (pending && (pending->frame % frames_in_flight != slot || pending->frame >= submitted_frames ||
                            pending->frame + frames_in_flight < submitted_frames)) {
                return Err("a pending frame is not one of the last frames_in_flight submitted, in its slot");
            }
        }
        return Ok(unit);
    }

    const PassState &pass(GraphPass handle) const { return checkedAt(passes, handle.index, "pass"); }

    PassState &pass(GraphPass handle) { return checkedAt(passes, handle.index, "pass"); }

    const TextureState &texture(GraphTexture handle) const { return checkedAt(textures, handle.index, "texture"); }

    TextureState &texture(GraphTexture handle) { return checkedAt(textures, handle.index, "texture"); }
};

Result<std::unique_ptr<RenderGraph>, std::string> RenderGraphBuilder::compile(std::array<u32, 2> extent) && {
    auto state = std::make_unique<RenderGraph::State>();
    Declarations declarations = std::move(*declarations_);
    *declarations_ = {};
    auto compiled = state->compile(std::move(declarations), extent);
    if (!compiled) {
        return Err(std::move(compiled).unwrap_err());
    }
    return Ok(std::unique_ptr<RenderGraph>(new RenderGraph(std::move(state))));
}

RenderGraph::RenderGraph(std::unique_ptr<State> state) : state_(std::move(state)) {}

RenderGraph::~RenderGraph() = default;

std::array<u32, 2> RenderGraph::extent() const { return state_->extent; }

Result<Unit, std::string> RenderGraph::resize(std::array<u32, 2> extent) { return state_->resize(extent); }

const std::string &RenderGraph::label(GraphPass pass) const { return state_->pass(pass).declaration.desc.label; }

const program::ProgramExecutable &RenderGraph::program(GraphPass pass) const { return *state_->pass(pass).program; }

Result<std::shared_ptr<const program::ProgramGraphicsPipeline>, std::string>
RenderGraph::conform(GraphPass pass, const std::shared_ptr<program::ProgramExecutable> &program) const {
    const State::PassState &state = state_->pass(pass);
    if (state.declaration.desc.kind != GraphPassKind::Recorded) {
        return Err("pass " + state.declaration.desc.label + " records no draws, so it has no pipelines");
    }
    return program::ProgramGraphicsPipeline::create(state_->frame, *state.graphics, program);
}

Result<Unit, std::string> RenderGraph::setValue(GraphPass pass, const std::string &parameter, const void *data,
                                                usize byte_size) {
    const State::PassState &state = state_->pass(pass);
    const std::vector<ParameterDeclaration> &declared = state.declaration.parameters;
    if (std::none_of(declared.begin(), declared.end(), [&](const ParameterDeclaration &declaration) {
            return declaration.kind == ParameterDeclaration::Kind::Value && declaration.name == parameter;
        })) {
        return Err("pass " + state.declaration.desc.label + " declares no value '" + parameter + "'");
    }
    return state_->bindings->updateValue(state.prefix + parameter, data, byte_size);
}

Result<Unit, std::string> RenderGraph::setValue(GraphPass pass, const std::string &parameter,
                                                const std::vector<u8> &bytes) {
    return setValue(pass, parameter, bytes.data(), bytes.size());
}

Result<Unit, std::string> RenderGraph::setBuffer(GraphPass pass, const std::string &parameter,
                                                 const program::ProgramBufferBinding &buffer) {
    const State::PassState &state = state_->pass(pass);
    const std::vector<ParameterDeclaration> &declared = state.declaration.parameters;
    if (std::none_of(declared.begin(), declared.end(), [&](const ParameterDeclaration &declaration) {
            return declaration.kind == ParameterDeclaration::Kind::Buffer && declaration.name == parameter;
        })) {
        return Err("pass " + state.declaration.desc.label + " declares no buffer '" + parameter + "'");
    }
    return state_->bindings->update(state.prefix + parameter, buffer);
}

Result<Unit, std::string> RenderGraph::record(GraphPass pass, program::ProgramGraphicsRecording recording) {
    State::PassState &state = state_->pass(pass);
    if (state.declaration.desc.kind != GraphPassKind::Recorded) {
        return Err("pass " + state.declaration.desc.label + " is not a recorded pass");
    }
    if (state.recording == nullptr) {
        auto created = program::ProgramRecording::create(*state_->bindings, *state.graphics);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        state.recording = std::move(created).unwrap();
    }
    return state.recording->record(std::move(recording));
}

Result<Unit, std::string> RenderGraph::setDraw(GraphPass pass, usize command, program::ProgramIndexedDraw draw) {
    State::PassState &state = state_->pass(pass);
    if (state.recording == nullptr) {
        return Err("pass " + state.declaration.desc.label + " has no recording");
    }
    return state.recording->setDraw(command, std::move(draw));
}

Result<Unit, std::string> RenderGraph::setInstanceCounts(GraphPass pass, const VernonRuntimeProviderDrawRecord *records,
                                                         usize count) {
    State::PassState &state = state_->pass(pass);
    if (state.recording == nullptr) {
        return Err("pass " + state.declaration.desc.label + " has no recording");
    }
    return state.recording->setInstanceCounts(records, count);
}

namespace {

template <typename Typed>
Result<Unit, std::string> supply(const GraphTextureDesc &desc, bool imported, bool attachment, Option<Image> &provided,
                                 const Typed &image) {
    if (!imported) {
        return Err("texture " + desc.name + " is not imported");
    }
    if (Typed::texture_dimension != desc.dimension || !image.valid()) {
        return Err("imported texture " + desc.name + " must be a valid texture of its declared dimension");
    }
    if (attachment && image.descriptor().format != desc.format) {
        return Err("imported texture " + desc.name + " is an attachment, so it must have its declared format");
    }
    provided = Image(image);
    return Ok(unit);
}

} // namespace

Result<Unit, std::string> RenderGraph::provide(GraphTexture texture, const Texture2D &image) {
    State::TextureState &state = state_->texture(texture);
    return supply(state.desc, state.imported, state.attachment, state.provided, image);
}

Result<Unit, std::string> RenderGraph::provide(GraphTexture texture, const TextureCubeMap &image) {
    State::TextureState &state = state_->texture(texture);
    return supply(state.desc, state.imported, state.attachment, state.provided, image);
}

const TextureTrait &RenderGraph::texture(GraphTexture texture) const {
    const State::TextureState &state = state_->texture(texture);
    if (state.imported || !state.image) {
        utils::raw_panic("render graph texture " + state.desc.name + " is not owned by the graph");
    }
    return trait(*state.image);
}

const Texture2D &RenderGraph::texture2D(GraphTexture texture) const {
    const State::TextureState &state = state_->texture(texture);
    const auto *image = state.imported || !state.image ? nullptr : std::get_if<Texture2D>(&*state.image);
    if (image == nullptr) {
        utils::raw_panic("render graph texture " + state.desc.name + " is not a 2D texture owned by the graph");
    }
    return *image;
}

Result<Unit, std::string> RenderGraph::invoke() { return state_->invoke(); }

void RenderGraph::discard() {
    for (State::TextureState &texture : state_->textures) {
        texture.provided.reset();
    }
}

Result<Unit, std::string> RenderGraph::finish() { return state_->finish(); }

Result<Unit, std::string> RenderGraph::validate() const { return state_->validate(); }

const RenderGraphTelemetry &RenderGraph::telemetry() const { return state_->telemetry; }

u64 frameRetireWaitNanoseconds() { return retire_wait_nanoseconds.load(std::memory_order_relaxed); }

} // namespace vernon::render
