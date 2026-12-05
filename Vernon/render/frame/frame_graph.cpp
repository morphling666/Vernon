#include "render/frame/frame_graph.h"

#include "backends/runtime.h"
#include "render/frame/post_passes.h"
#include "render/frame/sky_passes.h"
#include <string>
#include <utility>

namespace vernon::render {

namespace {

FrameCapabilities deviceCapabilities() {
    const VernonRuntimeCapabilities device = vernonRuntimeGetContextCapabilities(&backend::Runtime::programRuntime());
    return {device.supports_compute != 0, device.supports_storage_buffers != 0};
}

} // namespace

struct FrameGraph::State {
    SkyKind sky{SkyKind::None};
    FrameTier tier{FrameTier::High};
    Antialiasing antialiasing{Antialiasing::None};
    /// Frames rendered so far, which pick the jitter.
    u64 rendered{};
    /// The camera of the last frame rendered.
    Option<PreviousFrameView> previous;
    FrameTargets targets;
    std::shared_ptr<ScenePasses> scene;
    // The built-in features, then the extensions, in setup order.
    std::vector<std::shared_ptr<FrameFeature>> features;
    // Destroyed first, which waits for the pending frames: their recordings hold binding sets that lease the
    // features' Program executables, and an executable cannot be destroyed while a set made from it lives.
    std::unique_ptr<RenderGraph> graph;

    State() = default;
    State(const State &) = delete;
    State &operator=(const State &) = delete;

    ~State() {
        for (const std::shared_ptr<FrameFeature> &feature : features) {
            feature->attached_ = false;
        }
    }

    Result<Unit, std::string> attach(std::shared_ptr<FrameFeature> feature) {
        if (feature == nullptr) {
            return Err("a frame extension must not be null");
        }
        if (feature->attached_) {
            return Err("a frame feature serves one frame graph at a time");
        }
        feature->attached_ = true;
        features.push_back(std::move(feature));
        return Ok(unit);
    }

    Result<Unit, std::string> compile(const FrameSettings &settings) {
        RenderGraphBuilder builder;
        const auto frameTexture = [&](const char *name, TextureFormat format) {
            return builder.createTexture(
                {name, TextureDimension::Texture2D, format, FrameRelative{}, TextureLifetime::Frame, true});
        };
        targets.hdr_color = frameTexture("hdr_color", TextureFormat::RGBA16Float);
        targets.scene_depth = frameTexture("scene_depth", TextureFormat::D32Float);
        targets.object_ids = frameTexture("object_ids", TextureFormat::R32UInt);
        targets.object_motion = frameTexture("object_motion", TextureFormat::RG16Float);
        targets.display = builder.importTexture("display", TextureDimension::Texture2D, TextureFormat::RGBA8UNorm);
        for (const std::shared_ptr<FrameFeature> &feature : features) {
            auto declared = feature->setup(builder, targets);
            if (!declared) {
                return declared;
            }
        }
        auto compiled = std::move(builder).compile(settings.extent);
        if (!compiled) {
            return Err(std::move(compiled).unwrap_err());
        }
        graph = std::move(compiled).unwrap();
        for (const std::shared_ptr<FrameFeature> &feature : features) {
            auto finished = feature->linked(*graph);
            if (!finished) {
                return finished;
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> render(const FrameView &view, const FrameLighting &lighting, const FramePost &post,
                                     const Texture2D &display) {
        auto radiance = surfaceRadiance(sky, view, lighting);
        if (!radiance) {
            return Err(std::move(radiance).unwrap_err());
        }
        FrameView jittered = view;
        if (antialiasing == Antialiasing::Temporal) {
            jittered.jitter = PostPasses::jitter(rendered++, graph->extent());
            jittered.texture_bias = PostPasses::texture_bias;
        }
        const PreviousFrameView current{view.viewProjection(), view.position};
        const FrameInputs inputs{jittered, previous ? *previous : current, lighting, post, radiance.unwrap()};
        for (const std::shared_ptr<FrameFeature> &feature : features) {
            auto prepared = feature->prepare(*graph, inputs);
            if (!prepared) {
                return prepared;
            }
        }
        previous = current;
        auto provided = graph->provide(targets.display, display);
        if (!provided) {
            return provided;
        }
        return graph->invoke();
    }

    Result<Unit, std::string> validate() const {
        auto valid = graph->validate();
        if (!valid) {
            return valid;
        }
        for (const std::shared_ptr<FrameFeature> &feature : features) {
            auto checked = feature->validate(*graph);
            if (!checked) {
                return checked;
            }
        }
        return Ok(unit);
    }
};

FrameGraph::FrameGraph(std::unique_ptr<State> state) : state_(std::move(state)) {}

FrameGraph::~FrameGraph() = default;

Result<std::unique_ptr<FrameGraph>, std::string> FrameGraph::compile(const FrameSettings &settings, RenderScene &scene,
                                                                     const GeometryTable &geometry,
                                                                     const MaterialInstanceTable &materials) {
    const FrameCapabilities device = deviceCapabilities();
    const FrameTier tier = settings.tier.value_or(
        device.missing(FrameCapabilities::of(FrameTier::High)).empty() ? FrameTier::High : FrameTier::Compatibility);
    const std::string lacking = device.missing(FrameCapabilities::of(tier));
    if (!lacking.empty()) {
        return Err(std::string("FrameGraph compile: the ") + frameTierName(tier) + " tier needs " + lacking +
                   ", which the device lacks");
    }
    auto state = std::make_unique<State>();
    state->sky = settings.sky;
    state->tier = tier;
    state->antialiasing = settings.antialiasing;
    state->scene = std::make_shared<ScenePasses>(scene, geometry, materials, settings.shadows,
                                                 settings.sky == SkyKind::CubeMap, tier);
    std::vector<std::shared_ptr<FrameFeature>> features{state->scene};
    if (settings.sky != SkyKind::None) {
        features.push_back(std::make_shared<SkyPasses>(settings.sky, tier));
    }
    features.push_back(std::make_shared<PostPasses>(tier, settings.antialiasing));
    features.insert(features.end(), settings.extensions.begin(), settings.extensions.end());
    for (usize index = 0; index < features.size(); ++index) {
        if (features[index] != nullptr) {
            const std::string unmet = FrameCapabilities::of(tier).missing(features[index]->requirements());
            if (!unmet.empty()) {
                return Err("FrameGraph compile: frame feature " + std::to_string(index) + " needs " + unmet +
                           ", which the " + frameTierName(tier) + " tier lacks");
            }
        }
        auto attached = state->attach(std::move(features[index]));
        if (!attached) {
            return Err("FrameGraph compile: " + attached.unwrap_err());
        }
    }
    auto compiled = state->compile(settings);
    if (!compiled) {
        return Err("FrameGraph compile: " + compiled.unwrap_err());
    }
    return Ok(std::unique_ptr<FrameGraph>(new FrameGraph(std::move(state))));
}

Result<Unit, std::string> FrameGraph::resize(std::array<u32, 2> extent) {
    auto resized = state_->graph->resize(extent);
    if (!resized) {
        return Err("FrameGraph resize: " + resized.unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> FrameGraph::render(const FrameView &view, const FrameLighting &lighting,
                                             const FramePost &post, const Texture2D &display) {
    auto rendered = state_->render(view, lighting, post, display);
    if (!rendered) {
        state_->graph->discard();
        return Err("FrameGraph render: " + rendered.unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> FrameGraph::finish() {
    auto finished = state_->graph->finish();
    if (!finished) {
        return Err("FrameGraph finish: " + finished.unwrap_err());
    }
    auto settled = state_->scene->settle();
    if (!settled) {
        return Err("FrameGraph finish: " + settled.unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> FrameGraph::validate() const { return state_->validate(); }

const Texture2D &FrameGraph::hdrColor() const { return state_->graph->texture2D(state_->targets.hdr_color); }

const Texture2D &FrameGraph::objectIds() const { return state_->graph->texture2D(state_->targets.object_ids); }

const Texture2D &FrameGraph::objectMotion() const { return state_->graph->texture2D(state_->targets.object_motion); }

const Texture2D &FrameGraph::sceneDepth() const { return state_->graph->texture2D(state_->targets.scene_depth); }

const Texture2D &FrameGraph::shadowMap() const { return state_->graph->texture2D(state_->scene->shadowMap()); }

FrameTier FrameGraph::tier() const { return state_->tier; }

FrameTelemetry FrameGraph::telemetry() const {
    FrameTelemetry telemetry{state_->graph->telemetry(), state_->scene->telemetry()};
    state_->scene->countDraws(telemetry.graph);
    return telemetry;
}

} // namespace vernon::render
