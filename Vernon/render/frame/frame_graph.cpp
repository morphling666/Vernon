#include "render/frame/frame_graph.h"

#include "render/frame/post_passes.h"
#include "render/frame/sky_passes.h"

#include <utility>

namespace vernon::render {

struct FrameGraph::State {
    SkyKind sky{SkyKind::None};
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
        const FrameInputs inputs{view, lighting, post, radiance.unwrap()};
        for (const std::shared_ptr<FrameFeature> &feature : features) {
            auto prepared = feature->prepare(*graph, inputs);
            if (!prepared) {
                return prepared;
            }
        }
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
    auto state = std::make_unique<State>();
    state->sky = settings.sky;
    state->scene = std::make_shared<ScenePasses>(scene, geometry, materials, settings.shadows);
    std::vector<std::shared_ptr<FrameFeature>> features{state->scene};
    if (settings.sky != SkyKind::None) {
        features.push_back(std::make_shared<SkyPasses>(settings.sky));
    }
    features.push_back(std::make_shared<PostPasses>());
    features.insert(features.end(), settings.extensions.begin(), settings.extensions.end());
    for (std::shared_ptr<FrameFeature> &feature : features) {
        auto attached = state->attach(std::move(feature));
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
    return Ok(unit);
}

Result<Unit, std::string> FrameGraph::validate() const { return state_->validate(); }

const Texture2D &FrameGraph::hdrColor() const { return state_->graph->texture2D(state_->targets.hdr_color); }

const Texture2D &FrameGraph::objectIds() const { return state_->graph->texture2D(state_->targets.object_ids); }

const Texture2D &FrameGraph::sceneDepth() const { return state_->graph->texture2D(state_->targets.scene_depth); }

const Texture2D &FrameGraph::shadowMap() const { return state_->graph->texture2D(state_->scene->shadowMap()); }

FrameTelemetry FrameGraph::telemetry() const { return {state_->graph->telemetry(), state_->scene->telemetry()}; }

} // namespace vernon::render
