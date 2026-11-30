#include "render/frame/builtin_geometry_passes.h"
#include "render/scene/terrain_patch.h"
#include "render/texture/texture_binding.h"

#include <cmath>
#include <map>
#include <utility>

namespace vernon::render {
namespace {

constexpr const char *terrain_patch_constants = "geometry.patch";
constexpr const char *terrain_layer_constants = "geometry_data.layers";
// geometry.py's `TerrainLayers.origin` wraps at this period, so layer textures tile seamlessly across patches.
constexpr f64 terrain_layer_period = 1024.0;

/// The shared grid of one terrain resolution, bound as geometry.py's `Terrain.grid`.
struct TerrainGridBuffers {
    std::shared_ptr<backend::DeviceBuffer> coordinates;
    std::shared_ptr<backend::DeviceBuffer> indices;
    u64 vertex_count{};

    static Result<TerrainGridBuffers, std::string> create(u32 resolution) {
        const TerrainGrid grid = makeTerrainGrid(resolution);
        auto coordinates = backend::upload(grid.coordinates, vertex_buffer_usage);
        if (!coordinates) {
            return Err(std::move(coordinates).unwrap_err());
        }
        auto indices = backend::upload(grid.indices, VERNON_HAL_BUFFER_INDEX);
        if (!indices) {
            return Err(std::move(indices).unwrap_err());
        }
        return Ok(
            TerrainGridBuffers{std::move(coordinates).unwrap(), std::move(indices).unwrap(), grid.coordinates.size()});
    }

    program::ProgramIndexedDraw draw(const GeometrySection &section) const { return indexedDraw(indices, section); }
};

template <typename Texel>
Result<Texture2D, std::string> patchTexture(const std::vector<Texel> &texels, u32 side, TextureFormat format,
                                            TextureDataFormat data_format, TextureDataType data_type) {
    Texture2DDescriptor descriptor;
    descriptor.size = {side, side};
    descriptor.format = format;
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data_format = data_format;
    upload.data_type = data_type;
    upload.data = texels.data();
    Texture2D texture;
    auto created = texture.createTexture(defaultResidentStorage(), descriptor, {&upload, 1});
    if (!created) {
        return Err("terrain patch texture of side " + std::to_string(side) + ": " + created.unwrap_err());
    }
    return Ok(std::move(texture));
}

StructFields terrainPatchFields(const TerrainPatch &patch, const TerrainHeightCodes &heights) {
    return {{"face_a", xyz0(patch.face.col(0))},
            {"face_b", xyz0(patch.face.col(1))},
            {"face_normal", xyz0(patch.face.col(2))},
            {"center_extent", {patch.center.x(), patch.center.y(), patch.extent, 0.0}},
            {"radius", {patch.radius}},
            {"skirt_depth", {patch.skirt_depth}},
            {"height_min", {heights.min}},
            {"height_max", {heights.max}},
            {"resolution", {static_cast<f64>(patch.resolution)}},
            {"plane", {patch.surface == TerrainSurface::Plane ? 1.0 : 0.0}}};
}

/// Layer coordinates are face coordinates scaled by the radius, so they run continuously across a face's patches.
StructFields terrainLayerFields(const TerrainPatch &patch) {
    const Eigen::Vector2d corner = (patch.center.array() - (patch.extent / 2.0)) * patch.radius;
    const auto wrap = [](f64 value) {
        const f64 wrapped = std::fmod(value, terrain_layer_period);
        return wrapped < 0.0 ? wrapped + terrain_layer_period : wrapped;
    };
    return {{"origin", {wrap(corner.x()), wrap(corner.y())}}, {"extent", {patch.extent * patch.radius}}};
}

/// One terrain patch's textures over the shared grid of its resolution.
class TerrainMirror final : public GeometryRowMirror {
public:
    TerrainMirror(std::shared_ptr<const TerrainGridBuffers> grid, Texture2D heights, Texture2D weights, Texture2D water)
        : grid_(std::move(grid)), heights_(std::move(heights)), weights_(std::move(weights)), water_(std::move(water)) {
    }

    /// Binds the patch's `geometry.*` endpoints for `depth`, the kind's depth pipeline, and its `geometry_data.*`
    /// ones for `forward`, the kind's forward pipeline.
    Result<Unit, std::string> bind(const TerrainPatch &patch, const TerrainHeightCodes &height_codes,
                                   const ConformedProgram &depth, const ConformedProgram &forward,
                                   material::MaterialResourceResolver &resources) {
        const program::ProgramParameter *constants = depth.program->findParameter(terrain_patch_constants);
        if (constants == nullptr) {
            return Err(std::string("terrain depth Program has no patch constants"));
        }
        auto packed = packStruct(*constants, terrainPatchFields(patch, height_codes));
        if (!packed) {
            return Err(std::move(packed).unwrap_err());
        }
        auto height_image = programImageBinding(heights_);
        if (!height_image) {
            return Err(std::move(height_image).unwrap_err());
        }
        program::ProgramBindingSet set(depth.program);
        for (auto bound :
             {set.bind("geometry.grid", program::table(grid_->coordinates, VERNON_DATA_F32, {grid_->vertex_count, 3})),
              set.bindValue(terrain_patch_constants, packed.unwrap().data(), packed.unwrap().size()),
              set.bind("geometry.heights", height_image.unwrap())}) {
            if (!bound) {
                return bound;
            }
        }
        auto sealed = sealSet(set, depth);
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        set_ = std::move(sealed).unwrap();

        const program::ProgramParameter *layers = forward.program->findParameter(terrain_layer_constants);
        if (layers == nullptr) {
            return Err(std::string("terrain forward Program has no layer constants"));
        }
        auto layer_packed = packStruct(*layers, terrainLayerFields(patch));
        if (!layer_packed) {
            return Err(std::move(layer_packed).unwrap_err());
        }
        auto weight_image = programImageBinding(weights_);
        if (!weight_image) {
            return Err(std::move(weight_image).unwrap_err());
        }
        auto water_image = programImageBinding(water_);
        if (!water_image) {
            return Err(std::move(water_image).unwrap_err());
        }
        SamplerDescriptor2D clamped;
        clamped.address_modes = {SamplerAddressMode::ClampToEdge, SamplerAddressMode::ClampToEdge};
        auto sampler = resources.sampler(clamped);
        if (!sampler) {
            return Err(std::move(sampler).unwrap_err());
        }
        program::ProgramBindingSet data(forward.program);
        for (auto bound :
             {data.bindValue(terrain_layer_constants, layer_packed.unwrap().data(), layer_packed.unwrap().size()),
              data.bind("geometry_data.weights", weight_image.unwrap()),
              data.bind("geometry_data.water", water_image.unwrap()),
              data.bind("geometry_data.weight_sampler", sampler.unwrap())}) {
            if (!bound) {
                return bound;
            }
        }
        auto data_sealed = sealSet(data, forward);
        if (!data_sealed) {
            return Err(std::move(data_sealed).unwrap_err());
        }
        surface_data_ = std::move(data_sealed).unwrap();
        return Ok(unit);
    }

    program::ProgramIndexedDraw draw(const GeometrySection &section) const override { return grid_->draw(section); }

    Result<const SealedSet *, std::string> geometrySet(const RenderProxy &proxy, GeometryPassContext &) override {
        return sharedGeometrySet(proxy, set_);
    }

    SealedSet surfaceData() const override { return surface_data_; }

    Result<Unit, std::string> validate(LiveSets &geometry_sets) const override {
        if (grid_ == nullptr || !heights_.valid() || !weights_.valid() || !water_.valid() || set_ == nullptr ||
            surface_data_ == nullptr) {
            return Err(std::string("terrain mirror has no grid, textures, geometry set or surface data set"));
        }
        geometry_sets.insert(set_.get());
        return Ok(unit);
    }

private:
    std::shared_ptr<const TerrainGridBuffers> grid_;
    Texture2D heights_;
    Texture2D weights_;
    Texture2D water_;
    SealedSet set_;
    SealedSet surface_data_;
};

class TerrainState final : public GeometryKindState {
public:
    Result<std::unique_ptr<GeometryRowMirror>, std::string> mirror(const Geometry &geometry,
                                                                   GeometryPassContext &context) override {
        auto depth = context.depthPipeline(geometry.kind);
        if (!depth) {
            return Err(std::move(depth).unwrap_err());
        }
        auto forward = context.forwardPipeline(geometry.kind);
        if (!forward) {
            return Err(std::move(forward).unwrap_err());
        }
        const TerrainPatch &patch = *geometryPatch(geometry);
        auto grid = terrainGrid(patch.resolution);
        if (!grid) {
            return Err(std::move(grid).unwrap_err());
        }
        const TerrainHeightCodes height_codes = encodeTerrainHeights(patch);
        auto heights = patchTexture(height_codes.codes, patch.resolution + 1, TextureFormat::R8UNorm,
                                    TextureDataFormat::R, TextureDataType::UInt8);
        if (!heights) {
            return Err(std::move(heights).unwrap_err());
        }
        auto weights = patchTexture(patch.layer_weights, patch.resolution, TextureFormat::RGBA8UNorm,
                                    TextureDataFormat::RGBA, TextureDataType::UInt8);
        if (!weights) {
            return Err(std::move(weights).unwrap_err());
        }
        const std::vector<std::array<u8, 4>> dry(patch.water.empty() ? patch.layer_weights.size() : 0,
                                                 terrain_patch_dry_water);
        auto water = patchTexture(patch.water.empty() ? dry : patch.water, patch.resolution, TextureFormat::RGBA8UNorm,
                                  TextureDataFormat::RGBA, TextureDataType::UInt8);
        if (!water) {
            return Err(std::move(water).unwrap_err());
        }
        auto mirror = std::make_unique<TerrainMirror>(std::move(grid).unwrap(), std::move(heights).unwrap(),
                                                      std::move(weights).unwrap(), std::move(water).unwrap());
        auto bound = mirror->bind(patch, height_codes, *depth.unwrap(), *forward.unwrap(), context.materialResources());
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        return Ok<std::unique_ptr<GeometryRowMirror>>(std::move(mirror));
    }

    Result<Unit, std::string> validate(LiveSets &) const override {
        for (const auto &[resolution, grid] : grids_) {
            if (grid == nullptr || grid->coordinates == nullptr || grid->indices == nullptr ||
                grid->indices->byteSize() != terrainGridIndexCount(resolution) * sizeof(u32)) {
                return Err("terrain grid of resolution " + std::to_string(resolution) + " is inconsistent");
            }
        }
        return Ok(unit);
    }

private:
    Result<std::shared_ptr<const TerrainGridBuffers>, std::string> terrainGrid(u32 resolution) {
        if (const auto found = grids_.find(resolution); found != grids_.end()) {
            return Ok(found->second);
        }
        auto created = TerrainGridBuffers::create(resolution);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        auto grid = std::make_shared<const TerrainGridBuffers>(std::move(created).unwrap());
        grids_.emplace(resolution, grid);
        return Ok(std::move(grid));
    }

    // By resolution; patches share them, and the few resolutions a planet uses stay resident.
    std::map<u32, std::shared_ptr<const TerrainGridBuffers>> grids_;
};

class TerrainPasses final : public GeometryKindPasses {
public:
    TerrainPasses() : GeometryKindPasses(terrainKind()->name(), true) {}

    std::unique_ptr<GeometryKindState> makeState() const override { return std::make_unique<TerrainState>(); }
};

} // namespace

namespace detail {

std::unique_ptr<const GeometryKindPasses> makeTerrainPasses() { return std::make_unique<TerrainPasses>(); }

} // namespace detail

} // namespace vernon::render
