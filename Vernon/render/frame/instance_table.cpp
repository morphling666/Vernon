#include "render/frame/instance_table.h"

#include <algorithm>
#include <array>
#include <tuple>
#include <unordered_set>

namespace vernon::render {

InstanceTable::InstanceTable(u32 float_texels, u32 uint_texels)
    : float_texels_(float_texels), uint_texels_(uint_texels) {}

u32 InstanceTable::allocate() {
    if (!free_.empty()) {
        const u32 row = free_.back();
        free_.pop_back();
        live_[row] = true;
        return row;
    }
    if (allocated_ == lines_ * rows_per_line) {
        // The staging keeps every row's contents; the next flush makes textures of the new height.
        lines_ = std::max<u32>(lines_ * 2, 1);
        float_staging_.resize(static_cast<usize>(lines_) * rows_per_line * float_texels_ * 4);
        uint_staging_.resize(static_cast<usize>(lines_) * rows_per_line * uint_texels_);
        floats_texture_ = Texture2D();
        uints_texture_ = Texture2D();
        dirty_first_ = dirty_end_ = 0;
    }
    live_.push_back(true);
    return allocated_++;
}

void InstanceTable::release(u32 row) {
    if (!live(row)) {
        utils::raw_panic("an instance table releases a row that is not live");
    }
    live_[row] = false;
    free_.push_back(row);
}

void InstanceTable::write(u32 row, const f32 *floats, const u32 *uints) {
    if (!live(row)) {
        utils::raw_panic("an instance table writes a row that is not live");
    }
    const usize float_values = static_cast<usize>(float_texels_) * 4;
    std::copy(floats, floats + float_values, float_staging_.begin() + static_cast<std::ptrdiff_t>(row * float_values));
    std::copy(uints, uints + uint_texels_, uint_staging_.begin() + static_cast<std::ptrdiff_t>(row * uint_texels_));
    if (!floats_texture_.valid()) {
        return;
    }
    const u32 line = row / rows_per_line;
    dirty_first_ = dirty_first_ == dirty_end_ ? line : std::min(dirty_first_, line);
    dirty_end_ = std::max(dirty_end_, line + 1);
}

Result<bool, std::string> InstanceTable::flush() {
    if (lines_ != 0 && !floats_texture_.valid()) {
        auto created = createTextures();
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        return Ok(true);
    }
    if (dirty_first_ != dirty_end_) {
        auto uploaded = uploadLines(dirty_first_, dirty_end_);
        if (!uploaded) {
            return Err(std::move(uploaded).unwrap_err());
        }
        dirty_first_ = dirty_end_ = 0;
    }
    return Ok(false);
}

Result<Unit, std::string> InstanceTable::createTextures() {
    const std::array<std::tuple<Texture2D *, TextureFormat, u32>, 2> textures{
        {{&floats_texture_, TextureFormat::RGBA32Float, float_texels_},
         {&uints_texture_, TextureFormat::R32UInt, uint_texels_}}};
    for (const auto &[texture, format, texels] : textures) {
        Texture2DDescriptor descriptor;
        descriptor.size = {rows_per_line * texels, lines_};
        descriptor.format = format;
        Texture2D created;
        auto made = created.createTexture(defaultResidentStorage(), descriptor, {});
        if (!made) {
            floats_texture_ = Texture2D();
            uints_texture_ = Texture2D();
            return Err("instance table of " + std::to_string(lines_ * rows_per_line) + " rows: " + made.unwrap_err());
        }
        *texture = std::move(created);
    }
    return uploadLines(0, lines_);
}

Result<Unit, std::string> InstanceTable::uploadLines(u32 first, u32 end) {
    Texture2DUploadDescriptor floats;
    floats.offset = {0, first};
    floats.size = {rows_per_line * float_texels_, end - first};
    floats.data_type = TextureDataType::Float32;
    floats.data = float_staging_.data() + (static_cast<usize>(first) * rows_per_line * float_texels_ * 4);
    Texture2DUploadDescriptor uints;
    uints.offset = {0, first};
    uints.size = {rows_per_line * uint_texels_, end - first};
    uints.data_format = TextureDataFormat::R;
    uints.data_type = TextureDataType::UInt32;
    uints.data = uint_staging_.data() + (static_cast<usize>(first) * rows_per_line * uint_texels_);
    auto uploaded = floats_texture_.uploadTexture(TextureUploadBatch<Texture2DUploadDescriptor>{&floats, 1});
    if (uploaded) {
        uploaded = uints_texture_.uploadTexture(TextureUploadBatch<Texture2DUploadDescriptor>{&uints, 1});
    }
    if (!uploaded) {
        return Err("instance table upload: " + uploaded.unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> InstanceTable::validate() const {
    if (live_.size() != allocated_ || allocated_ > lines_ * rows_per_line) {
        return Err("instance table must track the liveness of every allocated row, all inside its lines");
    }
    std::unordered_set<u32> released;
    for (const u32 row : free_) {
        if (row >= allocated_ || live_[row] || !released.insert(row).second) {
            return Err("instance table free list must hold distinct released rows");
        }
    }
    if (static_cast<usize>(std::count(live_.begin(), live_.end(), true)) + free_.size() != allocated_) {
        return Err("every allocated instance row must be live or free");
    }
    if (float_staging_.size() != static_cast<usize>(lines_) * rows_per_line * float_texels_ * 4 ||
        uint_staging_.size() != static_cast<usize>(lines_) * rows_per_line * uint_texels_) {
        return Err("instance table staging must hold its lines");
    }
    if (floats_texture_.valid() != uints_texture_.valid()) {
        return Err("instance table textures must exist together");
    }
    if (dirty_first_ > dirty_end_ || dirty_end_ > lines_ || (!floats_texture_.valid() && dirty_end_ != 0)) {
        return Err("instance table dirty lines must lie inside textures it has");
    }
    return Ok(unit);
}

} // namespace vernon::render
