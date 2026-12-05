#ifndef VERNON_RENDER_FRAME_INSTANCE_TABLE_H
#define VERNON_RENDER_FRAME_INSTANCE_TABLE_H

#include "render/texture/texture.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <string>
#include <vector>

namespace vernon::render {

/// Rows of one per-instance layout, which the scene Programs read through contexts.py's `Instances`: each row has
/// `float_texels` RGBA32Float texels and `uint_texels` R32UInt texels. A texture line holds `rows_per_line` rows, so
/// texel `k` of row `r` lies at ((r % rows_per_line) * texels + k, r / rows_per_line) of its texture.
class InstanceTable {
public:
    static constexpr u32 rows_per_line = 256;

    InstanceTable(u32 float_texels, u32 uint_texels);

    u32 floatTexels() const { return float_texels_; }
    u32 uintTexels() const { return uint_texels_; }
    /// A free row, reused from released ones first; its contents are undefined until written.
    u32 allocate();
    void release(u32 row);
    /// Replaces a live row's contents: `float_texels * 4` floats and `uint_texels` integers, uploaded by `flush`.
    void write(u32 row, const f32 *floats, const u32 *uints);
    /// Uploads the lines written since the last flush. Rows allocated past the textures' lines replace the textures
    /// with ones twice as tall, holding every row; returns whether it replaced them, which invalidates the sets that
    /// bound the old ones.
    Result<bool, std::string> flush();
    /// Null until a flush finds a row allocated.
    const Texture2D &floats() const { return floats_texture_; }
    const Texture2D &uints() const { return uints_texture_; }
    u32 liveRows() const { return allocated_ - static_cast<u32>(free_.size()); }
    bool live(u32 row) const { return row < allocated_ && live_[row]; }
    Result<Unit, std::string> validate() const;

private:
    Result<Unit, std::string> createTextures();
    Result<Unit, std::string> uploadLines(u32 first, u32 end);

    u32 float_texels_;
    u32 uint_texels_;
    /// Lines of the textures; the staging holds as many.
    u32 lines_{};
    std::vector<f32> float_staging_;
    std::vector<u32> uint_staging_;
    /// Rows below it were allocated at least once; `live_` has one entry per such row.
    u32 allocated_{};
    std::vector<bool> live_;
    std::vector<u32> free_;
    /// The written lines not yet uploaded, [dirty_first_, dirty_end_); empty when equal.
    u32 dirty_first_{};
    u32 dirty_end_{};
    Texture2D floats_texture_;
    Texture2D uints_texture_;
};

} // namespace vernon::render

#endif
