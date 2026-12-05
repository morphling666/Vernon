#ifndef VERNON_ASSET_ARTIFACT_H
#define VERNON_ASSET_ARTIFACT_H

#include "asset/asset_handle.h"
#include "utils/file_io.h"
#include "utils/serialization.h"

#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>

namespace vernon {

/// Specialized for each cooked asset type with its file `extension`, `magic`, and `version`, which changes whenever
/// the type's encoding does. Extensions are `.cooked.<ext>` (assets/design.md, "Naming"): `path::extension()` sees
/// only `.<ext>`, which source files share, so files are matched by the whole suffix.
template <typename T> struct ArtifactType;

/// A count of elements that each serialize to at least one byte, as `ArtifactDecoder::count` reads it back.
inline void putCount(BinarySerializer &out, usize count) { out << static_cast<i32>(count); }

inline void putFlag(BinarySerializer &out, bool flag) { out << static_cast<u8>(flag ? 1 : 0); }

inline void putIndex(BinarySerializer &out, Option<usize> index) {
    putFlag(out, index.has_value());
    if (index) {
        out << static_cast<u32>(*index);
    }
}

inline void putId(BinarySerializer &out, const Option<asset::AssetId> &id) {
    putFlag(out, id.has_value());
    if (id) {
        out << id->string();
    }
}

/// Reads an artifact, keeping why it is not one. A read past the end or a length longer than the bytes left fails
/// `bytes` without a reason; later reads yield zeros, so a decoder checks `failed()` before trusting what it read.
struct ArtifactDecoder {
    BinaryDeserializer bytes;
    std::string reason;

    template <typename T> T take() {
        T value{};
        bytes >> value;
        return value;
    }
    usize count() {
        i32 count = 0;
        return deserializeLength(bytes, count) ? static_cast<usize>(count) : 0;
    }
    bool flag() {
        const u8 flag = take<u8>();
        if (flag > 1) {
            fail("a flag is neither set nor clear");
        }
        return flag == 1;
    }
    Option<usize> index() {
        if (!flag()) {
            return none;
        }
        return static_cast<usize>(take<u32>());
    }
    asset::AssetId id() { return asset::AssetId(take<std::string>()); }
    Option<asset::AssetId> optionalId() {
        if (!flag()) {
            return none;
        }
        return id();
    }
    void fail(std::string why) {
        if (!bytes.failed()) {
            reason = std::move(why);
        }
        bytes.fail();
    }
    bool failed() const { return bytes.failed(); }
    std::string error() const { return reason.empty() ? "the artifact ends early or holds a corrupt length" : reason; }
};

namespace artifact_detail {

inline constexpr usize header_size = 24;

template <typename T> Result<u64, std::string> takeHeader(BinaryDeserializer &in, u64 &body_size) {
    u32 magic = 0;
    u16 version = 0;
    u16 reserved = 0;
    u64 content_hash = 0;
    in >> magic;
    in >> version;
    in >> reserved;
    in >> content_hash;
    in >> body_size;
    if (in.failed() || magic != ArtifactType<T>::magic) {
        return Err("not a " + std::string(ArtifactType<T>::extension) + " artifact");
    }
    if (version != ArtifactType<T>::version) {
        return Err(std::string(ArtifactType<T>::extension) + " artifact version " + std::to_string(version) +
                   " is not " + std::to_string(ArtifactType<T>::version));
    }
    return Ok(content_hash);
}

inline Result<std::string, std::string> readHeaderBytes(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open " + path.string());
    }
    std::string bytes(header_size, '\0');
    input.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    bytes.resize(static_cast<usize>(input.gcount()));
    return Ok(std::move(bytes));
}

} // namespace artifact_detail

/// Cooked artifacts, little-endian: a 24-byte header (the type's magic, version, content hash, body size), then the
/// asset as `encode(BinarySerializer &, const T &)` writes it and `decode(ArtifactDecoder &, T &)` reads it, both found
/// beside `T`. Assets are validated (`T::validate`) before they are written and after they are read.
template <typename T>
Result<Unit, std::string> writeArtifact(const T &asset, u64 content_hash, const std::filesystem::path &path) {
    if (auto valid = asset.validate(); !valid) {
        return Err(path.string() + ": " + valid.unwrap_err());
    }
    BinarySerializer body;
    if (auto encoded = encode(body, asset); !encoded) {
        return Err(path.string() + ": " + encoded.unwrap_err());
    }
    const std::string bytes = body.str();
    BinarySerializer header;
    header << ArtifactType<T>::magic << ArtifactType<T>::version << u16{0} << content_hash
           << static_cast<u64>(bytes.size());
    const std::string whole = header.str() + bytes;
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output.write(whole.data(), static_cast<std::streamsize>(whole.size()))) {
        return Err("cannot write " + path.string());
    }
    return Ok(unit);
}

/// A nonzero `expected_hash` rejects an artifact cooked from other sources.
template <typename T> Result<T, std::string> readArtifact(const std::filesystem::path &path, u64 expected_hash = 0) {
    auto bytes = utils::readFile(path);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    ArtifactDecoder in{BinaryDeserializer(std::move(bytes).unwrap()), {}};
    u64 body_size = 0;
    auto hash = artifact_detail::takeHeader<T>(in.bytes, body_size);
    if (!hash) {
        return Err(path.string() + ": " + hash.unwrap_err());
    }
    if (expected_hash != 0 && hash.unwrap() != expected_hash) {
        return Err(path.string() + " was cooked from other sources than its manifest names");
    }
    if (body_size != in.bytes.remaining()) {
        return Err(path.string() + " is not as long as its header says");
    }
    T asset;
    decode(in, asset);
    if (!in.failed() && in.bytes.remaining() != 0) {
        in.fail("the artifact holds bytes after its asset");
    }
    if (in.failed()) {
        return Err(path.string() + ": " + in.error());
    }
    if (auto valid = asset.validate(); !valid) {
        return Err(path.string() + ": " + valid.unwrap_err());
    }
    return Ok(std::move(asset));
}

/// Reads only the header, so an up-to-date check does not load the asset.
template <typename T> Result<u64, std::string> readArtifactHash(const std::filesystem::path &path) {
    auto bytes = artifact_detail::readHeaderBytes(path);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    BinaryDeserializer in(std::move(bytes).unwrap());
    u64 body_size = 0;
    auto hash = artifact_detail::takeHeader<T>(in, body_size);
    if (!hash) {
        return Err(path.string() + ": " + hash.unwrap_err());
    }
    return hash;
}

} // namespace vernon

#endif
