#ifndef VERNON_ASSET_SOURCE_FILE_H
#define VERNON_ASSET_SOURCE_FILE_H

#include "asset/artifact.h"

#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>

namespace vernon {

/// Specialized for each Layer 2 source binary type (assets/design.md, "Layer rule") with its file `extension`, its
/// `magic`, the `version` it is written at, and the `oldest` version its decoder still reads.
template <typename T> struct SourceType;

namespace source_detail {

inline constexpr usize header_size = 16;

template <typename T> Result<u16, std::string> takeHeader(BinaryDeserializer &in) {
    u32 magic = 0;
    u16 version = 0;
    u16 reserved = 0;
    u64 body_size = 0;
    in >> magic;
    in >> version;
    in >> reserved;
    in >> body_size;
    if (in.failed() || magic != SourceType<T>::magic) {
        return Err("not a " + std::string(SourceType<T>::extension) + " source file");
    }
    if (version < SourceType<T>::oldest || version > SourceType<T>::version) {
        return Err(std::string(SourceType<T>::extension) + " version " + std::to_string(version) + " is not in [" +
                   std::to_string(SourceType<T>::oldest) + ", " + std::to_string(SourceType<T>::version) + "]");
    }
    if (body_size != in.remaining()) {
        return Err(std::string(SourceType<T>::extension) + " source file is not as long as its header says");
    }
    return Ok(version);
}

} // namespace source_detail

/// Layer 2 source binaries, little-endian: a 16-byte header (the type's magic, version, reserved, body size), then the
/// asset as `encodeSource(BinarySerializer &, const T &)` writes it and `decodeSource(ArtifactDecoder &, T &, u16
/// version)` reads it, both found beside `T`. Unlike a cooked artifact, a source file is checked in and never rebuilt,
/// so it carries no content hash and decoders read every version from `oldest` on, upgrading in memory
/// (assets/design.md, "Versioning"). Assets are validated (`T::validate`) before they are encoded and after they are
/// decoded.
template <typename T> Result<std::string, std::string> encodeSourceBytes(const T &asset) {
    if (auto valid = asset.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    BinarySerializer body;
    if (auto encoded = encodeSource(body, asset); !encoded) {
        return Err(std::move(encoded).unwrap_err());
    }
    const std::string bytes = body.str();
    BinarySerializer header;
    header << SourceType<T>::magic << SourceType<T>::version << u16{0} << static_cast<u64>(bytes.size());
    return Ok(header.str() + bytes);
}

template <typename T> Result<T, std::string> decodeSourceBytes(std::string bytes) {
    ArtifactDecoder in{BinaryDeserializer(std::move(bytes)), {}};
    auto version = source_detail::takeHeader<T>(in.bytes);
    if (!version) {
        return Err(std::move(version).unwrap_err());
    }
    T asset;
    decodeSource(in, asset, version.unwrap());
    if (!in.failed() && in.bytes.remaining() != 0) {
        in.fail("the source file holds bytes after its asset");
    }
    if (in.failed()) {
        return Err(in.reason.empty() ? std::string("the source file ends early or holds a corrupt length") : in.reason);
    }
    if (auto valid = asset.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(asset));
}

template <typename T> Result<Unit, std::string> writeSource(const T &asset, const std::filesystem::path &path) {
    auto bytes = encodeSourceBytes(asset);
    if (!bytes) {
        return Err(path.string() + ": " + bytes.unwrap_err());
    }
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output.write(bytes.unwrap().data(), static_cast<std::streamsize>(bytes.unwrap().size()))) {
        return Err("cannot write " + path.string());
    }
    return Ok(unit);
}

template <typename T> Result<T, std::string> readSource(const std::filesystem::path &path) {
    auto bytes = utils::readFile(path);
    if (!bytes) {
        return Err(std::move(bytes).unwrap_err());
    }
    auto asset = decodeSourceBytes<T>(std::move(bytes).unwrap());
    if (!asset) {
        return Err(path.string() + ": " + asset.unwrap_err());
    }
    return asset;
}

} // namespace vernon

#endif
