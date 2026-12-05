#ifndef VERNON_SCENE_MODEL_ARTIFACT_H
#define VERNON_SCENE_MODEL_ARTIFACT_H

#include "asset/artifact.h"
#include "model/model_assets.h"

#include <string>
#include <string_view>

namespace vernon {

inline constexpr u16 model_artifact_version = 13;

template <> struct ArtifactType<MeshAsset> {
    static constexpr std::string_view extension = ".cooked.vmesh";
    static constexpr u32 magic = 0x48534D56; // "VMSH"
    static constexpr u16 version = model_artifact_version;
};
template <> struct ArtifactType<TetMeshAsset> {
    static constexpr std::string_view extension = ".cooked.vtetmesh";
    static constexpr u32 magic = 0x54455456; // "VTET"
    static constexpr u16 version = model_artifact_version;
};
template <> struct ArtifactType<PolylineAsset> {
    static constexpr std::string_view extension = ".cooked.vpolyline";
    static constexpr u32 magic = 0x594C5056; // "VPLY"
    static constexpr u16 version = model_artifact_version;
};
template <> struct ArtifactType<SkeletonAsset> {
    static constexpr std::string_view extension = ".cooked.vskeleton";
    static constexpr u32 magic = 0x4C4B5356; // "VSKL"
    static constexpr u16 version = model_artifact_version;
};
template <> struct ArtifactType<AnimationAsset> {
    static constexpr std::string_view extension = ".cooked.vanimation";
    static constexpr u32 magic = 0x4D4E4156; // "VANM"
    static constexpr u16 version = model_artifact_version;
};
template <> struct ArtifactType<PrefabAsset> {
    static constexpr std::string_view extension = ".cooked.vprefab";
    static constexpr u32 magic = 0x42465056; // "VPFB"
    static constexpr u16 version = model_artifact_version;
};

/// Meshes keep the columns the mesh kinds read, so loading derives no attribute; assets name the assets they use by
/// id. See `writeArtifact` for the file layout.
Result<Unit, std::string> encode(BinarySerializer &out, const MeshAsset &mesh);
Result<Unit, std::string> encode(BinarySerializer &out, const TetMeshAsset &mesh);
Result<Unit, std::string> encode(BinarySerializer &out, const PolylineAsset &line);
Result<Unit, std::string> encode(BinarySerializer &out, const SkeletonAsset &skeleton);
Result<Unit, std::string> encode(BinarySerializer &out, const AnimationAsset &animation);
Result<Unit, std::string> encode(BinarySerializer &out, const PrefabAsset &prefab);
void decode(ArtifactDecoder &in, MeshAsset &mesh);
void decode(ArtifactDecoder &in, TetMeshAsset &mesh);
void decode(ArtifactDecoder &in, PolylineAsset &line);
void decode(ArtifactDecoder &in, SkeletonAsset &skeleton);
void decode(ArtifactDecoder &in, AnimationAsset &animation);
void decode(ArtifactDecoder &in, PrefabAsset &prefab);

} // namespace vernon

#endif
