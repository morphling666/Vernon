#ifndef VERNON_ASSET_BOOTSTRAP_H
#define VERNON_ASSET_BOOTSTRAP_H

#include "asset/asset_service.h"
#include "model/model_cook.h"

#include <functional>

namespace vernon {

/// What a process mounts (assets/design.md, "The editor loads Layer 2", "Packaged builds"): a development process the
/// authored built-ins from the source tree with what the build derives from them, as the editor loads `.uasset`s; a
/// packaged one only cooked roots, its documents cooked to `.<type>.cooked.json`.
enum class AssetLayout : u8 { Development, Packaged };

// Cooked built-ins come from the build tree, which mirrors assets/builtin/; the built-in models are cooked into a root
// of their own, and a packaged layout reads the built-in documents from theirs.
std::vector<std::filesystem::path> engineBuiltinAssetRoots(AssetLayout layout = AssetLayout::Development);

/// The engine's providers over its built-in roots, with Programs on the process's devices (`backend::Runtime`). Made
/// after the graphics device, if the process has one: textures live on it, so a process without one serves none.
Result<asset::AssetServiceConfig, std::string> createEngineAssetConfig(AssetLayout layout = AssetLayout::Development);

/// Mounts Layer 2 roots as the editor loads them (assets/design.md, "Editor"), as UE's editor loads `.uasset`s: each
/// root's documents by id, and what its meshes, skeletons, animations and prefabs derive into `derived`, the editor's
/// derived-data cache, mounted beside them. Derivation is the build's cook (`assetCookKinds`), so the editor draws
/// what ships, and a derivation whose inputs are unchanged is kept, so an up-to-date `derived` costs only the check.
/// The `AssetService` must be initialized and serve the built-in lit materials; no other process may derive into
/// `derived` at once, and `derived` may hold no other cook's output.
Result<CookSummary, std::string> mountAuthoredRoots(const std::vector<std::filesystem::path> &roots,
                                                    const std::filesystem::path &derived);

/// After documents under `roots` changed: re-derives what the edits changed and starts the `AssetService` again from
/// `config` with the roots mounted (`mountAuthoredRoots`), so later loads see the edits. Providers cannot forget a
/// root, so the service is made anew; assets loaded before stay alive in their handles until their holders let go.
Result<CookSummary, std::string>
reloadAuthoredRoots(const std::function<Result<asset::AssetServiceConfig, std::string>()> &config,
                    const std::vector<std::filesystem::path> &roots, const std::filesystem::path &derived);

} // namespace vernon

#endif
