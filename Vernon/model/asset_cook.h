#ifndef VERNON_MODEL_ASSET_COOK_H
#define VERNON_MODEL_ASSET_COOK_H

#include "model/model_cook.h"

#include <vector>

namespace vernon {

/// `*.mesh.json`: a mesh document and its `.vmesh` as `<id>.cooked.vmesh` (`cookMesh`). A mesh nothing draws has no
/// cooked form, so it writes nothing; the prefabs whose colliders are cut from it read its source.
CookKind meshCookKind();
/// `*.skeleton.json` as `<id>.cooked.vskeleton`.
CookKind skeletonCookKind();
/// `*.animation.json` and its `.vanimation` as `<id>.cooked.vanimation` (`cookAnimation`).
CookKind animationCookKind();

/// Every kind a Layer 2 root cooks with: meshes, skeletons, animations and prefabs.
std::vector<CookKind> assetCookKinds();

/// The kinds of the documents the runtime loads as they are, for packaged builds (assets/design.md, "Packaged
/// builds"): materials, material instances, physics materials and motors, each validated by its parser and written as
/// `<id>.<type>.cooked.json` (`asset::cookedDocumentSuffix`). A kind's type is `<type>.document`, so its records
/// (`<id>.<type>.document.cooked.json`) never take a cooked document's name.
std::vector<CookKind> documentCookKinds();

} // namespace vernon

#endif
