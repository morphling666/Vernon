#ifndef VERNON_PY_ASSET_H
#define VERNON_PY_ASSET_H

#include <string>

namespace vernon {

// Compiles an authored texture manifest of any dimension in memory and returns its asset id; the build-time texture
// cook produces the artifacts.
std::string validateTextureAsset(const std::string &manifest_path, const std::string &asset_root);

} // namespace vernon

#endif
