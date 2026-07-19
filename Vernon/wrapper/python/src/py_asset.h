#ifndef VERNON_PY_ASSET_H
#define VERNON_PY_ASSET_H

#include <string>

namespace vernon {

std::string cookTextureAsset(const std::string &manifest_path, const std::string &asset_root);
std::string cookCubeMapAsset(const std::string &manifest_path, const std::string &asset_root);

} // namespace vernon

#endif
