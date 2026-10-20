#include "texture.h"

namespace vernon::render {
template <> TextureStorage &Texture<2>::defaultStorage() { return defaultResidentStorage(); }

template <> TextureStorage &Texture<3>::defaultStorage() { return defaultResidentStorage(); }

} // namespace vernon::render
