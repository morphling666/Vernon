# Texture assets

## Source and cooked data

`*.texture.json` is the editable source of truth for texture identity and import
settings. PNG/JPEG files remain source artwork. Runtime-oriented pixels and
mipmaps are generated into disposable `.vtex` files under `.vernon/cache`.
Generated caches are never the only copy of an asset.

The cache stores uncompressed R8, RG8, RGBA8, or SRGB8-alpha8 mip levels using
the render module's texture descriptor enums. This removes runtime image
decoding and avoids a second set of asset-only sampler/format definitions. A
later cooker can add BC/ASTC payloads without changing manifests.

Texture descriptors implement the shared JSON/binary serialization protocol.
JSON keeps enum names readable for editing; binary serialization contains only
authored fields and can be embedded by a future package cooker. Canonical
manifest, root, and source paths are resolved runtime metadata and are not
serialized.

## Cache identity

The cache key is FNV-1a 64 over compiler version, normalized import/sampler
settings, source bytes, and source extension. Asset ID and file location are
excluded so identical texture content can share CPU/GPU resources. FNV-1a is
used only for rebuildable cache identity, not for trust or security decisions.

`.vtex` is explicitly little-endian and versioned. It uses fixed-width fields,
an offset/size table, and validates all ranges before allocating payloads.

## Runtime boundary

Texture cooking, manifests, registries, managers, and providers live under
`Vernon/render/asset` because they use render texture descriptors and
`TextureStorage`. Image decoding and mip generation happen in the texture
compiler. Runtime cache hits only read `.vtex` and upload the complete mip
batch. CPU data is shareable without a graphics context; GPU creation remains
synchronous on the thread that
owns the active OpenGL context. Procedural textures continue to bypass assets.
`TextureAssetManager` caches `Texture2D` values but does not own their GPU
allocations; the selected `TextureStorage` owns allocation and deferred
deletion. Clearing the manager cache only drops its shared references, so
textures copied by callers remain valid.

Python import code dispatches Texture2D by extension and accepts CubeMap faces
explicitly in +X, -X, +Y, -Y, +Z, -Z order. It copies source files, writes
manifests, and invokes the corresponding C++ cooker through `libvcore` pybind.
Keeping binary writing in C++ prevents the import tool and runtime reader from
developing incompatible formats without requiring a separate cooker
executable.

## Unified typed service

`Vernon/asset` contains only the generic, process-wide `AssetService`,
`AssetHandle`, and provider interfaces. Calls use
`AssetService::load<T>(AssetId)` and return `AssetHandle<T>` so repeated loads
can share one cached resource.

Asset types are supplied by `TypedAssetProvider<T>` implementations. Providers
own type-specific registries, compilers, libraries, and caches; the service only
routes by `std::type_index` and replays mounted roots.
Consequently Texture2D and CubeMap retain separate payload/cache formats while
the same public load API can later host MeshAsset without changing the service.
Asset IDs are isolated by type, but duplicate IDs for one type across mounted
roots are rejected.

## Configuration and module boundary

`AssetServiceConfig` is a move-only list of providers and mount roots. Service
initialization registers providers in config order before mounting roots; any
failure shuts down every initialized provider and leaves the service
uninitialized. The empty `AssetService::init()` remains available for headless
tools and tests.

The module owning a concrete asset type owns its provider factory. Render
exposes `addRenderAssetProviders(AssetServiceConfig&)`; the arch-level
`createEngineAssetConfig()` composes those providers with built-in mounts.
Generic `AssetService` includes no render, geometry, or scene resources. Adding
an asset type requires a provider and registration in the owning layer's
factory, not another runtime or module abstraction.

Bootstrap order is `GraphicsRuntime`, `createEngineAssetConfig()`, then
`AssetService::init(config)`. Shutdown destroys `AssetService` before
`GraphicsRuntime`, keeping provider GPU resources inside the graphics runtime
lifetime.
