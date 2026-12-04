# C++ Dependencies, Offline Asset Cooking, and Network Transport (Option A)

Status: proposed. Replaces Vernon's split C++ dependency setup (Conan + ad-hoc
`FetchContent` + git submodules) with a single CMake/`CPM.cmake` mechanism that
cross-compiles cleanly to Desktop (Windows, Linux, macOS), Mobile (iOS, Android),
and WASM (Emscripten), and specifies the engine's cross-platform network module.

Related specs: [module_layout.md](module_layout.md),
[assets/design.md](assets/design.md), [architecture.md](architecture.md).

---

## 1. Problem

Vernon currently pulls C++ dependencies from three overlapping mechanisms:

- **Conan** (`conanfile.py`, `cmake/ConanEnv.cmake`): `opencv/4.12.0`,
  `assimp/5.4.3`, `sdl/3.2.20`, `nlohmann_json/3.12.0`, `lua/5.4.6`,
  `sol2/3.5.0`, `libjpeg/9f` (~73 transitive packages in total).
- **CMake `FetchContent`** (`cmake/Include*.cmake`): `Eigen`, `OSQP`,
  `TinyXML2`, `Clipper2`, `CDT`, `GoogleTest` (plus `Vulkan-Headers` and `NVTX`
  inside VernonRuntime).
- **Git submodules / vendored sources**: `third_party/SDL` (iOS only),
  `Vernon/external/imgui`, `Vernon/external/ImGuizmo`, `Vernon/external/v-hacd`.

This creates recurring failures:

1. **ConanCenter fragility:** CI runners (`ubuntu-latest` GCC 15, `macos-latest`
   Clang 21, Windows Debug) lack prebuilt binaries on ConanCenter, forcing
   source builds of ~73 packages. Any upstream GitHub archive SHA-256 change
   (such as `kuba-zip/0.3.0` from Assimp's unused 3MF exporter) breaks every
   cold build.
2. **Heavy runtime bloat from cooking libraries:** OpenCV (~45 transitive
   packages) is linked into `VernonRenderDevice` and `VernonTextureAssetFormat`
   solely for image decode/encode, pixel-format conversion, and test image
   comparison. Assimp (~12 transitive packages) is linked into `VernonModel`
   solely as an authored-format fallback (primarily `.fbx`) beside Vernon's own
   `.obj` and `.gltf`/`.glb` importers. Neither belongs in a mobile or WASM
   engine runtime.
3. **Duplication and worktree friction:** `SDL3` exists in both Conan (desktop)
   and `third_party/SDL` (iOS). Submodules stay uninitialized or must be copied
   into every `git worktree`. `FetchContent` re-downloads into each build
   directory unless `FETCHCONTENT_SOURCE_DIR_*` is manually passed.

---

## 2. Core Principles

1. **One C++ dependency mechanism:** `CPM.cmake` (a thin wrapper over CMake
   `FetchContent`) with a committed lockfile (`cmake/package-lock.cmake`) and a
   shared `CPM_SOURCE_CACHE`. Zero Conan, zero vcpkg, zero git submodules.
2. **Immutable pins, no archive-hash rot:** Pin dependencies by git commit SHA
   (or annotated tag + commit SHA) via `GIT_REPOSITORY` + `GIT_TAG`, not
   mutable GitHub `/archive/*.tar.gz` checksums.
3. **Strict 3-layer Import vs. Cook vs. Runtime boundary (UE-style):**
   - **Offline Import (Layer 1 → Layer 2, pure Python, no `libvcore`):**
     Heavy authoring formats (`.fbx`, `.dae`, `.stl`, `.ply`, raw URDF/MJCF
     with `.stl`/`.dae` meshes) are imported offline once into checked-in
     **Layer 2 authored assets** (Vernon's `.uasset` equivalent):
     agent-readable JSON manifests (`*.prefab.json`, `*.model.json`,
     `*.robot.json`, `*.texture.json`) paired with portable, version-stable
     bulk binaries (`.glb` for meshes/skeletons/animations, `.png`/`.hdr`/
     `.exr` for textures). Heavy authoring formats are never opened at build
     time or runtime.
   - **Build-time Cook (Layer 2 → Layer 3, C++ host cookers before `libvcore`):**
     Standalone C++ cookers (`VernonModelCooker`, `VernonTextureCooker`) and
     the VernonDSL program cooker deterministically compile checked-in Layer 2
     assets into gitignored Layer 3 runtime binaries (`.vprefab`, `.vmesh`,
     `.vtex`, `.vcollider`, `.vbody`, `.program.json`) under
     `<build_dir>/assets/`.
   - **C++ engine runtime** loads only cooked Layer 3 artifacts and never
     links OpenCV or Assimp. Lightweight single-header image codecs (`stb` +
     `tinyexr`) stay in C++ for texture cooking (`VernonTextureCooker`),
     transient/runtime image decode (embedded glTF textures, HTTP payloads,
     HDR/EXR), viewport capture, and golden tests.
4. **Cross-compilation safe:** Every C++ runtime dependency is pure CMake or a
   small C/C++ source set with **no build-time host code generators** (no
   `protoc`, no Perl/OpenSSL builds). CMake's toolchain file (`iOS`, `Android`,
   `Emscripten`) compiles the entire dependency tree in one pass.
5. **Thin platform-neutral network facade (`Vernon/network`):** Async HTTP first
   to cover 100% of `VirtualPlanet` / `server_app.py` functionality, using
   OS-native HTTP/TLS stacks on Windows, Apple, and WASM so networking never
   introduces OpenSSL or Protobuf.

---

## 3. Target Dependency Layout

### 3.1 C++ Dependencies (`cmake/Dependencies.cmake` via `CPM.cmake`)

All C++ libraries are declared in one file and locked in
`cmake/package-lock.cmake`:

| Library | Role | Build notes | Targets |
|---|---|---|---|
| `SDL3` | Windowing, input, surface creation | Pure CMake (`SDL_SHARED=OFF` for static/WASM/iOS); replaces both Conan `sdl` and `third_party/SDL` submodule | Desktop, iOS, Android, WASM |
| `Eigen` | Linear algebra (`Eigen3::Eigen`) | Header-only (`EIGEN_BUILD_TESTING=OFF`) | All |
| `nlohmann_json` | JSON serialization (`nlohmann_json::nlohmann_json`) | Header-only (`JSON_BuildTests=OFF`) | All |
| `TinyXML2` | URDF / MJCF XML parsing | Small CMake static lib | All |
| `OSQP` | QP solver in robotics/planning | Small CMake static lib (`OSQP_ENABLE_INTERRUPT=OFF`) | All |
| `Clipper2` | 2D polygon clipping in PCG | Small CMake static lib | All |
| `CDT` | Constrained Delaunay triangulation in PCG | Header-only (`SOURCE_SUBDIR CDT`) | All |
| `Lua` (5.4.x) | Scripting VM | ~35 `.c` files wrapped in a small `add_library(lua STATIC ...)` (`LUA_USE_IOS` on iOS) | All |
| `sol2` | C++ Lua bindings | Header-only | All |
| `imgui` (docking) | Editor / debug UI | Wrapped in `VernonImGui` (`IMGUI_USER_CONFIG`) | Desktop, iOS, WASM |
| `ImGuizmo` | Editor gizmos | Compiled into `VernonImGui` | Desktop |
| `stb` (`stb_image`, `stb_image_write`, `stb_image_resize2`) | PNG/JPEG/BMP/HDR decode & resize (`VernonTextureAssetFormat`), viewport PNG capture, transient/runtime image decode, golden tests | Header-only (compiled in one `.cpp` translation unit) | All |
| `tinyexr` | OpenEXR (`.exr`) float/half-float image decode (`VernonTextureAssetFormat`, transient HDR/EXR import) | Header-only with bundled `miniz` (zero external deps, compiled in one `.cpp` unit) | All |
| `cpp-httplib` | Native HTTP client (Linux + initial bring-up) | Header-only; optional `mbedTLS` when Linux HTTPS is needed | Native (Linux / dev) |
| `GoogleTest` | Unit tests | Only fetched when `VERNON_BUILD_TESTS=ON` | Desktop / Host |

Notes:
- `Vernon/external/v-hacd` stays vendored as plain source (small, stable, no
  upstream releases).
- `Vernon::Runtime` (`VernonDSL`) continues to resolve from `vernon-lang` in the
  Python venv or `VERNON_DSL_SOURCE_DIR` (`cmake/IncludeProgram.cmake`), sharing
  the same `CPM_SOURCE_CACHE` / offline flags for its `Vulkan-Headers` and
  `NVTX` headers.
- `nanobind` continues to come from the Python venv for `libvcore` (desktop
  Python bindings only).

### 3.2 Removed from C++

- `OpenCV` and all ~45 transitive Conan packages.
- `Assimp` and all ~12 transitive Conan packages (including `kuba-zip`).
- `conanfile.py`, `cmake/ConanEnv.cmake`, `conan_profile/`.
- `.gitmodules`, `third_party/SDL`, `Vernon/external/imgui`,
  `Vernon/external/ImGuizmo` submodules.
- `cmake/IncludeEigen.cmake`, `IncludeTinyxml2.cmake`, `IncludeOsqp.cmake`,
  `IncludeCDT.cmake`, `IncludeClipper2.cmake`, `IncludeGTest.cmake` (replaced
  by `cmake/Dependencies.cmake`).

### 3.3 Asset Import & Cooking Split

- **Texture cooking & image I/O (stays in C++, zero OpenCV):**
  - `VernonTextureCooker` and `TextureCompiler` stay in C++ (one source of
    truth for `.vtex` v5 layout, cubemap projection, `.cube` 3D LUTs, mipmaps,
    normal renormalization, and FNV-1a 64 hashes — no Python rewrite).
  - Replace OpenCV in `texture_compiler.cpp`, `readback.cpp`,
    `viewport_impl.cpp`, and `testing/common.h` with a small `render::Image`
    pixel buffer + `stb` (`stb_image` for `.png`/`.jpg`/`.jpeg`/`.bmp`/`.hdr`,
    `stb_image_write` for PNG output, `stb_image_resize2` for mip downsampling)
    + `tinyexr` (adding `.exr` support with bundled `miniz`).
  - Mounted runtime assets remain strictly cooked `.vtex`
    ([assets/design.md](assets/design.md)); `stb` + `tinyexr` also cover
    transient/runtime image decode (e.g. embedded `.glb` textures, HTTP
    payloads) across Desktop, Mobile, and WASM at minimal binary cost.
- **Model & robot import / cooking (3-layer JSON + `.glb` authored assets, zero Assimp/ufbx in C++):**
  - Raw authoring 3D formats (`.fbx`, `.dae`, `.stl`, `.ply`, etc.) and
    robotics descriptions (`URDF` / `MJCF` referencing `.stl` or `.dae` link
    meshes) follow UE's explicit **Import → Checked-in Authored Asset → Cook**
    split rather than runtime drag-and-drop or C++ format parsers (no Assimp,
    no `ufbx`).
  - Python offline importers (`assimp-py` + `numpy`, **zero `libvcore`
    dependency**) convert non-native Layer 1 sources into checked-in **Layer 2
    authored assets**: agent-readable JSON manifests (`*.model.json`,
    `*.prefab.json`, `*.robot.json`) paired with portable `.glb` bulk meshes
    (and rewritten sibling `.glb` paths in URDF/MJCF). Because `.glb` is
    portable and version-stable, checked-in assets do not break when internal
    `model_artifact_version` bumps.
  - C++ `VernonModelCooker` (linking `VernonModel` / `VernonRobotics`, which
    keep native `.gltf`/`.glb` and `.obj` importers and drop
    `import/assimp_import.cpp` / Assimp) runs at build time **before**
    `libvcore` to cook every Layer 2 root into gitignored Layer 3 `.vprefab` +
    `.vmesh` / `.vskeleton` / `.vanimation` / `.vcollider` / `.vbody` /
    `.vtex` artifacts that the editor and runtime load by `AssetId`.
    (See [assets/design.md](assets/design.md), "Three-layer asset model", for
    the migration from the transitional `libvcore.cook_*` path.)

---

## 4. Caching, Offline Builds, and CI Contract

1. **Checked-in CPM bootstrap & lockfile:**
   - Commit `cmake/CPM.cmake` (pinned release) and `cmake/package-lock.cmake`
     so configure never downloads CPM itself and every developer/CI resolves
     exact commits.
2. **Shared local source cache:**
   - Set `CPM_SOURCE_CACHE` via environment variable (e.g. `~/.cache/cpm`) or
     default in `CMakePresets.json`.
   - Every build directory (`windows_build`, `asan_build`, `ios_build`,
     `wasm_build`) and every `git worktree` reuses the cached sources with zero
     re-downloads.
   - Setting `CPM_USE_LOCAL_PACKAGES=ON` or `FETCHCONTENT_FULLY_DISCONNECTED=ON`
     gives 100% offline configures once the cache is populated.
3. **CI caching:**
   - GitHub Actions caches `CPM_SOURCE_CACHE` (keyed on
     `cmake/package-lock.cmake`) plus `ccache`/`sccache` (keyed on OS +
     compiler + lockfile).
   - No `conan install`, no double Release+Debug installs, and no runner
     breakages when `ubuntu-latest` or `macos-latest` bumps GCC/Clang.
4. **Cross-platform presets (`CMakePresets.json`):**
   - Standard configure/build presets for `windows-release`, `linux-release`,
     `macos-release`, `ios-arm64`, `ios-sim`, and `wasm-emscripten`, each
     passing only the target's CMake toolchain file (`ios.toolchain.cmake`,
     `Emscripten.cmake`, etc.).

---

## 5. Network Module (`Vernon/network`)

To match `VirtualPlanet`'s networking (`ARTrackerActor`, `PlanetTileClient`,
`PlanetSpawnFieldClient`, `SyncStatesClient` talking to
`applications/robot/server_app.py`), the engine needs a single async HTTP
transport first, with clean room for real-time gameplay transports later.

### 5.1 Module Placement & Dependencies

- `VernonNetwork` sits in the `backends` layer of
  [module_layout.md](module_layout.md): depends **only** on `VernonUtils`
  (plus OS network libraries / `cpp-httplib`).
- No dependency on `render`, `scene`, `world`, `physics`, OpenSSL, or Protobuf.

### 5.2 Async HTTP API

Non-blocking request/response API modeled on UE's `FHttpModule`, supporting
both JSON (`/login`, `/sync_states`) and binary payloads (`/upload`,
`/get_tiles`, `/get_spawn_fields`):

```cpp
namespace vernon::net {

struct HttpRequest {
    std::string method{"GET"};
    std::string url;
    std::vector<std::pair<std::string, std::string>> headers;
    std::vector<u8> body;
    f32 timeout_s{30.0F};
};

struct HttpResponse {
    i32 status_code{0};
    std::vector<std::pair<std::string, std::string>> headers;
    std::vector<u8> body;
    std::string error; // empty on transport success
};

using RequestId = u64;
using HttpCallback = std::function<void(HttpResponse)>;

class HttpClient {
public:
    RequestId send(HttpRequest request, HttpCallback on_complete);
    void cancel(RequestId id);
    void cancelAll();
    /// Dispatches completed callbacks on the caller's (main) thread.
    void poll();
};

} // namespace vernon::net
```

Invariants:
- `send()` never blocks the game loop; network I/O runs asynchronously.
- Callbacks run **only** inside `poll()` on the main thread (no cross-thread
  mutation of `World` or ECS state).
- `cancel(id)` / `~HttpClient()` guarantees cancelled callbacks never fire
  afterward.
- Supports concurrent in-flight requests (for tile streaming) and caller-level
  serialization (for ordered `sync_states` saves).

### 5.3 Platform Backends

| Platform | Stage 1 (Bring-up) | Stage 2 (Production HTTPS / Store) | Extra C++ deps |
|---|---|---|---|
| **Windows** | `cpp-httplib` + worker pool | `WinHTTP` (`winhttp.lib`) | None (Stage 2) |
| **macOS / iOS** | `cpp-httplib` + worker pool | `NSURLSession` (Objective-C++, App Store IPv6 & ATS compliant) | None (Stage 2) |
| **WASM** | `emscripten_fetch` (browser `fetch()`) | `emscripten_fetch` | None |
| **Linux** | `cpp-httplib` + worker pool | `cpp-httplib` + `mbedTLS` (pure CMake via CPM) | `cpp-httplib` (+ `mbedTLS` for HTTPS) |

### 5.4 Future Real-Time Gameplay Transports (Deferred)

When real-time multiplayer / server-push is needed beyond request/response
HTTP, add a separate `MessageTransport` interface inside `Vernon/network`
without changing HTTP callers:

- **Server-push / reliable streaming (Desktop + Mobile + WASM, compatible with
  FastAPI `@app.websocket`):** `IXWebSocket` (native, using Apple
  `Security.framework` or `mbedTLS`) + `<emscripten/websocket.h>` (WASM).
- **Low-latency unreliable + reliable UDP (Desktop + Mobile):** `zpl-c/enet`
  (header-only C with IPv6 support for iOS App Store, pure CMake via CPM).
- **Explicitly avoided in Option A:** `GameNetworkingSockets` / `gRPC` /
  `OpenSSL` / `Protobuf` unless a dedicated prebuilt-dependency pipeline is
  introduced later.

---

## 6. Phased Migration Plan

Each phase is independently shippable and keeps CI and tests green.

### Phase 0 — Stabilize existing Conan CI (short-term bridge)
- Keep `self.options["assimp"].with_3mf_exporter = False` in `conanfile.py`.
- Update `cmake/ConanEnv.cmake` to install only the active `CMAKE_BUILD_TYPE`
  on single-config generators (and skip Debug in Release-only CI).
- Add `~/.conan2` caching to `.github/workflows/main.yml`.
- **Exit gate:** Linux, macOS, and Windows CI configure and build reliably.

### Phase 1 — Introduce `CPM.cmake` and remove git submodules
- Vendor `cmake/CPM.cmake`, create `cmake/Dependencies.cmake` and
  `cmake/package-lock.cmake`.
- Migrate existing `FetchContent` deps (`Eigen`, `TinyXML2`, `OSQP`,
  `Clipper2`, `CDT`, `GoogleTest`) into `cmake/Dependencies.cmake`.
- Migrate `SDL3` (all platforms, replacing Conan `sdl` and `third_party/SDL`),
  `imgui`, and `ImGuizmo` into `cmake/Dependencies.cmake`; remove `.gitmodules`.
- Add `CPM_SOURCE_CACHE` caching to CI.
- **Exit gate:** Full build + `ctest` + Python tests pass on Desktop with zero
  git submodules and `SDL3` no longer in `conanfile.py`.

### Phase 2 — Remove `OpenCV` from C++
- Add `stb` (`stb_image`, `stb_image_write`, `stb_image_resize2`) and `tinyexr`
  to `cmake/Dependencies.cmake` via CPM.
- Introduce `vernon::render::Image` (dimensions, channels, float32/u8 pixel
  storage) in `VernonRenderDevice` / `VernonTextureAssetFormat` to replace
  `cv::Mat` in `texture_compiler.cpp`, `readback.h/.cpp`, `viewport_impl.cpp`,
  and `testing/common.h`.
- Switch `texture_compiler.cpp` decode/resize from OpenCV to `stb_image` +
  `tinyexr` (adding `.exr` to `texture_asset.cpp`) + `stb_image_resize2`,
  keeping `VernonTextureCooker` in C++ and `.vtex` v5 output compatible.
- Remove `OpenCV` (and macOS `libjpeg` override) from `conanfile.py`, and
  remove the hardcoded OpenCV include path in `scripts/bootstrap_ios_app.py`.
- **Exit gate:** Zero `#include <opencv2/...>` in C++; all render, texture
  (including `.hdr` and `.exr` tests), and golden image tests pass.

### Phase 3 — Remove `Assimp` from C++
- Remove `Vernon/model/import/assimp_import.cpp` and `assimp` from
  `conanfile.py`; keep native `.gltf`/`.glb` and `.obj` importers in
  `VernonModel`.
- Implement offline Python import tooling for authoring 3D formats
  (`.fbx`, `.dae`, `.stl`, `.ply`, and `URDF`/`MJCF` referencing them):
  - Target architecture (Decision 1): pure-Python offline import writes
    checked-in Layer 2 authored assets (JSON manifests `*.model.json` /
    `*.robot.json` / `*.prefab.json` + portable `.glb` bulk meshes) with zero
    `libvcore` dependency, so C++ `VernonModelCooker` cooks all Layer 3
    `.vprefab` + part artifacts at build time before `libvcore` builds.
- **Exit gate:** Zero `#include <assimp/...>` in C++; all `ModelUnitTests`,
  `ApiUnitTests`, and `RobotSimulatorTests` pass.

### Phase 4 — Remove Conan completely
- Move the remaining small Conan packages (`nlohmann_json`, `Lua`, `sol2`) into
  `cmake/Dependencies.cmake` via CPM.
- Delete `conanfile.py`, `cmake/ConanEnv.cmake`, `conan_profile/`, and remove
  `conan` from `pyproject.toml`.
- Add `CMakePresets.json` covering Desktop, iOS, and Emscripten (WASM).
- **Exit gate:** Cold build on Windows, Linux, macOS, iOS, and WASM configures
  and builds using only CMake + `CPM_SOURCE_CACHE` (and Python for asset/DSL
  cooking).

### Phase 5 — Add `Vernon/network` (`HttpClient`)
- Implement `VernonNetwork` with the async `HttpClient` API (§5.2), starting
  with `cpp-httplib` (native) + `emscripten_fetch` (WASM), then adding
  `NSURLSession` (macOS/iOS) and `WinHTTP` (Windows).
- Add unit tests against a local mock HTTP server (JSON POST, binary
  octet-stream download, timeout, cancellation, main-thread `poll()` delivery)
  and an integration test against `applications/robot/server_app.py`'s
  `/login`, `/sync_states`, `/get_tiles`, and `/get_spawn_fields`.
- **Exit gate:** `VernonNetwork` tests pass on Desktop, iOS, and WASM without
  blocking the frame loop.

---

## 7. Resolved Decisions

1. **3D authoring & robotics formats (`.fbx`, `.dae`, `.stl`, `.ply`, `URDF`/`MJCF`):**
   Use UE's three-layer **Import → Checked-in Authored Asset → Cook** split
   rather than adding C++ format parsers (no Assimp, no `ufbx`) or cooking
   directly to Layer 3 through `libvcore`. Pure-Python offline importers
   (`assimp-py` + `numpy`) convert non-native Layer 1 files into checked-in
   Layer 2 assets — agent-readable JSON manifests (`*.model.json`,
   `*.prefab.json`, `*.robot.json`) plus portable `.glb` bulk meshes — with no
   `libvcore` dependency. C++ `VernonModelCooker` then cooks all Layer 2 roots
   into gitignored Layer 3 `.vprefab` + part artifacts at build time (strictly
   before `libvcore`), and the Editor and runtime load only cooked assets by
   `AssetId` (see `specs/assets/design.md` and `specs/robotics/design.md`).
2. **Image codecs (`stb` + `tinyexr`):** Keep `VernonTextureCooker` in C++ and
   replace OpenCV with `render::Image` + `stb` (`stb_image`, `stb_image_write`,
   `stb_image_resize2`) + `tinyexr` (bundled `miniz`) across all targets so
   `.png`, `.jpg`, `.jpeg`, `.bmp`, `.hdr`, and `.exr` are all supported for
   cooking, transient/runtime image decode, viewport capture, and golden tests.
3. **General-purpose data formats (`nlohmann_json`, `tinyxml2`):** Keep both in
   the C++ dependency set via CPM as lightweight JSON/XML utilities for engine
   and game development, independent of removing runtime raw URDF/MJCF loading.
4. **`v-hacd`:** Keep vendored as plain source under `Vernon/external/v-hacd`.
