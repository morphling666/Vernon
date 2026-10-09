# GraphicsRuntime 与 Texture 资源重构

## 范围

引入由唯一 `MainWindow` 随 GL context 初始化和关闭的全局 `GraphicsRuntime`，将
`Texture2D/Texture3D` 的底层资源所有权迁移到可替换的
`TextureStorage/GraphicsDevice` 抽象。

本轮：

- 只实现 OpenGL resident backend。
- 提供明确失败的 2D `VirtualTextureStorage` 空实现。
- 删除没有调用方的 `Texture1D`；LUT/curve 使用高度为 1 的
  `Texture2D`。
- 保留 `Texture2D/Texture3D`。
- `TextureAssetManager` 继续只处理 2D 图片资产，并改为按值缓存和返回
  `Texture2D`。
- 不增加 `EngineContext`。
- 不重命名 Scene 中现有的 `render::RenderContext`。

## 目标架构

```mermaid
flowchart TD
  App[Application] --> Window[MainWindow]
  Window -->|"init / shutdown"| Runtime[GraphicsRuntime]
  Runtime --> Device[GraphicsDevice]
  Runtime --> Resident[ResidentTextureStorage]
  Runtime --> Virtual[VirtualTextureStorageStub]
  Resident --> Device
  Virtual --> Device
  AssetManager[TextureAssetManager] --> Resident
  AssetManager --> Virtual
  Texture["Texture Value (2D/3D)"] --> Control[SharedTextureResource]
  Control -->|"owner pointer"| Resident
  Control -.->|"future"| Virtual
```

- `GraphicsRuntime` 是唯一全局图形入口，由唯一 `MainWindow` 与主 GL context
  共同管理生命周期。它拥有
  backend-neutral `GraphicsDevice`、resident storage 和 virtual storage，
  并禁止重复初始化。
- `TextureStorage` 是资源分配和释放的多态接口。`TextureResource` 保存
  allocation handle 与实际创建它的 `TextureStorage*`。
- `Texture2D/3D` 复制只复制 `shared_ptr<TextureResource>`。重新调用
  `createTexture()` 时，当前副本创建新的 control block，不影响其他副本。
- `TextureAssetManager` 只是 storage 的客户端。程序纹理、render target、
  shadow map 等仍可通过现有 `createTexture*` API 创建，不要求 Asset ID。

## GraphicsRuntime 与 backend 基础

- 在 `Vernon/render/graphics_runtime.h/.cpp` 增加：
  - `GraphicsRuntime::initialize(GraphicsBackend)`
  - `flush()`
  - `shutdown()`
  - `device()`
  - `residentTextures()`
  - `virtualTextures()`
- 记录初始化线程，并在 debug 中检查 GPU 操作和 shutdown 顺序。
- 在 `Vernon/render/backend/` 定义：
  - `GraphicsBackend`
  - 带 `index + generation` 的 `DeviceTextureHandle`
  - `TextureTarget` 使用明确的 `Texture2D/Texture3D/TextureCubeMap/TextureBuffer`
  - 2D、3D、CubeMap 分别使用强类型 descriptor 与 mip upload，不允许用同一
    结构表达无效字段组合
  - backend-neutral format/usage/sampler enums
  - 2D/3D mip upload view
  - 最小 `GraphicsDevice` texture
    create/upload/bind/destroy/native-handle 接口
- 在 `Vernon/backends/OpenGL/` 实现 `OpenGLGraphicsDevice`，将本轮涉及的
  `glGenTextures/glTexImage*/glDeleteTextures` 收口到 backend。
- `nativeHandle()` 仅作为现有 `textureId()`、ImGui、Framebuffer 和 readback
  的过渡 escape hatch。
- `GraphicsRuntime::flush()` 在有效 GL context 上处理延迟删除。
- `shutdown()` 先清空 storages、flush deletion，再销毁 device。
- 暂时保留 `Vernon/backends/OpenGL/opengl_impl.h` 给未迁移的
  buffer/FBO/shader 路径，避免扩大为全量 RHI 重构。

## Storage 与 Texture 值语义

- 新增 `Vernon/render/texture_storage.h`：
  - `TextureStorage::create()`
  - `release()`
  - `bind()`
  - `nativeHandle()`
  - `kind()`
- Allocation 使用 generation，防止 stale handle 被重复使用。
- 实现 backend-neutral 的 `ResidentTextureStorage`：
  - allocation 到 GPU handle 的 slot map
  - active resource count
  - deferred release
  - 生命周期由 `GraphicsRuntime` 管理
- 增加 `VirtualTextureStorage` 空实现：
  - 满足相同接口和 `update()/flush()` 生命周期
  - 本轮所有 `create()` 返回明确的 `Unsupported`
  - 不允许静默 fallback
  - 未来第一版 VT 仅支持 2D
  - 3D virtual descriptor 返回 `UnsupportedDimension`
- 重构 `Vernon/render/texture.h/.cpp`：
  - 删除当前误命名的 `VirtualTexture::instance()` GLuint ref-count singleton
  - `TextureTrait` 改持有 `shared_ptr<TextureResource>`
  - 默认 copy/move 共享 control block
  - `releaseTexture()` 只重置当前引用
- 保留 `Texture2D/3D` 的创建、bind、`textureId()`、`texImage()` 和 readback
  API，内部创建全部委托给 resident storage。
- 删除 `Texture1D`；LUT/curve 使用 `N×1` Texture2D。
- CubeMap 使用六个 face upload 进入 resident storage；TextureBuffer
  作为已有 Buffer 的 GL view 保留兼容路径。
- 显式 runtime API 接受 `TextureStorage&`，便于测试；默认 API 使用
  `GraphicsRuntime::residentTextures()`。
- Texture3D 完整支持 resident 创建、上传、复制和重新绑定；3D VT 暂不实现。

## Application 与 MainWindow 生命周期

- 修改 `Vernon/arch/ui_system/window.cpp`：
  - `MainWindow` 在 GL context current 后初始化 `GraphicsRuntime`
  - 销毁 GL context 前关闭 `GraphicsRuntime`
- `GUI` 构造函数在 `MainWindow` 和 runtime 就绪后完成 ImGui、
  `assets_manager` 与内建 UI 初始化，不暴露半初始化状态。
- 修改 `Vernon/arch/ui_system/application.cpp`：
  - headless 默认构造不启动 `GraphicsRuntime`
  - `addGUI()` 只允许首次建立图形环境
- `GUI::destroy()` 先释放 assets 与 ImGui，再通过 `destroy(-1)` 递归销毁
  子 UI 和 `MainWindow`；MainWindow 在 GL context 前关闭 runtime。
- 固定关闭顺序：

```text
system_graph_.reset()
→ Asset/Material/GUI GPU resource cleanup
→ GraphicsRuntime::shutdown()
→ GL context/window/SDL teardown
```

- 暂时只支持一个 graphics Application。重复初始化立即 assert/error。
- 完整 shutdown 后必须允许后续测试重新创建 Application/GraphicsRuntime。

## TextureAssetManager

- 修改 `Vernon/asset/texture/texture_asset_manager.h/.cpp`：
  - 构造时可显式注入 resident/virtual storage
  - 提供使用 `GraphicsRuntime` 默认 storages 的便捷构造
- GPU API 改为 `Result<Texture2D, string>` 按值返回。
- `gpu_cache_` 强持有 `Texture2D` 值，并按 content hash 去重。
- Texture2D 副本共享 control block/GPU allocation。
- `clearGpu()/unloadGpu()` 只移除 AssetManager 自己的引用，外部副本继续有效。
- CPU cache 继续使用 `shared_ptr<const TextureAssetData>`，避免复制 mip
  payload。
- `validate()` 检查 cache hash、storage owner 与 allocation generation。
- 2D texture manifest 增加：

```json
"streaming": "auto"
```

支持 `resident|virtual|auto`：

- 本轮 `auto` 解析为 resident。
- 显式 `virtual` 通过 stub 返回未支持错误。
- `scripts/import_asset.py` 默认生成该字段。
- 不改变当前 `.vtex` CPU cook 格式。
- 本轮不增加 3D volume asset importer；Texture3D 只覆盖 runtime resident。

## 兼容边界

本轮暂不迁移：

- `Vernon/render/gbuffer.cpp` 中的 raw GLuint
- 通用 `DeviceResource<T>`
- shader/buffer/FBO backend
- Scene 中现有的 `render::RenderContext` 命名

Texture2D/3D/CubeMap resident resource 必须走新 storage。TextureBuffer
保留兼容路径。

现有 FrameBuffer、Material、terrain、GLTF、ImGui 和 render passes 保持调用
方式不变：

- resident OpenGL texture 的 `textureId()` 继续返回 GLuint。
- virtual stub 在创建阶段提前返回错误，不产生伪造 native handle。

## 设计记录

- 在 `specs/render/design.md` 记录：
  - GraphicsRuntime 单 graphics-app 约束
  - Application shutdown 顺序
  - Texture copy/rebind invariant
  - Storage/Device 分层
  - OpenGL compatibility escape hatch
  - VirtualTextureStorage stub 边界
- 更新 `specs/assets/design.md`，说明 AssetManager 不拥有底层 GPU allocation。

## 验证

纯生命周期/CPU 测试：

- GraphicsRuntime 重复 init 被拒绝。
- 完整 shutdown 后可以重建。
- Generation 拒绝 stale handle。
- VirtualTextureStorage 对 2D 返回未实现。
- VirtualTextureStorage 对 3D 返回 `UnsupportedDimension`。
- TextureAssetManager 正确选择 `streaming`。

Windows 本地图形测试：

- 复制 Texture2D/3D 后 native ID 相同。
- 一个副本重新 create 后获得新 ID，另一个仍保持旧 ID。
- 验证 3D upload 的 width/height/depth。
- AssetManager 两次 load 共享 allocation。
- 清除 manager cache 后外部副本仍有效。
- 最后一个副本释放只触发一次 backend deletion。

回归：

- 运行现有 `TextureAssetTest`。
- 运行 Python importer tests。
- 运行 `TextureAssetGpuTest`。
- 运行 forward/shadow/outline golden tests。
- SSH/headless 环境只跑 CPU/Python；graphics tests 在 Windows 本机会话执行。
- 使用 `windows_build` 构建 `tests`。
- 执行 lints 与 `git diff --check`。
- Linux/macOS 可用时至少验证 OpenGL backend 编译。

## 实施清单

- [ ] 实现 GraphicsRuntime、最小 GraphicsDevice 抽象与 OpenGL device。
- [ ] 实现 TextureStorage、OpenGL resident storage 和 VirtualTextureStorage stub。
- [ ] 将 TextureTrait 迁移到 shared TextureResource，并保留现有 API。
- [ ] 将 GraphicsRuntime 接入 MainWindow context 生命周期，并由 Application 保证
  systems/assets 先于 GUI/MainWindow 销毁。
- [ ] 将 TextureAssetManager 改为 storage 注入、按值 GPU cache 与 streaming 选择。
- [ ] 完成生命周期、复制重绑定、cache、stub、Python 和渲染回归验证。
