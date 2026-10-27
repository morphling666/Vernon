#include "arch/ui_system/ui.h"

#include "arch/ui_system/ui_renderer.h"
#include "asset/asset_service.h"
#include "logger/logger.h"

#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>

namespace vernon::ui {
namespace {

ImVec2 imVec2(const Eigen::Vector2f &value) { return {value.x(), value.y()}; }

Eigen::Vector2f vector2(const ImVec2 &value) { return {value.x, value.y}; }

/// The label ImGui shows for `label`, identified by `key` alone.
std::string keyed(std::string_view label, std::string_view key) {
    std::string keyed_label(label);
    keyed_label += "###";
    keyed_label += key;
    return keyed_label;
}

usize buttonIndex(MouseButton button) { return static_cast<usize>(button - LeftButton); }

bool contains(const std::vector<Key> &keys, Key key) { return std::find(keys.begin(), keys.end(), key) != keys.end(); }

KeyboardModifier modifiers(const ImGuiIO &io) {
    u32 held = NoModifier;
    held |= io.KeyCtrl ? ControlModifier : NoModifier;
    held |= io.KeyShift ? ShiftModifier : NoModifier;
    held |= io.KeyAlt ? AltModifier : NoModifier;
    held |= io.KeySuper ? SuperModifier : NoModifier;
    return static_cast<KeyboardModifier>(held);
}

} // namespace

std::array<u32, 2> ViewportInput::extent() const {
    const Eigen::Vector2f pixels = size.cwiseProduct(scale).cwiseMax(1.0F);
    return {static_cast<u32>(pixels.x()), static_cast<u32>(pixels.y())};
}

bool ViewportInput::down(MouseButton button) const { return buttons_down.at(buttonIndex(button)); }

bool ViewportInput::pressed(MouseButton button) const { return buttons_pressed.at(buttonIndex(button)); }

bool ViewportInput::released(MouseButton button) const { return buttons_released.at(buttonIndex(button)); }

bool ViewportInput::keyDown(Key key) const { return contains(keys_down, key); }

bool ViewportInput::keyPressed(Key key) const { return contains(keys_pressed, key); }

bool ViewportInput::keyReleased(Key key) const { return contains(keys_released, key); }

void Host::beginFrame(Option<u32> dock_space, f64 fps) {
    VERNON_EXPECT(!framed_, "a frame is closed before the next opens");
    dock_space_ = dock_space;
    fps_ = fps;
    framed_ = true;
}

void Host::endFrame() {
    framed_ = false;
    std::vector<Queued> queued = std::move(queued_);
    queued_.clear();
    for (const Queued &message : queued) {
        message.message.publish(*message.world);
    }
}

const render::Texture2D &Host::image(const std::string &asset) {
    auto found = images_.find(asset);
    if (found == images_.end()) {
        auto loaded = asset::AssetService::load<render::Texture2D>(asset);
        if (!loaded) {
            VERNON_PANIC("Failed to load UI image '{}': {}", asset, loaded.unwrap_err());
        }
        found = images_.emplace(asset, *std::move(loaded).unwrap()).first;
    }
    return found->second;
}

Ui::Scope::~Scope() {
    if (ui_ != nullptr) {
        ui_->close();
    }
}

Ui::Ui(Host &host, world::World &world) : host_(host), world_(world) {}

Ui::~Ui() { VERNON_EXPECT(open_.empty(), "a view closes every container it opens"); }

bool Ui::showing() const {
    return host_.framed() && std::all_of(open_.begin(), open_.end(), [](const Open &open) { return open.shown; });
}

Ui::Scope Ui::open(Close close, bool shown) {
    open_.push_back(Open{close, shown});
    return Scope(this, shown);
}

void Ui::close() {
    VERNON_EXPECT(!open_.empty(), "a scope closes the container it opened");
    const Close closing = open_.back().close;
    open_.pop_back();
    switch (closing) {
    case Close::Nothing:
        break;
    case Close::Window:
        ImGui::End();
        break;
    case Close::Panel:
        ImGui::EndChild();
        break;
    case Close::Tree:
        ImGui::TreePop();
        break;
    case Close::MenuBar:
        ImGui::EndMenuBar();
        break;
    case Close::Menu:
        ImGui::EndMenu();
        break;
    }
}

void Ui::queue(Message message) { host_.queued_.push_back(Host::Queued{&world_, std::move(message)}); }

Ui::Scope Ui::window(std::string_view title, const WindowOptions &options) {
    if (!showing()) {
        return open(Close::Nothing, false);
    }
    if (!options.tab_bar) {
        ImGuiWindowClass window_class;
        window_class.DockNodeFlagsOverrideSet = ImGuiDockNodeFlags_NoTabBar;
        ImGui::SetNextWindowClass(&window_class);
    }
    if (options.dock && host_.dock_space_) {
        ImGui::SetNextWindowDockID(*host_.dock_space_, ImGuiCond_FirstUseEver);
    }
    ImGuiWindowFlags flags = ImGuiWindowFlags_None;
    flags |= options.title_bar ? ImGuiWindowFlags_None : ImGuiWindowFlags_NoTitleBar;
    flags |= options.scrollbar ? ImGuiWindowFlags_None : ImGuiWindowFlags_NoScrollbar;
    flags |= options.menu_bar ? ImGuiWindowFlags_MenuBar : ImGuiWindowFlags_None;
    // End closes a window whether Begin shows it or not.
    const bool shown = ImGui::Begin(std::string(title).c_str(), nullptr, flags);
    return open(Close::Window, shown);
}

Ui::Scope Ui::panel(std::string_view key) {
    if (!showing()) {
        return open(Close::Nothing, false);
    }
    const bool shown = ImGui::BeginChild(std::string(key).c_str(), ImVec2(0, 0), ImGuiChildFlags_Borders);
    return open(Close::Panel, shown);
}

Ui::Scope Ui::tree(std::string_view key, std::string_view label, const TreeOptions &options) {
    if (!showing()) {
        return open(Close::Nothing, false);
    }
    ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow;
    flags |= options.open ? ImGuiTreeNodeFlags_DefaultOpen : ImGuiTreeNodeFlags_None;
    flags |= options.framed ? ImGuiTreeNodeFlags_Framed : ImGuiTreeNodeFlags_None;
    flags |= options.leaf ? ImGuiTreeNodeFlags_Leaf : ImGuiTreeNodeFlags_None;
    flags |= options.selected ? ImGuiTreeNodeFlags_Selected : ImGuiTreeNodeFlags_None;
    const bool shown = ImGui::TreeNodeEx(keyed(label, key).c_str(), flags);
    if (options.clicked && ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen()) {
        queue(*options.clicked);
    }
    // TreePop closes only a tree that shows.
    return open(shown ? Close::Tree : Close::Nothing, shown);
}

Ui::Scope Ui::menuBar() {
    if (!showing()) {
        return open(Close::Nothing, false);
    }
    const bool shown = ImGui::BeginMenuBar();
    return open(shown ? Close::MenuBar : Close::Nothing, shown);
}

Ui::Scope Ui::menu(std::string_view label) {
    if (!showing()) {
        return open(Close::Nothing, false);
    }
    const bool shown = ImGui::BeginMenu(std::string(label).c_str());
    return open(shown ? Close::Menu : Close::Nothing, shown);
}

void Ui::menuItem(std::string_view label, std::string_view shortcut, Option<Message> chosen) {
    if (!showing()) {
        return;
    }
    if (ImGui::MenuItem(std::string(label).c_str(), std::string(shortcut).c_str(), false, chosen.has_value()) &&
        chosen) {
        queue(std::move(*chosen));
    }
}

void Ui::text(std::string_view content) {
    if (showing()) {
        ImGui::TextUnformatted(content.data(), content.data() + content.size());
    }
}

void Ui::button(std::string_view key, std::string_view label, Message clicked) {
    if (showing() && ImGui::Button(keyed(label, key).c_str())) {
        queue(std::move(clicked));
    }
}

void Ui::inputFloat3(std::string_view key, std::string_view label, const Eigen::Vector3f &value,
                     const std::function<Message(const Eigen::Vector3f &)> &edited) {
    if (!showing()) {
        return;
    }
    Eigen::Vector3f editing = value;
    if (ImGui::InputFloat3(keyed(label, key).c_str(), editing.data())) {
        queue(edited(editing));
    }
}

void Ui::inputText(std::string_view key, std::string_view label, const std::string &value,
                   const std::function<Message(const std::string &)> &edited) {
    if (!showing()) {
        return;
    }
    std::string editing = value;
    // ImGui writes into the buffer up to its capacity and asks through the callback to grow it.
    const auto resize = [](ImGuiInputTextCallbackData *data) {
        if (data->EventFlag == ImGuiInputTextFlags_CallbackResize) {
            auto *text = static_cast<std::string *>(data->UserData);
            text->resize(static_cast<usize>(data->BufTextLen));
            data->Buf = text->data();
        }
        return 0;
    };
    if (ImGui::InputText(keyed(label, key).c_str(), editing.data(), editing.capacity() + 1,
                         ImGuiInputTextFlags_CallbackResize, resize, &editing)) {
        queue(edited(editing));
    }
}

Option<geometry::AxisAlignedBound2f> Ui::viewport(std::string_view key, const render::Texture2D &image,
                                                  const ViewportOptions &options) {
    if (!showing()) {
        return none;
    }
    const ImGuiIO &io = ImGui::GetIO();
    const Eigen::Vector2f origin = vector2(ImGui::GetCursorScreenPos());
    const Eigen::Vector2f size = vector2(ImGui::GetContentRegionAvail()).cwiseMax(1.0F);
    const geometry::AxisAlignedBound2f rect(origin, origin + size);
    if (image.valid()) {
        ImGui::GetWindowDrawList()->AddImage(uiTexture(image), imVec2(origin), imVec2(origin + size));
    }
    if (!options.overlay.empty()) {
        ImGui::GetWindowDrawList()->AddText(imVec2(origin + Eigen::Vector2f(size.x() * 0.9F, size.y() * 0.02F)),
                                            IM_COL32_WHITE, options.overlay.c_str());
    }
    // Dummy has no ID, so it is never hovered or active: an ImGui item there would keep a gizmo from activating.
    ImGui::Dummy(imVec2(size));

    const std::string name(key);
    constexpr usize buttons = 3;
    const bool hovered = ImGui::IsWindowHovered() && rect.inBound(vector2(io.MousePos), 0.0F);
    const bool any_clicked =
        std::any_of(io.MouseClicked, io.MouseClicked + buttons, [](bool clicked) { return clicked; });
    const bool any_down = std::any_of(io.MouseDown, io.MouseDown + buttons, [](bool down) { return down; });
    bool &held = host_.viewports_held_[name];
    // The frame a hold ends still points, so that the release reaches the view's world.
    const bool was_held = held;
    held = !options.pointer_taken && any_down && (held || (hovered && any_clicked));
    const bool pointing = !options.pointer_taken && (hovered || held || was_held);
    const bool focused = ImGui::IsWindowFocused();

    const auto last = host_.viewport_sizes_.find(name);
    const bool resized = last == host_.viewport_sizes_.end() || last->second != size;
    host_.viewport_sizes_[name] = size;
    if (!(pointing || focused || resized)) {
        return rect;
    }
    ViewportInput input;
    input.key = name;
    input.size = size;
    input.scale = vector2(io.DisplayFramebufferScale);
    input.pointer = vector2(io.MousePos) - origin;
    input.pointer_delta = vector2(io.MouseDelta);
    input.modifiers = modifiers(io);
    if (pointing) {
        for (usize button = 0; button < buttons; ++button) {
            input.buttons_down[button] = io.MouseDown[button];
            input.buttons_pressed[button] = hovered && io.MouseClicked[button];
            input.buttons_released[button] = io.MouseReleased[button];
        }
        input.wheel = Eigen::Vector2f(io.MouseWheelH, io.MouseWheel);
    }
    if (focused) {
        // The named keys up to the mouse's are the keyboard's and the gamepad's.
        for (int key_code = ImGuiKey_NamedKey_BEGIN; key_code < ImGuiKey_MouseLeft; ++key_code) {
            const auto imgui_key = static_cast<ImGuiKey>(key_code);
            const auto key_value = static_cast<Key>(key_code);
            if (ImGui::IsKeyDown(imgui_key)) {
                input.keys_down.push_back(key_value);
            }
            if (ImGui::IsKeyPressed(imgui_key, false)) {
                input.keys_pressed.push_back(key_value);
            }
            if (ImGui::IsKeyReleased(imgui_key)) {
                input.keys_released.push_back(key_value);
            }
        }
    }
    queue(Message(std::move(input)));
    return rect;
}

void Ui::image(const std::string &asset, const Eigen::Vector2f &min, const Eigen::Vector2f &max) {
    if (!showing()) {
        return;
    }
    const Eigen::Vector2f origin = vector2(ImGui::GetCursorScreenPos());
    const Eigen::Vector2f size = vector2(ImGui::GetContentRegionAvail());
    ImGui::GetWindowDrawList()->AddImage(uiTexture(host_.image(asset)), imVec2(origin + min.cwiseProduct(size)),
                                         imVec2(origin + max.cwiseProduct(size)));
}

void Ui::fill(const Eigen::Vector4f &color) {
    if (!showing()) {
        return;
    }
    const Eigen::Vector2f origin = vector2(ImGui::GetCursorScreenPos());
    const Eigen::Vector2f size = vector2(ImGui::GetContentRegionAvail());
    ImGui::GetWindowDrawList()->AddRectFilled(
        imVec2(origin), imVec2(origin + size),
        ImGui::ColorConvertFloat4ToU32(ImVec4(color.x(), color.y(), color.z(), color.w())));
}

void Ui::sameLine() {
    if (showing()) {
        ImGui::SameLine();
    }
}

void Ui::fileBrowser(std::string_view key, const std::filesystem::path &root, const std::vector<std::string> &suffixes,
                     const std::function<Message(const std::filesystem::path &)> &chosen) {
    if (!showing()) {
        return;
    }
    std::filesystem::path &directory = host_.directories_.try_emplace(std::string(key), root).first->second;
    std::vector<std::filesystem::directory_entry> directories;
    std::vector<std::filesystem::path> files;
    std::error_code error;
    for (std::filesystem::directory_iterator entry(directory, error), end; !error && entry != end;
         entry.increment(error)) {
        if (entry->is_directory(error)) {
            directories.push_back(*entry);
        } else if (const std::string name = entry->path().filename().string();
                   std::any_of(suffixes.begin(), suffixes.end(), [&](const std::string &suffix) {
                       return name.size() > suffix.size() &&
                              name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
                   })) {
            files.push_back(entry->path());
        }
    }
    std::sort(directories.begin(), directories.end());
    std::sort(files.begin(), files.end());

    ImGui::PushID(std::string(key).c_str());
    std::filesystem::path next = directory;
    if (ImGui::Button("..")) {
        next = directory.parent_path();
    }
    for (const std::filesystem::directory_entry &entry : directories) {
        if (ImGui::Button((entry.path().filename().string() + "/").c_str())) {
            next = entry.path();
        }
    }
    for (const std::filesystem::path &file : files) {
        if (ImGui::Button(file.filename().string().c_str())) {
            queue(chosen(file));
        }
    }
    ImGui::PopID();
    directory = std::move(next);
}

void Ui::post(Message message) {
    if (showing()) {
        queue(std::move(message));
    }
}

} // namespace vernon::ui
