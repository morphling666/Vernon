#ifndef VERNON_ARCH_UI_SYSTEM_UI_H
#define VERNON_ARCH_UI_SYSTEM_UI_H

#include "arch/ui_system/device_input.h"
#include "geometry/common/bound.hpp"
#include "render/texture/texture.h"
#include "world/world.h"

#include <Eigen/Geometry>

#include <array>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace vernon::ui {

/// What a viewport element took in one frame, published into its view's world each frame the element is hovered, held
/// or in the focused window, and each frame its size changes.
struct ViewportInput {
    /// The element's key.
    std::string key;
    /// The element's size, and the pointer's position from its top-left corner, in the units of positions; `scale`
    /// gives pixels per unit.
    Eigen::Vector2f size{Eigen::Vector2f::Zero()};
    Eigen::Vector2f scale{Eigen::Vector2f::Ones()};
    Eigen::Vector2f pointer{Eigen::Vector2f::Zero()};
    Eigen::Vector2f pointer_delta{Eigen::Vector2f::Zero()};
    /// Per mouse button, left, right and middle; buttons are only reported while the element is hovered or held.
    std::array<bool, 3> buttons_down{};
    std::array<bool, 3> buttons_pressed{};
    std::array<bool, 3> buttons_released{};
    KeyboardModifier modifiers{NoModifier};
    Eigen::Vector2f wheel{Eigen::Vector2f::Zero()};
    /// Keys are only reported while the element's window is focused.
    std::vector<Key> keys_down;
    std::vector<Key> keys_pressed;
    std::vector<Key> keys_released;

    /// The size in pixels, at least one each way.
    std::array<u32, 2> extent() const;
    bool down(MouseButton button) const;
    bool pressed(MouseButton button) const;
    bool released(MouseButton button) const;
    bool keyDown(Key key) const;
    bool keyPressed(Key key) const;
    bool keyReleased(Key key) const;
};

/// An event an element publishes into its view's world when the user acts on it: a value, not a callback.
class Message {
public:
    template <typename T, typename = std::enable_if_t<!std::is_same_v<std::decay_t<T>, Message>>>
    // NOLINTNEXTLINE(google-explicit-constructor): an element takes the event it means as its message.
    Message(T event) : publish_([event = std::move(event)](world::World &world) { world.publish(event); }) {}

    /// A message publishing as `publish` does, for a binding whose events the world keeps by name.
    static Message publishing(std::function<void(world::World &)> publish) { return Message(std::move(publish), 0); }

    void publish(world::World &world) const { publish_(world); }

private:
    Message(std::function<void(world::World &)> publish, int) : publish_(std::move(publish)) {}

    std::function<void(world::World &)> publish_;
};

struct WindowOptions {
    bool title_bar{true};
    /// A docked window shows the tab bar of its dock node.
    bool tab_bar{true};
    bool scrollbar{true};
    bool menu_bar{false};
    /// Docks the window into the GUI's dock space the first time it shows, unless a saved layout places it.
    bool dock{false};
};

struct ViewportOptions {
    /// Drawn over the viewport's top-right corner.
    std::string overlay;
    /// Set while an element drawn over the viewport, such as a gizmo, takes the pointer: the viewport then reports no
    /// button and no wheel, and is not held by a press.
    bool pointer_taken{false};
};

struct TreeOptions {
    bool open{true};
    bool framed{false};
    /// A leaf has no arrow and never opens.
    bool leaf{false};
    bool selected{false};
    /// Published when the label is clicked, not the arrow.
    Option<Message> clicked;
};

/// What the GUI keeps for its views across frames: the frame they draw into, the messages their elements queued, and
/// the state of elements ImGui does not keep, by key. Views of one host run on its thread one at a time.
class Host {
public:
    /// Opens a frame of the current ImGui context, between `ImGui::NewFrame` and `ImGui::Render`; `dock_space` is the
    /// node windows asking to dock go into.
    void beginFrame(Option<u32> dock_space, f64 fps);
    /// Whether a frame is open; while none is, builders draw nothing and queue nothing.
    bool framed() const { return framed_; }
    /// Closes the frame and publishes the queued messages into their worlds, in the order queued. Runs between
    /// schedule runs, so publishing is not a system's.
    void endFrame();

private:
    friend class Ui;

    struct Queued {
        world::World *world;
        Message message;
    };

    const render::Texture2D &image(const std::string &asset);

    std::vector<Queued> queued_;
    std::unordered_map<std::string, Eigen::Vector2f> viewport_sizes_;
    std::unordered_map<std::string, bool> viewports_held_;
    std::unordered_map<std::string, render::Texture2D> images_;
    std::unordered_map<std::string, std::filesystem::path> directories_;
    Option<u32> dock_space_;
    f64 fps_{0};
    bool framed_{false};
};

/// Builds a view's elements into the host's frame, queuing their messages for the view's world. Containers return a
/// scope that closes them; inside a hidden container (a collapsed tree, a window docked out of sight) the builder
/// draws and queues nothing, so a view need not test what shows to stay correct.
class Ui {
public:
    /// Closes its container when destroyed; tests whether the container's contents show.
    class [[nodiscard]] Scope {
    public:
        Scope(const Scope &) = delete;
        Scope &operator=(const Scope &) = delete;
        Scope(Scope &&other) noexcept : ui_(other.ui_), shown_(other.shown_) { other.ui_ = nullptr; }
        Scope &operator=(Scope &&) = delete;
        ~Scope();

        explicit operator bool() const { return shown_; }

    private:
        friend class Ui;
        Scope(Ui *ui, bool shown) : ui_(ui), shown_(shown) {}

        Ui *ui_;
        bool shown_;
    };

    Ui(Host &host, world::World &world);
    Ui(const Ui &) = delete;
    Ui &operator=(const Ui &) = delete;
    ~Ui();

    /// A window keyed by its title.
    Scope window(std::string_view title, const WindowOptions &options = {});
    /// A bordered region of its parent.
    Scope panel(std::string_view key);
    Scope tree(std::string_view key, std::string_view label, const TreeOptions &options = {});
    /// The menu bar of a window with `menu_bar`.
    Scope menuBar();
    Scope menu(std::string_view label);

    void menuItem(std::string_view label, std::string_view shortcut, Option<Message> chosen);
    void text(std::string_view content);
    void button(std::string_view key, std::string_view label, Message clicked);
    /// Three numbers the user edits; `edited` makes the message from the edited value.
    void inputFloat3(std::string_view key, std::string_view label, const Eigen::Vector3f &value,
                     const std::function<Message(const Eigen::Vector3f &)> &edited);
    /// A line of text the user edits; `edited` makes the message from the text after each change.
    void inputText(std::string_view key, std::string_view label, const std::string &value,
                   const std::function<Message(const std::string &)> &edited);
    /// `image`, filling the rest of its window, whose input goes to the view's world as `ViewportInput`s keyed by
    /// `key`; an invalid image shows nothing but still takes input. A press on it holds it until every button is up.
    /// Returns the screen rectangle it fills; none while hidden. It is no ImGui item, so elements drawn over it with
    /// ImGui directly, such as a gizmo, take the pointer as over an empty window.
    Option<geometry::AxisAlignedBound2f> viewport(std::string_view key, const render::Texture2D &image,
                                                  const ViewportOptions &options = {});
    /// The image asset `asset` over the fractions `min` to `max` of the window's content region.
    void image(const std::string &asset, const Eigen::Vector2f &min, const Eigen::Vector2f &max);
    /// Fills the window's content region with `color`, red, green, blue and alpha in [0, 1].
    void fill(const Eigen::Vector4f &color);
    /// Puts the next element on the line of the last one.
    void sameLine();
    /// Buttons for the parent and subdirectories of a directory the user walks, starting at `root`, and for its files
    /// whose names end in one of `suffixes` (as ".obj" or ".scene.json"); `chosen` makes the message from a clicked
    /// file's path. The host keeps the directory shown by `key`.
    void fileBrowser(std::string_view key, const std::filesystem::path &root, const std::vector<std::string> &suffixes,
                     const std::function<Message(const std::filesystem::path &)> &chosen);

    /// Queues the message of an element drawn with ImGui directly, such as a gizmo; nothing while hidden.
    void post(Message message);

    /// The GUI's frames per second.
    f64 fps() const { return host_.fps_; }

private:
    enum class Close : u8 { Nothing, Window, Panel, Tree, MenuBar, Menu };
    struct Open {
        Close close;
        bool shown;
    };

    /// Whether elements built now show: a frame is open and every enclosing container shows.
    bool showing() const;
    Scope open(Close close, bool shown);
    void close();
    void queue(Message message);

    Host &host_;
    world::World &world_;
    std::vector<Open> open_;
};

} // namespace vernon::ui

#endif
