#include "arch/ui_system/view.h"

#include "imgui.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <vector>

namespace vernon::ui {
namespace {

struct Clicked {
    int button;
};

constexpr float window_size = 200.0F;

/// A view of one window holding a button that publishes `Clicked{tag}`, recording where the button is.
class Buttons : public View<Buttons, world::Reads<>> {
public:
    Buttons(world::World &world, Host &host, int tag) : View(world, host), tag_(tag) {}

    Result<Unit, std::string> view(const Context &, Ui &ui) {
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(window_size, window_size));
        if (auto window = ui.window("Buttons")) {
            ui.button("press", "Press", Clicked{tag_});
            button_ = ImGui::GetItemRectMin();
        }
        return Ok(unit);
    }

    ImVec2 button() const { return ImVec2(button_.x + 4.0F, button_.y + 4.0F); }

private:
    int tag_;
    ImVec2 button_;
};

/// A headless ImGui context and a host, framed by `frame`.
class UiTest : public testing::Test {
protected:
    void SetUp() override {
        previous_ = ImGui::GetCurrentContext();
        context_ = ImGui::CreateContext();
        ImGui::SetCurrentContext(context_);
        ImGuiIO &io = ImGui::GetIO();
        io.DisplaySize = ImVec2(400.0F, 400.0F);
        io.DeltaTime = 1.0F / 60.0F;
        io.IniFilename = nullptr;
        io.ConfigInputTrickleEventQueue = false;
        io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    }

    void TearDown() override {
        ImGui::DestroyContext(context_);
        ImGui::SetCurrentContext(previous_);
    }

    /// One frame with the mouse at `mouse` and the left button `down`, building with `build` between the host's
    /// frame's opening and its closing; `during` runs before the frame closes.
    template <typename F, typename G = void (*)()>
    void frame(const ImVec2 &mouse, bool down, F build, G during = [] {}) {
        ImGuiIO &io = ImGui::GetIO();
        io.AddMousePosEvent(mouse.x, mouse.y);
        io.AddMouseButtonEvent(ImGuiMouseButton_Left, down);
        ImGui::NewFrame();
        host_.beginFrame(none, 60.0);
        build();
        during();
        ImGui::Render();
        host_.endFrame();
    }

    template <typename T> std::vector<T> read(world::World &world, world::EventCursor<T> &cursor) {
        std::vector<T> read;
        world.events(cursor, [&](const T &event) { read.push_back(event); });
        return read;
    }

    ImGuiContext *previous_{nullptr};
    ImGuiContext *context_{nullptr};
    Host host_;
};

TEST_F(UiTest, AClickedButtonPublishesItsMessageIntoItsViewsWorldAfterTheFrame) {
    world::World first;
    world::World second;
    world::Schedule schedule;
    auto &clicked = schedule.add<Buttons>(first, host_, 1).unwrap().get();
    world::EventCursor<Clicked> first_clicks = first.eventCursor<Clicked>();
    world::EventCursor<Clicked> second_clicks = second.eventCursor<Clicked>();
    const auto run = [&] { schedule.run(Duration{1.0 / 60.0}).expect("the view builds"); };

    frame(ImVec2(-1.0F, -1.0F), false, run);
    frame(clicked.button(), false, run);
    frame(clicked.button(), true, run);
    // ImGui reports the click on the release, and the host publishes it only once the frame closes.
    frame(clicked.button(), false, run, [&] { EXPECT_TRUE(read(first, first_clicks).empty()); });

    const std::vector<Clicked> clicks = read(first, first_clicks);
    ASSERT_EQ(clicks.size(), 1U);
    EXPECT_EQ(clicks.front().button, 1);
    EXPECT_TRUE(read(second, second_clicks).empty());
    frame(clicked.button(), false, run);
    EXPECT_TRUE(read(first, first_clicks).empty());
}

TEST_F(UiTest, AViewportReportsItsSizeOnceAndThePointerFromItsCornerWhileHovered) {
    world::World world;
    world::EventCursor<ViewportInput> inputs = world.eventCursor<ViewportInput>();
    Option<geometry::AxisAlignedBound2f> shown;
    const auto build = [&] {
        Ui ui(host_, world);
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(window_size, window_size));
        // Focusing nothing leaves the viewport reporting its size and its hover only.
        ImGui::SetNextWindowFocus();
        {
            const Ui::Scope other = ui.window("Other");
        }
        ImGui::SetNextWindowPos(ImVec2(window_size, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(window_size, window_size));
        if (auto window = ui.window("Viewport")) {
            shown = ui.viewport("scene", render::Texture2D{});
        }
    };

    frame(ImVec2(-1.0F, -1.0F), false, build);
    ASSERT_TRUE(shown);
    const std::vector<ViewportInput> first = read(world, inputs);
    ASSERT_EQ(first.size(), 1U);
    EXPECT_EQ(first.front().key, "scene");
    EXPECT_TRUE(first.front().size.isApprox(shown->sizes()));
    EXPECT_FALSE(first.front().pressed(LeftButton));

    frame(ImVec2(-1.0F, -1.0F), false, build);
    EXPECT_TRUE(read(world, inputs).empty());

    const ImVec2 inside(shown->minVertex().x() + 10.0F, shown->minVertex().y() + 20.0F);
    frame(inside, false, build);
    frame(inside, true, build);
    const std::vector<ViewportInput> hovered = read(world, inputs);
    ASSERT_EQ(hovered.size(), 2U);
    EXPECT_TRUE(hovered.back().pointer.isApprox(Eigen::Vector2f(10.0F, 20.0F)));
    EXPECT_TRUE(hovered.back().pressed(LeftButton));
    EXPECT_TRUE(hovered.back().down(LeftButton));
    EXPECT_FALSE(hovered.front().down(LeftButton));
}

TEST_F(UiTest, APressHoldsAViewportThroughADragOutsideItUntilTheReleaseUnlessThePointerIsTaken) {
    world::World world;
    world::EventCursor<ViewportInput> inputs = world.eventCursor<ViewportInput>();
    ViewportOptions options;
    const auto build = [&] {
        Ui ui(host_, world);
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(window_size, window_size));
        if (auto window = ui.window("Viewport")) {
            EXPECT_TRUE(ui.viewport("scene", render::Texture2D{}, options));
        }
    };
    // The last input of a frame; the clicked window stays focused, so every frame has one.
    const auto step = [&](const ImVec2 &mouse, bool down) {
        frame(mouse, down, build);
        std::vector<ViewportInput> read_inputs = read(world, inputs);
        EXPECT_FALSE(read_inputs.empty());
        return read_inputs.empty() ? ViewportInput{} : read_inputs.back();
    };
    const ImVec2 inside(window_size / 2, window_size / 2);
    const ImVec2 outside(window_size * 1.5F, window_size * 1.5F);

    frame(inside, false, build);
    EXPECT_TRUE(step(inside, true).pressed(LeftButton));
    const ViewportInput dragged = step(outside, true);
    EXPECT_TRUE(dragged.down(LeftButton));
    EXPECT_TRUE(dragged.pointer_delta.isApprox(Eigen::Vector2f(window_size, window_size)));
    EXPECT_TRUE(step(outside, false).released(LeftButton));
    const ViewportInput after = step(outside, false);
    EXPECT_FALSE(after.down(LeftButton) || after.released(LeftButton));

    options.pointer_taken = true;
    step(inside, false);
    const ViewportInput taken = step(inside, true);
    EXPECT_FALSE(taken.pressed(LeftButton) || taken.down(LeftButton));
    EXPECT_FALSE(step(outside, true).down(LeftButton));
}

struct Chosen {
    std::string path;
};

TEST_F(UiTest, AFileBrowserWalksIntoAndOutOfDirectoriesAndPublishesTheChosenFile) {
    const std::filesystem::path root = std::filesystem::temp_directory_path() / "vernon_ui_file_browser";
    std::error_code error;
    std::filesystem::remove_all(root, error);
    ASSERT_TRUE(std::filesystem::create_directories(root / "sub", error)) << error.message();
    std::ofstream(root / "sub" / "model.obj") << "o model\n";
    std::ofstream(root / "notes.txt") << "not a model\n";
    std::ofstream(root / "sub" / "room.scene.json") << "{}\n";
    std::ofstream(root / "sub" / "a.json") << "{}\n";

    world::World world;
    world::EventCursor<Chosen> chosen = world.eventCursor<Chosen>();
    ImVec2 first_row;
    const auto build = [&] {
        Ui ui(host_, world);
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(window_size, window_size));
        if (auto window = ui.window("Files")) {
            first_row = ImGui::GetCursorScreenPos();
            ui.fileBrowser("files", root, {".obj", ".scene.json"},
                           [](const std::filesystem::path &path) { return Message(Chosen{path.string()}); });
        }
    };
    // The browser lists "..", then the directories, then the files it shows, a button per row.
    const auto click = [&](int row) {
        const ImVec2 at(first_row.x + 4.0F,
                        first_row.y + 4.0F + static_cast<f32>(row) * ImGui::GetFrameHeightWithSpacing());
        frame(at, false, build);
        frame(at, true, build);
        frame(at, false, build);
    };

    frame(ImVec2(-1.0F, -1.0F), false, build);
    click(1);
    EXPECT_TRUE(read(world, chosen).empty()) << "a directory is entered, not chosen";
    click(1);
    std::vector<Chosen> files = read(world, chosen);
    ASSERT_EQ(files.size(), 1U);
    EXPECT_EQ(std::filesystem::path(files.front().path), root / "sub" / "model.obj") << "a.json ends in no suffix";
    click(2);
    files = read(world, chosen);
    ASSERT_EQ(files.size(), 1U);
    EXPECT_EQ(std::filesystem::path(files.front().path), root / "sub" / "room.scene.json");

    click(0);
    click(1);
    EXPECT_TRUE(read(world, chosen).empty()) << "back at the root, the second row is the directory again";
    click(1);
    EXPECT_EQ(read(world, chosen).size(), 1U);
    std::filesystem::remove_all(root, error);
}

struct Typed {
    std::string text;
};

TEST_F(UiTest, ATextInputPublishesTheTextAfterEachChange) {
    world::World world;
    world::EventCursor<Typed> typed = world.eventCursor<Typed>();
    std::string text = "scenes/a";
    ImVec2 field;
    const auto build = [&] {
        Ui ui(host_, world);
        ImGui::SetNextWindowPos(ImVec2(0.0F, 0.0F));
        ImGui::SetNextWindowSize(ImVec2(window_size, window_size));
        if (auto window = ui.window("Text")) {
            ui.inputText("path", "Path", text, [](const std::string &edited) { return Message(Typed{edited}); });
            field = ImGui::GetItemRectMin();
        }
    };

    frame(ImVec2(-1.0F, -1.0F), false, build);
    const ImVec2 inside(field.x + 4.0F, field.y + 4.0F);
    frame(inside, false, build);
    frame(inside, true, build);
    frame(inside, false, build);
    EXPECT_TRUE(read(world, typed).empty()) << "focusing the field changes nothing";

    // Typed past the text's capacity, so the buffer grows.
    const std::string typed_tail = "/a_name_longer_than_any_small_string_buffer.scene.json";
    ImGui::GetIO().AddKeyEvent(ImGuiKey_End, true);
    frame(inside, false, build);
    ImGui::GetIO().AddKeyEvent(ImGuiKey_End, false);
    ImGui::GetIO().AddInputCharactersUTF8(typed_tail.c_str());
    frame(inside, false, build);
    std::vector<Typed> edits = read(world, typed);
    ASSERT_FALSE(edits.empty());
    EXPECT_EQ(edits.back().text, "scenes/a" + typed_tail);
}

TEST_F(UiTest, InsideAClosedTreeAndOutsideAFrameNothingIsBuilt) {
    world::World world;
    world::EventCursor<ViewportInput> inputs = world.eventCursor<ViewportInput>();
    // ImGui keeps a tree's open state by its key, so the open and the closed trees have their own.
    const auto build = [&](bool open) {
        return [&, open] {
            Ui ui(host_, world);
            const std::string key = open ? "open" : "closed";
            if (auto window = ui.window("Tree")) {
                const Ui::Scope tree = ui.tree(key, "Node", TreeOptions{open});
                EXPECT_EQ(static_cast<bool>(tree), open);
                EXPECT_EQ(ui.viewport(key, render::Texture2D{}).has_value(), open);
            }
        };
    };

    frame(ImVec2(-1.0F, -1.0F), false, build(false));
    EXPECT_TRUE(read(world, inputs).empty());
    frame(ImVec2(-1.0F, -1.0F), false, build(true));
    EXPECT_EQ(read(world, inputs).size(), 1U);

    Ui unframed(host_, world);
    auto window = unframed.window("Tree");
    EXPECT_FALSE(window);
    EXPECT_FALSE(unframed.viewport("unframed", render::Texture2D{}));
}

} // namespace
} // namespace vernon::ui
