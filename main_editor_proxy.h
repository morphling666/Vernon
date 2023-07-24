#ifndef OPERATION_PROXY_H
#define OPERATION_PROXY_H

#include "Scene.h"
#include "utils/memento.h"
#include <functional>
#include <thread>
#include <unordered_map>

class MainEditorViewer;
class PrimitiveHierarchy;

namespace Vernon {

enum MainEditorState : int {
    // NormalEditMode,
    StrokeEditMode,
    ObjectEditMode,
    VertexEditMode,
    EdgeEditMode,
    FaceEditMode,
    ObjectTransformMode,
    VertexTransformMode,
    EdgeTransformMode,
    FaceTransformMode,
    MultiCutMode,
};

enum MainEditorAction { SelectVertex, SelectEdge, SelectFace, SelectStroke };

enum DeviceAction : uint32_t { MousePress, MouseMove, MouseRelease, KeyPress, KeyRelease, WheelMove, ActionTrigger };

struct EnumClassHash {
    template <typename T> std::size_t operator()(T t) const { return static_cast<std::size_t>(t); }
};

struct InputEvent {
    uint64_t encoding;
};

struct VernonMouseEvent : public InputEvent {
    VernonMouseEvent(Qt::KeyboardModifiers modifiers_, Qt::MouseButtons buttons_, DeviceAction action_)
        : modifiers(modifiers_), buttons(buttons_), action(action_) {
        encoding = (static_cast<uint64_t>(modifiers) << 32) | static_cast<uint64_t>(action) << 32 | buttons_;
    }
    Qt::KeyboardModifiers modifiers;
    Qt::MouseButtons buttons;
    DeviceAction action;
};

struct VernonKeyboardEvent : public InputEvent {
    VernonKeyboardEvent(Qt::KeyboardModifiers modifiers_, int key_, DeviceAction action_)
        : modifiers(modifiers_), key(key_), action(action_) {
        encoding = (static_cast<uint64_t>(modifiers) << 32) | static_cast<uint64_t>(action_) << 32 | key;
    }
    Qt::KeyboardModifiers modifiers;
    int key;
    DeviceAction action;
};

struct VernonWheelEvent : public InputEvent {
    VernonWheelEvent() { encoding = static_cast<uint64_t>(WheelMove) << 32; }
};

struct VernonCommandEvent : public InputEvent {
    VernonCommandEvent(uint32_t cmd_offset) : cmd_id(cmd_offset) {
        encoding = static_cast<uint64_t>(ActionTrigger + cmd_offset) << 32;
    }
    uint32_t cmd_id;
};

template <typename... Args> struct Transition {
    Transition() {}
    void insertTransition(const InputEvent &event, MainEditorState next_state, std::function<bool(Args...)> guard) {
        transition_action[event.encoding] = guard;
        transition_state[event.encoding] = next_state;
    }
    std::unordered_map<uint64_t, std::function<bool(Args...)>> transition_action;
    std::unordered_map<uint64_t, MainEditorState> transition_state;
};

template <typename... Args> class MainEditorFSM {
    using TransitionTable = std::unordered_map<MainEditorState, Transition<Args...>, EnumClassHash>;

public:
    static MainEditorFSM &instance() {
        static MainEditorFSM fsm;
        return fsm;
    }
    void transition(MainEditorState current_state, const InputEvent &event, MainEditorState next_state,
                    std::function<bool(Args...)> guard) {
        transition_table[current_state].insertTransition(event, next_state, guard);
    }
    MainEditorState step(MainEditorState fsm_state, const InputEvent &event, Args... args) {
        if (transition_table[fsm_state].transition_action.find(event.encoding) ==
            transition_table[fsm_state].transition_action.end()) {
            return fsm_state;
        }
        if (transition_table[fsm_state].transition_action[event.encoding](args...))
            return transition_table[fsm_state].transition_state[event.encoding];
        else
            return fsm_state;
    }

private:
    MainEditorFSM() {}
    TransitionTable transition_table;
};

class MainEditorProxy {
public:
    MainEditorProxy();
    void initScene();
    void bindWindw(const std::string &name, MainEditorViewer *window_);
    void setPropertyWidget(QWidget *widget);
    void setHierarchyWidget(PrimitiveHierarchy *widget);
    template <typename ReflType> void updatePropertyWidget(ReflType &&obj) {
        QLayout *tmp_layout = property_widget->layout();
        if (tmp_layout) {
            std::cout << "delete layout" << std::endl;
            QLayoutItem *child;
            while ((child = tmp_layout->takeAt(0))) {
                if (child->widget()) {
                    child->widget()->setParent(nullptr);
                }
                tmp_layout->removeItem(child);
                delete child;
            }
            tmp_layout->update();
            delete tmp_layout;
        }

        QGridLayout *layout = new QGridLayout;
        layout->setSpacing(10);
        layout->setContentsMargins(10, 10, 10, 10);
        int row = 0;
        std::forward<ReflType>(obj).createWidget(property_widget, layout, row);
        layout->setRowStretch(row, 1);
        // layout->setColumnStretch(5, 1);
        property_widget->setLayout(layout);
    }
    void render();
    void resize(int w, int h);
    void switchEditMode(MainEditorState mode);
    inline std::unordered_map<int, std::shared_ptr<Object>> &getObjects() { return scene->getObjects(); }
    int checkObjectHit(const VernonVector2 &screen_pos);
    std::pair<int, int> checkVertexHit(const VernonVector2 &screen_pos);
    std::pair<int, uint64_t> checkEdgeHit(const VernonVector2 &screen_pos);
    std::pair<int, int> checkFaceHit(const VernonVector2 &screen_pos);
    void checkCoordinatorHit(const VernonVector2 &screen_pos);
    void updateObject(const VernonMatrix4 &trans);
    void updateVertex(const VernonMatrix4 &trans);
    void updateEdge(const VernonMatrix4 &trans);
    void updateFace(const VernonMatrix4 &trans);

    void loadObject(const std::string &filename);
    void saveObject(const std::string &filename);
    void createBasicObject(BasicObjectType type);
    void setRenderMode(int mode);
    void setEditMode(MainEditorState state);
    void reconstructObject(const std::string &filename);
    void loadGLTF(const std::string &filename);
    void importImagePlane(const std::string &filename);
    void setRenderOption(bool enable_GI);
    void smooth(int level, bool is_global_smooth = false);
    void startMultiCut();
    void startMeshCut();
    void mirror();
    void applyMaterial();
    void resetMaterial();
    void applyPhysicalTrait();
    void resetPhysicalTrait();
    void subdivision(int level);
    void activeStroke(StrokeType type);
    void rollBack();
    template <typename... Args> void step(const InputEvent &event, Args... args) {
        cur_state = MainEditorFSM<Args...>::instance().step(cur_state, event, args...);
    }
    template <typename... Args, typename T>
    MainEditorProxy &transition(MainEditorState current_state, const InputEvent &event, MainEditorState next_state,
                                T &&guard) {
        MainEditorFSM<Args...>::instance().transition(current_state, event, next_state, std::forward<T>(guard));
        return *this;
    }
    ~MainEditorProxy();

private:
    bool rayIntersection(const Ray3f &ray);
    VernonVector3 screenSpaceToGlobal(const VernonVector3 &screen_pos);
    VernonVector2 globalSpaceToScreen(const VernonVector3 &position);
    bool tryToSelectObject(const VernonVector2 &screen_pos, bool increment = false);
    bool tryToSelectVertex(const VernonVector2 &screen_pos, bool increment = false);
    bool tryToSelectEdge(const VernonVector2 &screen_pos, bool increment = false);
    bool tryToSelectFace(const VernonVector2 &screen_pos, bool increment = false);

    bool packSelectedObject();
    bool unpackSelectedObject();
    bool deleteSelectedObject();
    bool deleteSelectedVertex();
    bool deleteSelectedEdge();
    bool deleteSelectedFace();

    bool processMultiCut(const VernonVector2 &screen_pos);

    bool setupObjectCoordinate(CoordinateMode mode);
    bool setupVertexCoordinate(CoordinateMode mode);
    bool setupEdgeCoordinate(CoordinateMode mode);
    bool setupFaceCoordinate(CoordinateMode mode);
    bool coordinateHighlight(const VernonVector2 &screen_pos);
    bool switchToOrthoCamera(Direction dir);
    bool switchToPerspCamera();
    bool cameraPositionMove(Direction dir);
    bool cameraRotateOrMove(const VernonVector2 &screen_pos);
    bool cameraFocusMove(const VernonVector2 &screen_pos);
    bool cameraViewScale(const VernonVector2 &delta);
    bool highlightHitVertex(const VernonVector2 &screen_pos);
    bool highlightHitEdge(const VernonVector2 &screen_pos);
    bool highlightHitFace(const VernonVector2 &screen_pos);
    bool highlightHitPrimitive(const VernonVector2 &screen_pos);
    bool checkSelectedFaceRegion(const VernonVector2 &start_pos, const VernonVector2 &end_pos);
    bool checkSelectedEdgeRegion(const VernonVector2 &start_pos, const VernonVector2 &end_pos);
    bool checkSelectedVertexRegion(const VernonVector2 &start_pos, const VernonVector2 &end_pos);
    void updateSceneHierarchy();
    int width();
    int height();

    MainEditorViewer *window;
    QWidget *property_widget;
    PrimitiveHierarchy *hierarchy_widget;

    std::unordered_map<std::string, MainEditorViewer *> bind_windows;
    bool is_inited;

    VernonVector2 prev_cursor_pos;
    VernonVector2 cur_cursor_pos;

    CareTaker memo;

    MainEditorState cur_state;
    std::unique_ptr<Scene> scene;
    std::unique_ptr<CoordinateComponentor> coordinator;
    std::unique_ptr<PrimitiveGroup<Primitive>> tmp_primitive_group;

    std::unique_ptr<Stroke> active_stroke;

    std::unordered_set<int> selected_obj_group;
    std::unordered_map<int, std::unordered_set<int>> selected_face_group;
    std::unordered_map<int, std::unordered_set<uint64_t>> selected_edge_group;
    std::unordered_map<int, std::unordered_set<int>> selected_vertex_group;

    std::unordered_set<int> highlight_obj_group;
    std::unordered_map<int, std::unordered_set<int>> highlight_face_group;
    std::unordered_map<int, std::unordered_set<uint64_t>> highlight_edge_group;
    std::unordered_map<int, std::unordered_set<int>> highlight_vertex_group;

    std::vector<std::pair<int, int>> multcut_path_vertex_info;
};

} // namespace Vernon

#endif
