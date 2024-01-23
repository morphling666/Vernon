#include "backends/OpenGL/opengl_impl.h"
#include "editor/main_editor_viewer.h"
#include "geometry/algorithm/GJK.h"
#include "geometry/algorithm/quick_hull.h"
#include "geometry/coordinate.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "logger/logger.h"
#include "physics_engine/simulator.h"
#include "render/render_pass.h"
#include "utils/gltf.h"
#include <QGridLayout>
#include <QPainter>

namespace Vernon {

MainEditorProxy::MainEditorProxy()
    : FiniteStateMachine<MainEditorState>(ObjectEditMode), is_inited(false), current_editor_mode(ModelingMode),
      memo(10) {
    World::createWorld("Vernon");
    scene.reset(new Scene());
    registerEditorModeConfig();
    transition<const Eigen::Vector2f &>(
        ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), ObjectEditMode,
        [this](const Eigen::Vector2f &screen_pos) -> bool { return tryToSelectObject(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return translateSelectObjectOnView(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return tryToSelectObject(screen_pos, true); })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_W, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return cameraPositionMove(FORWARD);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_S, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return cameraPositionMove(BACKWARD);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_A, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return cameraPositionMove(LEFT);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_D, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return cameraPositionMove(RIGHT);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_Q, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return cameraPositionMove(UP);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_E, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return cameraPositionMove(DOWN);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // translate object and display coordinator
                        return setupObjectCoordinate(MOVE_MODE);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // rotate object and display coordinator
                        return setupObjectCoordinate(ROTATE_MODE);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupObjectCoordinate(SCALE_MODE);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_1, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(FORWARD);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_2, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(RIGHT);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_3, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(UP);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_4, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(BACKWARD);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_5, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(LEFT);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_6, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(DOWN);
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_0, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToPerspCamera();
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_Y, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // robot sim
                        return robotSim();
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::ControlModifier, Qt::Key_G, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // pack object
                        return packSelectedObject();
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::ControlModifier, Qt::Key_U, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // unpack object
                        return unpackSelectedObject();
                    })
        .transition<const Eigen::Vector2f &>(VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                             VertexEditMode,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // highlight hit vertex
                                                 return highlightHitVertex(screen_pos);
                                             })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return tryToSelectVertex(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return tryToSelectVertex(screen_pos, true); })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // scale object and display coordinator
                std::cout << "vertex release" << std::endl;
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                return checkSelectedVertexRegion(prev_cursor_pos, cur_cursor_pos);
            })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseMove), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // move camera focus as game players view
                return cameraFocusMove(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            VertexEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseRelease), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                             EdgeEditMode,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // highlight hit vertex
                                                 return highlightHitEdge(screen_pos);
                                             })
        .transition<const Eigen::Vector2f &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                             EdgeEditMode,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 std::cout << "edge press" << std::endl;
                                                 return tryToSelectEdge(screen_pos);
                                             })
        .transition<const Eigen::Vector2f &>(
            EdgeEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), EdgeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return tryToSelectEdge(screen_pos, true); })
        .transition<const Eigen::Vector2f &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease),
                                             EdgeEditMode,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // scale object and display coordinator
                                                 std::cout << "edge release" << std::endl;
                                                 prev_cursor_pos = cur_cursor_pos;
                                                 cur_cursor_pos = screen_pos;
                                                 return checkSelectedEdgeRegion(prev_cursor_pos, cur_cursor_pos);
                                             })
        .transition<const Eigen::Vector2f &>(
            EdgeEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress), EdgeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            EdgeEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), EdgeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            EdgeEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MousePress), EdgeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            EdgeEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseMove), EdgeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // move camera focus as game players view
                return cameraFocusMove(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            EdgeEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseRelease), EdgeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // highlight hit vertex
                return highlightHitFace(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                std::cout << "face press" << std::endl;
                return tryToSelectFace(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return tryToSelectFace(screen_pos, true); })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // scale object and display coordinator
                std::cout << "face release" << std::endl;
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                return checkSelectedFaceRegion(prev_cursor_pos, cur_cursor_pos);
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MousePress), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseMove), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // move camera focus as game players view
                return cameraFocusMove(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            FaceEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseRelease), FaceEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MousePress), StrokeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                std::cout << "stroke mouse press=" << screen_pos << std::endl;
                Eigen::Vector2f pos;
                pos.x() = (screen_pos.x() - (width() >> 1)) / (width() >> 1);
                pos.y() = -(screen_pos.y() - (height() >> 1)) / (height() >> 1);
                active_stroke->strokeSampling(pos);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), StrokeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                std::cout << "stroke mouse move=" << screen_pos << std::endl;
                Eigen::Vector2f pos;
                pos.x() = (screen_pos.x() - (width() >> 1)) / (width() >> 1);
                pos.y() = -(screen_pos.y() - (height() >> 1)) / (height() >> 1);
                active_stroke->strokeSampling(pos);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), StrokeEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                std::cout << "stroke mouse release=" << screen_pos << std::endl;
                active_stroke->strokeTerminate();
                return true;
            })
        .transition(ObjectTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupObjectCoordinate(MOVE_MODE);
                    })
        .transition(ObjectTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupObjectCoordinate(ROTATE_MODE);
                    })
        .transition(ObjectTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupObjectCoordinate(SCALE_MODE);
                    })
        .transition<const Eigen::Vector2f &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // check whether hit coordinator
                cur_cursor_pos = screen_pos;
                checkCoordinatorHit(screen_pos);
                if (coordinator->active_component == COMPONENT_NONE)
                    return true;
                return false;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), ObjectTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateObject(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), ObjectTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateObject(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), ObjectTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                return coordinateHighlight(screen_pos);
            })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_Backspace, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return deleteSelectedVertex();
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // translate object and display coordinator
                        return setupVertexCoordinate(MOVE_MODE);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // rotate object and display coordinator
                        return setupVertexCoordinate(ROTATE_MODE);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupVertexCoordinate(SCALE_MODE);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_1, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(FORWARD);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_2, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(RIGHT);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_3, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(UP);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_4, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(BACKWARD);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_5, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(LEFT);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_6, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(DOWN);
                    })
        .transition(VertexEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_0, KeyPress), VertexEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToPerspCamera();
                    })
        .transition(VertexTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupVertexCoordinate(MOVE_MODE);
                    })
        .transition(VertexTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupVertexCoordinate(ROTATE_MODE);
                    })
        .transition(VertexTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupVertexCoordinate(SCALE_MODE);
                    })
        .transition<const Eigen::Vector2f &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // check whether hit coordinator
                cur_cursor_pos = screen_pos;
                checkCoordinatorHit(screen_pos);
                if (coordinator->active_component == COMPONENT_NONE)
                    return true;
                return false;
            })
        .transition<const Eigen::Vector2f &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), VertexTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateVertex(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), VertexTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateVertex(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), VertexTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // highlight hit component of coordinator
                return coordinateHighlight(screen_pos);
            })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_Backspace, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return deleteSelectedEdge();
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), EdgeTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupEdgeCoordinate(MOVE_MODE);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), EdgeTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupEdgeCoordinate(ROTATE_MODE);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), EdgeTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupEdgeCoordinate(SCALE_MODE);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_1, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(FORWARD);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_2, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(RIGHT);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_3, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(UP);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_4, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(BACKWARD);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_5, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(LEFT);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_6, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(DOWN);
                    })
        .transition(EdgeEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_0, KeyPress), EdgeEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToPerspCamera();
                    })
        .transition(EdgeTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), EdgeTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(MOVE_MODE);
                        return true;
                    })
        .transition(EdgeTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), EdgeTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(ROTATE_MODE);
                        return false;
                    })
        .transition(EdgeTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), EdgeTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(SCALE_MODE);
                        return false;
                    })
        .transition<const Eigen::Vector2f &>(EdgeTransformMode,
                                             VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), EdgeEditMode,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // check whether hit coordinator
                                                 cur_cursor_pos = screen_pos;
                                                 checkCoordinatorHit(screen_pos);
                                                 if (coordinator->active_component == COMPONENT_NONE)
                                                     return true;
                                                 return false;
                                             })
        .transition<const Eigen::Vector2f &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), EdgeTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateEdge(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), EdgeTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateEdge(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), EdgeTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                return coordinateHighlight(screen_pos);
            })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_Backspace, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        std::cout << "delete face" << std::endl;
                        return deleteSelectedFace();
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), FaceTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupFaceCoordinate(MOVE_MODE);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), FaceTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupFaceCoordinate(ROTATE_MODE);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), FaceTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return setupFaceCoordinate(SCALE_MODE);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_1, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(FORWARD);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_2, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(RIGHT);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_3, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(UP);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_4, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(BACKWARD);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_5, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(LEFT);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_6, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToOrthoCamera(DOWN);
                    })
        .transition(FaceEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_0, KeyPress), FaceEditMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        return switchToPerspCamera();
                    })
        .transition(FaceTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), FaceTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(MOVE_MODE);
                        return true;
                    })
        .transition(FaceTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), FaceTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(ROTATE_MODE);
                        return false;
                    })
        .transition(FaceTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), FaceTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(SCALE_MODE);
                        return false;
                    })
        .transition<const Eigen::Vector2f &>(FaceTransformMode,
                                             VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), FaceEditMode,
                                             [this](const Eigen::Vector2f &screen_pos) -> bool {
                                                 // check whether hit coordinator
                                                 cur_cursor_pos = screen_pos;
                                                 checkCoordinatorHit(screen_pos);
                                                 if (coordinator->active_component == COMPONENT_NONE)
                                                     return true;
                                                 return false;
                                             })
        .transition<const Eigen::Vector2f &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), FaceTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateFace(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), FaceTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateFace(trans);
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), FaceTransformMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                return coordinateHighlight(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera left press" << std::endl;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseMove), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // move camera focus as game players view
                return cameraFocusMove(screen_pos);
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseRelease), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera left release" << std::endl;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::RightButton, MousePress), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera right press" << std::endl;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::RightButton, MouseMove), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
                if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
                    scene->getCamera()->moveOnDirection(
                        Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
                }
                std::cout << "camera right move" << std::endl;
                return true;
            })
        .transition<const Eigen::Vector2f &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::RightButton, MouseRelease), ObjectEditMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera right release" << std::endl;
                return true;
            })
        .transition<const Eigen::Vector2f &>(ObjectEditMode, VernonWheelEvent(), ObjectEditMode,
                                             [this](const Eigen::Vector2f &delta) -> bool {
                                                 // inactive coordinator
                                                 return cameraViewScale(delta);
                                             })
        .transition<const Eigen::Vector2f &>(VertexEditMode, VernonWheelEvent(), VertexEditMode,
                                             [this](const Eigen::Vector2f &delta) -> bool {
                                                 // inactive coordinator
                                                 return cameraViewScale(delta);
                                             })
        .transition<const Eigen::Vector2f &>(EdgeEditMode, VernonWheelEvent(), EdgeEditMode,
                                             [this](const Eigen::Vector2f &delta) -> bool {
                                                 // inactive coordinator
                                                 return cameraViewScale(delta);
                                             })
        .transition<const Eigen::Vector2f &>(FaceEditMode, VernonWheelEvent(), FaceEditMode,
                                             [this](const Eigen::Vector2f &delta) -> bool {
                                                 // inactive coordinator
                                                 return cameraViewScale(delta);
                                             })
        .transition<const Eigen::Vector2f &>(
            MultiCutMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), MultiCutMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return highlightHitPrimitive(screen_pos); })
        .transition<const Eigen::Vector2f &>(
            MultiCutMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), MultiCutMode,
            [this](const Eigen::Vector2f &screen_pos) -> bool { return processMultiCut(screen_pos); })
        .transition(MultiCutMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_Return, KeyPress), ObjectEditMode,
                    [this]() -> bool {
                        // end multicut
                        multcut_path_vertex_info.clear();
                        setEditMode(ObjectEditMode);
                        return true;
                    });
}

void MainEditorProxy::resize(int w, int h) {
    std::cout << "resize w=" << w << ",h=" << h << std::endl;
    float z_near = 0.1f;
    float z_far = 1000.0f;
    float aspect = static_cast<float>(w) / h;
    Camera *default_camera = scene->getCamera("Default Viewer");
    dynamic_cast<PerspectiveCamera *>(default_camera)->setPerspective(45.0f, w, h, z_near, z_far);
    Camera *front_camera = scene->getCamera("Front Viewer");
    dynamic_cast<OrthographicCamera *>(front_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
    Camera *back_camera = scene->getCamera("Back Viewer");
    dynamic_cast<OrthographicCamera *>(back_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
    Camera *left_camera = scene->getCamera("Left Viewer");
    dynamic_cast<OrthographicCamera *>(left_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
    Camera *right_camera = scene->getCamera("Right Viewer");
    dynamic_cast<OrthographicCamera *>(right_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
    Camera *top_camera = scene->getCamera("Top Viewer");
    dynamic_cast<OrthographicCamera *>(top_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
    Camera *bottom_camera = scene->getCamera("Bottom Viewer");
    dynamic_cast<OrthographicCamera *>(bottom_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);
}

void MainEditorProxy::registerEditorModeConfig() {
    editor_mode_config[ModelingMode] = [this]() { modelingModeConfig(); };
    editor_mode_config[SimulationMode] = [this]() { simulationModeConfig(); };
}

void MainEditorProxy::modelingModeConfig() {
    Render::RenderPassHandle shadow_pass =
        scene->render_graph.buildPass<Render::CascadedShadowMapPass>("shadow_pass", 2048, 2048, 1);
    // GBufferPass *gbuffer_pass = scene->render_graph.buildPass<GBufferPass, GLuint, Scene
    // *>(shadow_pass->getShadowTexture(0), scene.get());
    Render::RenderPassHandle background_pass =
        scene->render_graph.buildPass<Render::EnvironmentPass>("scene_background_pass");
    Render::RenderPassHandle customed_pass =
        scene->render_graph.buildPass<Render::CustomedRenderPass>("model_editor_pass");
    scene->render_graph.getPass<Render::CustomedRenderPass>(customed_pass)->render_func = [this](Scene *scene) {
        for (auto &obj_id : selected_obj_group) {
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->renderSilhouette(scene);
        }
        for (auto &v_group : selected_vertex_group) {
            int obj_id = v_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightVertices(v_group.second, Eigen::Vector3f(1.0f, 1.0f, 0.0f), scene);
        }
        for (auto &e_group : selected_edge_group) {
            int obj_id = e_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightEdges(e_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f), scene);
        }
        for (auto &f_group : selected_face_group) {
            int obj_id = f_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightFaces(f_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f), scene);
        }
        for (auto &v_group : highlight_vertex_group) {
            int obj_id = v_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightVertices(v_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f), scene);
        }
        for (auto &e_group : highlight_edge_group) {
            int obj_id = e_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightEdges(e_group.second, Eigen::Vector3f(1.0, 0.0, 0.0), scene);
        }
        for (auto &f_group : highlight_face_group) {
            int obj_id = f_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightFaces(f_group.second, Eigen::Vector3f(1.0, 0.0, 0.0), scene);
        }
    };
    Render::RenderPassHandle forward_pass =
        scene->render_graph.buildPass<Render::ForwardRenderPass, const std::string_view &>("forward_pass");
    scene->render_graph.addDependency(shadow_pass, background_pass);
    scene->render_graph.addDependency(background_pass, customed_pass);
    scene->render_graph.addDependency(customed_pass, forward_pass);
    scene->render_graph.finalize();
    // default light
    //    Eigen::Vector3f pos(0, 80, 80);
    //    Eigen::Vector3f intensity(5000, 5000, 5000);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(intensity, lightDir, pos));
    // cave light
    // Eigen::Vector3f pos(-0.45, 5.40507, 0.637043);
    // Eigen::Vector3f radiance(20, 20, 20);
    // Eigen::Vector3f lightDir(0.39048811, -0.89896828, 0.19843153);
    // std::unique_ptr<DirectionalLight> default_light(
    //         new DirectionalLight(radiance, lightDir, pos));

    // pbr light
    Eigen::Vector3f pos(30, 30, 30);
    Eigen::Vector3f radiance(0.8, 0.8, 0.8);
    Eigen::Vector3f lightDir(-1, -1, -1);
    std::unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));

    // Eigen::Vector3f pos(0, 300, 300);
    // Eigen::Vector3f intensity(10000, 10000, 10000);
    // Eigen::Vector3f radiance(2, 2, 2);
    // Eigen::Vector3f lightDir(0, -1, -1);
    // unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    // spolt light
    // unique_ptr<SpotLight> default_light(new SpotLight(Eigen::Vector3f(0, 300, 300),
    //                                                     Eigen::Vector3f(0, -1, -1),
    //                                                     Eigen::Vector3f(9000, 9000, 9000),
    //                                                     glm::cos(glm::radians(12.5f)),
    //                                                     glm::cos(glm::radians(17.5f))));
    // terrain light
    // Eigen::Vector3f pos(0, 300, 300);
    // Eigen::Vector3f radiance(5, 5, 5);
    // Eigen::Vector3f lightDir(0, -1, -1);
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    scene->AddLight(std::move(default_light));
    float z_near = 0.1f;
    float z_far = 1000.0f;
    float aspect = static_cast<float>(width()) / height();
    // default camera
    std::unique_ptr<PerspectiveCamera> default_camera =
        std::make_unique<PerspectiveCamera>(Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero());
    default_camera->setPerspective(45.0f, width(), height(), z_near, z_far);

    std::unique_ptr<OrthographicCamera> front_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, 500.0f), Eigen::Vector3f::Zero());
    front_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> back_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, -500.0f), Eigen::Vector3f::Zero());
    back_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> left_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(-500.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    left_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> right_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(500.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    right_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> top_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, 500.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, -1.0));
    top_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> bottom_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, -500.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, 1.0));
    bottom_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    scene->addCamera(std::move(default_camera), "Default Viewer");
    scene->addCamera(std::move(front_viewer), "Front Viewer");
    scene->addCamera(std::move(back_viewer), "Back Viewer");
    scene->addCamera(std::move(left_viewer), "Left Viewer");
    scene->addCamera(std::move(right_viewer), "Right Viewer");
    scene->addCamera(std::move(top_viewer), "Top Viewer");
    scene->addCamera(std::move(bottom_viewer), "Bottom Viewer");

    scene->setActiveCamera("Default Viewer");
    // cave camera
    // std::unique_ptr<Camera> cave_camera = std::make_unique<Camera>(Eigen::Vector3f(4.18927, 1.0313, 2.07331),
    //                                                               Eigen::Vector3f(2.92191, 0.98, 1.55037));
    //     camera.position = Eigen::Vector3f(4.18927, 1.0313, 2.07331);
    //     Eigen::Vector3f target(2.92191, 0.98, 1.55037);
    //     camera.direction = (target - camera.position).normalized();

    // pbr camera
    // std::unique_ptr<Camera> cave_camera = std::make_unique<Camera>(Eigen::Vector3f(0.0f, 80, 300),
    //                                                               Eigen::Vector3f(0.0f, 0.0f, -1.0f));
    // camera.position = Eigen::Vector3f(0.0f, 80, 300);
    // camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    coordinator = std::make_unique<CoordinateComponentor>(scene.get());
}

void MainEditorProxy::simulationModeConfig() {
    std::vector<std::string> faces{
        vernon_base_dir + "models/cubemap/Skybox/skybox/right.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/left.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/top.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/bottom.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/front.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/back.jpg",
    };
    // vector<std::string> faces{
    //     "models/cubemap/Skybox/posx.jpg",
    //     "models/cubemap/Skybox/negx.jpg",
    //     "models/cubemap/Skybox/posy.jpg",
    //     "models/cubemap/Skybox/negy.jpg",
    //     "models/cubemap/Skybox/posz.jpg",
    //     "models/cubemap/Skybox/negz.jpg",
    // };
    // vector<std::string> faces{
    //     "models/cubemap/Indoor/posx.jpg",
    //     "models/cubemap/Indoor/negx.jpg",
    //     "models/cubemap/Indoor/posy.jpg",
    //     "models/cubemap/Indoor/negy.jpg",
    //     "models/cubemap/Indoor/posz.jpg",
    //     "models/cubemap/Indoor/negz.jpg",
    // };
    // vector<std::string> faces{
    //     "models/cubemap/GraceCathedral/posx.jpg",
    //     "models/cubemap/GraceCathedral/negx.jpg",
    //     "models/cubemap/GraceCathedral/posy.jpg",
    //     "models/cubemap/GraceCathedral/negy.jpg",
    //     "models/cubemap/GraceCathedral/posz.jpg",
    //     "models/cubemap/GraceCathedral/negz.jpg",
    // };
    // vector<std::string> faces{
    //     "models/cubemap/CornellBox/posx.jpg",
    //     "models/cubemap/CornellBox/negx.jpg",
    //     "models/cubemap/CornellBox/posy.jpg",
    //     "models/cubemap/CornellBox/negy.jpg",
    //     "models/cubemap/CornellBox/posz.jpg",
    //     "models/cubemap/CornellBox/negz.jpg",
    // };

    Render::RenderPassHandle shadow_pass =
        scene->render_graph.buildPass<Render::CascadedShadowMapPass>("shadow_pass", 2048, 2048, 1);
    // GBufferPass *gbuffer_pass = scene->render_graph.buildPass<GBufferPass, GLuint, Scene
    // *>(shadow_pass->getShadowTexture(0), scene.get());
    Render::RenderPassHandle customed_pass =
        scene->render_graph.buildPass<Render::CustomedRenderPass>("model_editor_pass");
    scene->render_graph.getPass<Render::CustomedRenderPass>(customed_pass)->render_func = [this](Scene *scene) {
        for (auto &obj_id : selected_obj_group) {
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->renderSilhouette(scene);
        }
        for (auto &v_group : selected_vertex_group) {
            int obj_id = v_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightVertices(v_group.second, Eigen::Vector3f(1.0f, 1.0f, 0.0f), scene);
        }
        for (auto &e_group : selected_edge_group) {
            int obj_id = e_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightEdges(e_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f), scene);
        }
        for (auto &f_group : selected_face_group) {
            int obj_id = f_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightFaces(f_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f), scene);
        }
        for (auto &v_group : highlight_vertex_group) {
            int obj_id = v_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightVertices(v_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f), scene);
        }
        for (auto &e_group : highlight_edge_group) {
            int obj_id = e_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightEdges(e_group.second, Eigen::Vector3f(1.0, 0.0, 0.0), scene);
        }
        for (auto &f_group : highlight_face_group) {
            int obj_id = f_group.first;
            std::shared_ptr<Geometry::PolygonMesh> mesh =
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
            if (mesh)
                mesh->hightlightFaces(f_group.second, Eigen::Vector3f(1.0, 0.0, 0.0), scene);
        }
    };
    Render::RenderPassHandle cubemap_pass =
        scene->render_graph.buildPass<Render::CubeMapEnvironmentPass>("cubemap_pass", faces);
    Render::RenderPassHandle forward_pass = scene->render_graph.buildPass<Render::ForwardRenderPass>("forward_pass");
    // Render::RenderPassHandle post_pass =
    //     scene->render_graph.buildPass<Render::CustomedRenderPass>("post_pass");
    // scene->render_graph.getPass<Render::CustomedRenderPass>(customed_pass)->render_func = [this]() {
    // }
    scene->render_graph.addDependency(shadow_pass, customed_pass);
    scene->render_graph.addDependency(customed_pass, cubemap_pass);
    scene->render_graph.addDependency(cubemap_pass, forward_pass);
    // scene->render_graph.addDependency(forward_pass, post_pass);
    scene->render_graph.finalize();
    // default light
    //    Eigen::Vector3f pos(0, 80, 80);
    //    Eigen::Vector3f intensity(5000, 5000, 5000);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(intensity, lightDir, pos));
    // cave light
    // Eigen::Vector3f pos(-0.45, 5.40507, 0.637043);
    // Eigen::Vector3f radiance(20, 20, 20);
    // Eigen::Vector3f lightDir(0.39048811, -0.89896828, 0.19843153);
    // std::unique_ptr<DirectionalLight> default_light(
    //         new DirectionalLight(radiance, lightDir, pos));

    // pbr light
    Eigen::Vector3f pos(30, 30, 30);
    Eigen::Vector3f radiance(0.8, 0.8, 0.8);
    Eigen::Vector3f lightDir(-1, -1, -1);
    std::unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));

    // Eigen::Vector3f pos(0, 300, 300);
    // Eigen::Vector3f intensity(10000, 10000, 10000);
    // Eigen::Vector3f radiance(2, 2, 2);
    // Eigen::Vector3f lightDir(0, -1, -1);
    // unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    // spolt light
    // unique_ptr<SpotLight> default_light(new SpotLight(Eigen::Vector3f(0, 300, 300),
    //                                                     Eigen::Vector3f(0, -1, -1),
    //                                                     Eigen::Vector3f(9000, 9000, 9000),
    //                                                     glm::cos(glm::radians(12.5f)),
    //                                                     glm::cos(glm::radians(17.5f))));
    // terrain light
    // Eigen::Vector3f pos(0, 300, 300);
    // Eigen::Vector3f radiance(5, 5, 5);
    // Eigen::Vector3f lightDir(0, -1, -1);
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    scene->AddLight(std::move(default_light));
    float z_near = 0.1f;
    float z_far = 1000.0f;
    float aspect = static_cast<float>(width()) / height();
    // default camera
    std::unique_ptr<PerspectiveCamera> default_camera =
        std::make_unique<PerspectiveCamera>(Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero());
    default_camera->setPerspective(45.0f, width(), height(), z_near, z_far);

    std::unique_ptr<OrthographicCamera> front_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, 500.0f), Eigen::Vector3f::Zero());
    front_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> back_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, -500.0f), Eigen::Vector3f::Zero());
    back_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> left_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(-500.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    left_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> right_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(500.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    right_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> top_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, 500.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, -1.0));
    top_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    std::unique_ptr<OrthographicCamera> bottom_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, -500.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, 1.0));
    bottom_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, z_near, z_far);

    scene->addCamera(std::move(default_camera), "Default Viewer");
    scene->addCamera(std::move(front_viewer), "Front Viewer");
    scene->addCamera(std::move(back_viewer), "Back Viewer");
    scene->addCamera(std::move(left_viewer), "Left Viewer");
    scene->addCamera(std::move(right_viewer), "Right Viewer");
    scene->addCamera(std::move(top_viewer), "Top Viewer");
    scene->addCamera(std::move(bottom_viewer), "Bottom Viewer");

    scene->setActiveCamera("Default Viewer");
    // cave camera
    // std::unique_ptr<Camera> cave_camera = std::make_unique<Camera>(Eigen::Vector3f(4.18927, 1.0313, 2.07331),
    //                                                               Eigen::Vector3f(2.92191, 0.98, 1.55037));
    //     camera.position = Eigen::Vector3f(4.18927, 1.0313, 2.07331);
    //     Eigen::Vector3f target(2.92191, 0.98, 1.55037);
    //     camera.direction = (target - camera.position).normalized();

    // pbr camera
    // std::unique_ptr<Camera> cave_camera = std::make_unique<Camera>(Eigen::Vector3f(0.0f, 80, 300),
    //                                                               Eigen::Vector3f(0.0f, 0.0f, -1.0f));
    // camera.position = Eigen::Vector3f(0.0f, 80, 300);
    // camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    coordinator = std::make_unique<CoordinateComponentor>(scene.get());
}

void MainEditorProxy::editorConfigClear() {
    scene->removeAllCamera();
    scene->removeAllLight();
    scene->clearRenderGraph();
}

void MainEditorProxy::switchEditMode(MainEditorState mode) { cur_state = mode; }

int MainEditorProxy::width() { return window->width(); }
int MainEditorProxy::height() { return window->height(); }

bool MainEditorProxy::tryToSelectObject(const Eigen::Vector2f &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_obj_group.clear();
    int obj_id = checkObjectHit(screen_pos);
    if (obj_id == -1)
        return false;
    Geometry::PolygonMesh *obj = std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id]).get();
    updatePropertyWidget(*obj);
    int group_id = scene->getGroupID(obj_id);
    if (group_id == -1)
        selected_obj_group.insert(obj_id);
    else {
        std::unordered_set<int> obj_ids = scene->getObjectInGroup(group_id);
        selected_obj_group.insert(obj_ids.begin(), obj_ids.end());
    }
    return true;
}

bool MainEditorProxy::tryToSelectVertex(const Eigen::Vector2f &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_vertex_group.clear();
    std::pair<int, int> v_id = checkVertexHit(screen_pos);
    std::cout << "o_id=" << v_id.first << ",v_id=" << v_id.second << std::endl;
    if (v_id.first == -1)
        return false;
    Geometry::HalfEdgeVertex *vertex =
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[v_id.first])->getVertices()[v_id.second];
    updatePropertyWidget(*vertex);
    selected_vertex_group[v_id.first].insert(v_id.second);
    return true;
}

bool MainEditorProxy::tryToSelectEdge(const Eigen::Vector2f &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_edge_group.clear();
    std::pair<int, uint64_t> e_id = checkEdgeHit(screen_pos);
    if (e_id.first == -1)
        return false;
    Geometry::MeshEdge *edge = std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(e_id.first)->shape())
                                   ->getUndirectedEdges()[e_id.second];
    updatePropertyWidget(*edge);
    selected_edge_group[e_id.first].insert(e_id.second);
    return true;
}

bool MainEditorProxy::tryToSelectFace(const Eigen::Vector2f &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_face_group.clear();
    std::pair<int, int> f_id = checkFaceHit(screen_pos);
    if (f_id.first == -1)
        return false;
    Geometry::HalfEdgeFace *face =
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[f_id.first])->getFaces()[f_id.second];
    updatePropertyWidget(*face);
    selected_face_group[f_id.first].insert(f_id.second);
    return true;
}

bool MainEditorProxy::translateSelectObjectOnView(const Eigen::Vector2f &screen_pos) {
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    Camera *camera = scene->getCamera();
    Eigen::Vector2f prev_cursor_win, cur_cursor_win;
    prev_cursor_win.x() = prev_cursor_pos.x() / (window->width() >> 1);
    prev_cursor_win.y() = -prev_cursor_pos.y() / (window->height() >> 1);

    cur_cursor_win.x() = cur_cursor_pos.x() / (window->width() >> 1);
    cur_cursor_win.y() = -cur_cursor_pos.y() / (window->height() >> 1);
    for (auto &obj_id : selected_obj_group) {
        std::shared_ptr<Geometry::Object> &obj = scene->getObject(obj_id);
        Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(obj->shape()->centroid());
        Eigen::Vector3f prev =
            camera->NDCSpaceToWorldSpace(Eigen::Vector3f(prev_cursor_win(0), prev_cursor_win(1), ndc_pos.z()));
        Eigen::Vector3f cur =
            camera->NDCSpaceToWorldSpace(Eigen::Vector3f(cur_cursor_win(0), cur_cursor_win(1), ndc_pos.z()));
        Eigen::Vector3f offset = cur - prev;
        obj->shape()->translate(offset);
    }
    // test collision
    if (scene->getObjects().size() > 1) {
        int i = 0;
        Geometry::PolygonMesh *poly[2];
        for (auto &obj : scene->getObjects()) {
            poly[i++] = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second).get();
        }
        std::unordered_map<int, Geometry::HalfEdgeVertex *> &a = poly[0]->getVertices();
        std::unordered_map<int, Geometry::HalfEdgeVertex *> &b = poly[1]->getVertices();
        Geometry::GJK gjk(a.begin(), a.end(), b.begin(), b.end(), [](auto vert) {
            Eigen::Vector3f &pos = vert->second->position;
            return Eigen::Vector3d(pos.x(), pos.y(), pos.z());
        });
        Geometry::CollsionResult result = gjk.convexDistance();
        std::stringstream ss1;
        text_on_window.clear();
        std::string true_str("true");
        std::string false_str("false");
        if (result.collide) {
            ss1 << "Collide = True"
                << ", Distance = " << result.distance << std::endl;
        } else {
            ss1 << "Collide = False"
                << ", Distance = " << result.distance << std::endl;
        }
        text_on_window.emplace_back(ss1.str());
        std::stringstream ss2;
        ss2 << "Witness a = " << result.witness_a(0) << ", " << result.witness_a(1) << ", " << result.witness_a(2)
            << std::endl;
        text_on_window.emplace_back(ss2.str());
        std::stringstream ss3;
        ss3 << "witness b = " << result.witness_b(0) << ", " << result.witness_b(1) << ", " << result.witness_b(2)
            << std::endl;
        text_on_window.emplace_back(ss3.str());
    }
    scene->bvhRebuild();
    return true;
}

bool MainEditorProxy::packSelectedObject() {
    scene->packToGroup(selected_obj_group);
    return true;
}

bool MainEditorProxy::deleteSelectedObject() {
    for (auto &obj_id : selected_obj_group) {
        scene->deleteObject(obj_id);
    }
    selected_obj_group.clear();
    return true;
}

bool MainEditorProxy::deleteSelectedVertex() {
    for (auto &vertex_group : selected_vertex_group) {
        int obj_id = vertex_group.first;
        for (auto &v_id : vertex_group.second) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->deleteVertex(v_id);
        }
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->meshFinalized();
    }
    selected_vertex_group.clear();
    return true;
}

bool MainEditorProxy::deleteSelectedEdge() {
    for (auto &edge_group : selected_edge_group) {
        int obj_id = edge_group.first;
        for (auto &e_id : edge_group.second) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->deleteEdge(e_id);
        }
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->meshFinalized();
    }
    selected_edge_group.clear();
    return true;
}

bool MainEditorProxy::unpackSelectedObject() {
    for (auto &obj_id : selected_obj_group) {
        int group_id = scene->getGroupID(obj_id);
        std::cout << "group id=" << group_id << std::endl;
        if (group_id != -1)
            scene->unpackGroup(group_id);
    }
    return true;
}

bool MainEditorProxy::deleteSelectedFace() {
    for (auto &face_group : selected_face_group) {
        int obj_id = face_group.first;
        for (auto &f_id : face_group.second) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->deleteFace(f_id);
        }
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->meshFinalized();
    }
    selected_face_group.clear();
    return true;
}

bool MainEditorProxy::processMultiCut(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    bool clear_info = false;
    Geometry::MeshVertexIntersection vertex_inter;
    scene->rayIntersect(ray, vertex_inter);
    if (vertex_inter.is_hit) {
        std::cout << "hit vertex: " << vertex_inter.vertex_id << std::endl;
        int obj_id = scene->getObjectID(vertex_inter.name);
        highlight_vertex_group[obj_id].insert(vertex_inter.vertex_id);
        if (multcut_path_vertex_info.size())
            clear_info = true;
        multcut_path_vertex_info.emplace_back(std::pair<int, int>(0, vertex_inter.vertex_id));
        if (clear_info) {
            int u = multcut_path_vertex_info[multcut_path_vertex_info.size() - 2].second;
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))
                ->addEdge(u, vertex_inter.vertex_id);
            multcut_path_vertex_info.clear();
            multcut_path_vertex_info.emplace_back(std::pair<int, int>(0, vertex_inter.vertex_id));
        }
        return true;
    }
    Geometry::MeshEdgeIntersection edge_inter;
    scene->rayIntersect(ray, edge_inter);
    if (edge_inter.is_hit) {
        std::cout << "hit edge: " << edge_inter.edge_id << std::endl;
        int obj_id = scene->getObjectID(edge_inter.name);
        highlight_edge_group[obj_id].insert(edge_inter.edge_id);
        if (multcut_path_vertex_info.size())
            clear_info = true;
        Eigen::Vector3f hit_pos = ray.getHitPos(edge_inter.t);
        int v_id = std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))
                       ->addVertexOnEdge(edge_inter.edge_id, hit_pos);
        multcut_path_vertex_info.emplace_back(std::pair<int, int>(1, v_id));
        if (clear_info) {
            int u = multcut_path_vertex_info[multcut_path_vertex_info.size() - 2].second;
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))->addEdge(u, v_id);
            multcut_path_vertex_info.clear();
            multcut_path_vertex_info.emplace_back(std::pair<int, int>(1, v_id));
        }
        return true;
    }
    Geometry::MeshFaceIntersection face_inter;
    scene->rayIntersect(ray, face_inter);
    if (face_inter.is_hit && multcut_path_vertex_info.size()) {
        std::cout << "hit face: " << face_inter.face_id << std::endl;
        int obj_id = scene->getObjectID(face_inter.name);
        highlight_face_group[obj_id].insert(face_inter.face_id);
        Eigen::Vector3f hit_pos = ray.getHitPos(face_inter.t);
        int v_id = std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))
                       ->addVertexOnFace(face_inter.face_id, hit_pos);
        multcut_path_vertex_info.emplace_back(std::pair<int, int>(2, v_id));
        int u = multcut_path_vertex_info[multcut_path_vertex_info.size() - 2].second;
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id))
            ->addEdge(u, v_id, face_inter.face_id);
    }
    return true;
}

void MainEditorProxy::startMultiCut() {
    scene->setRenderMode(ENABLE_VERTEX | ENABLE_EDGE | ENABLE_FACE);
    cur_state = MultiCutMode;
}

void MainEditorProxy::startMeshCut() {}

void MainEditorProxy::mirror() {
    for (auto &obj_id : selected_obj_group) {
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])
            ->mirrorOnPlane(Geometry::PlaneSurface(Eigen::Vector3f::Zero(), Eigen::Vector3f(1.0, 0.0, 0.0)));
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateObject(const Eigen::Matrix4f &trans) {
    Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
    for (auto &obj_id : selected_obj_group) {
        int group_id = scene->getGroupID(obj_id);
        if (group_id == -1) {
            std::shared_ptr<Geometry::Primitive> prim = scene->getObject(obj_id)->shape();
            prim->transform.generalTransformWithRefCoord(trans, coordinator->getTransform());

            VLogging.getLogger("MainEditor")
                .VWarning("after transform origin={},axis_x={},axis_y={},axis_z={}", prim->transform.origin(),
                          prim->transform.axis(Utils::AXIS_X), prim->transform.axis(Utils::AXIS_Y),
                          prim->transform.axis(Utils::AXIS_Z));
        } else {
            std::shared_ptr<Geometry::PrimitiveGroup> group =
                std::dynamic_pointer_cast<Geometry::PrimitiveGroup>(scene->getObjectGroup()[group_id]->shape());
            group->transform.generalTransformWithRefCoord(trans, coordinator->getTransform());
        }
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateVertex(const Eigen::Matrix4f &trans) {
    Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
    for (auto &vertex_group : selected_vertex_group) {
        int obj_id = vertex_group.first;
        for (auto &v_id : vertex_group.second) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])
                ->getVertices()[v_id]
                ->transform.generalTransformWithRefCoord(trans, coordinator->getTransform());
        }
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateEdge(const Eigen::Matrix4f &trans) {
    Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
    for (auto &edge_group : selected_edge_group) {
        int obj_id = edge_group.first;
        for (auto &e_id : edge_group.second) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape())
                ->getUndirectedEdges()[e_id]
                ->transform.generalTransformWithRefCoord(trans, coordinator->getTransform());
        }
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateFace(const Eigen::Matrix4f &trans) {
    Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
    for (auto &face_group : selected_face_group) {
        int obj_id = face_group.first;
        for (auto &f_id : face_group.second) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])
                ->getFaces()[f_id]
                ->transform.generalTransformWithRefCoord(trans, coordinator->getTransform());
        }
    }
    scene->bvhRebuild();
}

int MainEditorProxy::checkObjectHit(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    Geometry::ObjectIntersection inter;
    scene->rayIntersect(ray, inter);
    VLogging.getLogger("ModelEditor").VDebug("hit object: is_hit = {}, t = {}", inter.is_hit, inter.t);
    if (!inter.is_hit)
        return -1;
    return scene->getObjectID(inter.obj_name);
}

std::pair<int, int> MainEditorProxy::checkVertexHit(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    Geometry::MeshVertexIntersection inter;
    scene->rayIntersect(ray, inter);
    VLogging.getLogger("ModelEditor").VDebug("hit vertex: is_hit = {}, id = {}", inter.is_hit, inter.vertex_id);
    if (!inter.is_hit)
        return {-1, -1};
    return std::pair<int, int>(scene->getObjectID(inter.name), inter.vertex_id);
}

std::pair<int, uint64_t> MainEditorProxy::checkEdgeHit(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    Geometry::MeshEdgeIntersection inter;
    scene->rayIntersect(ray, inter);
    VLogging.getLogger("ModelEditor").VDebug("hit edge: is_hit = {}, id = {}", inter.is_hit, inter.edge_id);
    if (!inter.is_hit)
        return {-1, -1};
    return std::pair<int, uint64_t>(scene->getObjectID(inter.name), inter.edge_id);
}

std::pair<int, int> MainEditorProxy::checkFaceHit(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    Geometry::MeshFaceIntersection inter;
    scene->rayIntersect(ray, inter);
    VLogging.getLogger("ModelEditor").VDebug("hit face: is_hit = {}, id = {}", inter.is_hit, inter.face_id);
    if (!inter.is_hit)
        return std::pair<int, int>(-1, -1);
    return std::pair<int, int>(scene->getObjectID(inter.name), inter.face_id);
}

void MainEditorProxy::checkCoordinatorHit(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    coordinator->updateActiveComponent(ray);
}

void MainEditorProxy::loadObject(const std::string &filename) { scene->loadObject(filename); }

void MainEditorProxy::saveObject(const std::string &filename) {
    for (auto &obj_id : selected_obj_group) {
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])->saveToFile(filename);
    }
}

void MainEditorProxy::createBasicObject(Geometry::BasicObjectType type) {
    switch (type) {
    case Geometry::MeshPlane: {
        std::shared_ptr<Geometry::Plane> plane = std::make_shared<Geometry::Plane>();
        scene->addObject(std::make_shared<Geometry::Object>(plane));
        break;
    }
    case Geometry::MeshCube: {
        std::shared_ptr<Geometry::Cube> cube = std::make_shared<Geometry::Cube>();
        scene->addObject(std::make_shared<Geometry::Object>(cube));
        break;
    }
    case Geometry::MeshSphere: {
        std::shared_ptr<Geometry::Sphere> sphere = std::make_shared<Geometry::Sphere>();
        scene->addObject(std::make_shared<Geometry::Object>(sphere));
        break;
    }
    default:
        break;
    }
    updateSceneHierarchy();
}

void MainEditorProxy::setRenderMode(int mode) {
    scene->render_graph.getPass<Render::ForwardRenderPass>("forward_pass")->setRenderMode(scene.get(), mode);
}

void MainEditorProxy::reconstructObject(const std::string &filename) { scene->loadObject(filename, POINTS_CLOUD); }

void MainEditorProxy::loadGLTF(const std::string &filename) {
    GLTF gltf;
    std::string name = filename;
    gltf.loadGLTF(name);
    gltf.addToScene(scene.get());
}

void MainEditorProxy::importImagePlane(const std::string &filename) {
    Camera *camera = scene->getCamera();
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        std::shared_ptr<Geometry::Plane> img_plane = std::make_shared<Geometry::Plane>(filename);
        Eigen::Vector3f place_pos = 200 * camera->direction;
        Eigen::Vector3f target_normal = -camera->direction;
        float cos_theta = target_normal.dot(Eigen::Vector3f(0.0, 1.0, 0.0));
        Eigen::Vector3f axis = Eigen::Vector3f(0.0, 1.0, 0.0).cross(target_normal);
        if (camera->name == "Front Viewer") {
            // std::cout<<"front viewer" << std::endl;
            img_plane->rotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Right Viewer") {
            // std::cout<<"right viewer" << std::endl;
            img_plane->rotate(PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
            img_plane->rotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Back Viewer") {
            // std::cout<<"back viewer" << std::endl;
            img_plane->rotate(PI, Eigen::Vector3f(0.0, 1.0, 0.0));
            img_plane->rotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Left Viewer") {
            // std::cout<<"left viewer" << std::endl;
            img_plane->rotate(-PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
            img_plane->rotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Bottom Viewer") {
            // std::cout<<"bottom viewer" << std::endl;
            img_plane->rotate(PI, Eigen::Vector3f(1.0, 0.0, 0.0));
        }
        img_plane->translate(place_pos);
        scene->addObject(std::make_shared<Geometry::Object>(img_plane));
    }
}

void MainEditorProxy::setRenderOption(bool enable_GI) { scene->setRenderOption(enable_GI); }

void MainEditorProxy::smooth(int level, bool is_global_smooth) {
    for (auto &obj_id : selected_obj_group) {
        std::shared_ptr<Geometry::PolygonMesh> mesh =
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id)->shape());
        if (mesh)
            mesh->smooth(level, is_global_smooth);
    }
}

void MainEditorProxy::applyMaterial() {}

void MainEditorProxy::resetMaterial() {}

void MainEditorProxy::applyPhysicalTrait() {}

void MainEditorProxy::resetPhysicalTrait() {}

void MainEditorProxy::updateSceneHierarchy() {
    for (auto &obj : scene->getObjects()) {
        std::cout << "obj name=" << obj.second->name() << std::endl;
        std::shared_ptr<Geometry::Primitive> prim = obj.second->shape();
        std::shared_ptr<Geometry::PolygonMesh> mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(prim);
        if (mesh) {
            std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertices = mesh->getVertices();
            for (auto &vertex : vertices) {
                std::cout << "vertex name=" << vertex.second->name() << std::endl;
            }
            std::unordered_map<uint64_t, Geometry::MeshEdge *> &edges = mesh->getUndirectedEdges();
            for (auto &edge : edges) {
                std::cout << "edge name=" << edge.second->name() << std::endl;
            }
            std::unordered_map<int, Geometry::HalfEdgeFace *> &faces = mesh->getFaces();
            for (auto &face : faces) {
                std::cout << "face name=" << face.second->name() << std::endl;
            }
        }
    }
}

void MainEditorProxy::bindWindw(const std::string &name, MainEditorViewer *window_) {
    if (bind_windows.find(name) == bind_windows.end()) {
        bind_windows[name] = window_;
        window = window_;
        scene->setCurrentWindow(window);
    } else {
        std::cout << "window already exist" << std::endl;
    }
}

void MainEditorProxy::setPropertyWidget(QWidget *widget) { property_widget = widget; }

void MainEditorProxy::setHierarchyWidget(PrimitiveHierarchy *widget) { hierarchy_widget = widget; }

void MainEditorProxy::switchEditorFunction(EditorFunctionMode mode) {
    if (current_editor_mode == mode)
        return;
    current_editor_mode = mode;
    editorConfigClear();
    editor_mode_config[mode]();
}

void MainEditorProxy::initScene() {
    if (is_inited)
        return;
    scene->initScene();
    // initilized default materials
    Render::MaterialLibrary::instance().initMaterialLibrary();
    editor_mode_config[current_editor_mode]();
    VernonTimer::sceneStartup();
    is_inited = true;
}

void MainEditorProxy::render() {
    auto begin = std::chrono::high_resolution_clock::now();
    auto begin_ms = std::chrono::duration_cast<std::chrono::microseconds>(begin.time_since_epoch());
    VernonOpenGLBackend.glClearColor(0.4f, 0.4f, 0.4f, 1.0f);
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    VernonOpenGLBackend.glEnable(GL_PROGRAM_POINT_SIZE);
    scene->render();

    if (active_stroke)
        active_stroke->strokeDisplay();
    bool transform_mode = cur_state == ObjectTransformMode || cur_state == VertexTransformMode ||
                          cur_state == EdgeTransformMode || cur_state == FaceTransformMode;
    if (coordinator && transform_mode) {
        coordinator->render();
    }
    // font render will lead to artifact, disable it now
    QPainter painter;
    painter.begin(window);
    QFont font;
    font.setPointSize(12);
    painter.setFont(font);
    painter.setPen(Qt::white);
    for (int i = 0; i < text_on_window.size(); ++i) {
        QPointF textPosition(10, height() - 20 * (text_on_window.size() - i));
        painter.drawText(textPosition, QString(text_on_window[i].data()));
    }
    auto end = std::chrono::high_resolution_clock::now();
    auto end_ms = std::chrono::duration_cast<std::chrono::microseconds>(end.time_since_epoch());
    std::string tmp_str = "FPS:" + std::to_string(1000000.0 / (end_ms.count() - begin_ms.count()));
    QPointF textPosition(10, 20);
    painter.drawText(textPosition, QString(tmp_str.data()));
    painter.end();
}

// FSM
/*        leftclick + mouseMove
 * normal ----------------------> cameraMoveOnDir, normal
 *        rightclick + mouseMove
 * normal ----------------------> cameraRotateOnFocus, normal
 *        ctrl + mouseMove
 * normal ----------------------> cameraRotateOnPosition, normal
 *        A, S, D, W, Q, E
 * normal ----------------------> cameraMoveOnPlane, normal
 *        leftclick
 * normal ----------------------> addHitObject , if hit select_mode else normal
 *        shift + leftclick
 * normal ----------------------> addHitObject , if hit select_mode else normal
 *        clickStroke
 * normal ----------------------> strokeSet, if not select stroke, stroke_mode else normal
 *               leftclick
 * select_mode ----------------------> checkHitObject , if hit select_mode else normal
 *              shift + leftclick
 * select_mode ----------------------> addHitObject , if hit select_mode else normal
 *               R,T,F
 * select_mode ----------------------> objectTransform , select_mode
 *             mouseMove
 * stroke_mode ----------------------> checkHitAndDispalyRegion, stroke_mode
 *              clickStroke
 * stroke_mode ----------------------> strokeSet, if not select stroke, stroke_mode else normal
 *
 *
 *
 *
 */

void MainEditorProxy::subdivision(int level) {
    for (auto &obj_id : selected_obj_group) {
        std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])
            ->subdivision(Geometry::CATNULLCLARK_SUBDIVISION, level);
    }
}

void MainEditorProxy::activeStroke(StrokeType type) {
    switch (type) {
    case VIEW_STROKE:
        active_stroke.reset();
        cur_state = ObjectEditMode;
        break;
    case ENGRAVE_STROKE:
        active_stroke.reset(new EngraveStroke(scene.get()));
        cur_state = StrokeEditMode;
        break;
    case SHADING_STROKE:
        active_stroke.reset(new ShadingStroke(scene.get(), vernon_base_dir + "texture/black_red_checker.jpg"));
        cur_state = StrokeEditMode;
        break;
    case CREASE_STROKE:
        active_stroke.reset(new CreaseStroke(scene.get()));
        cur_state = StrokeEditMode;
        break;
    case RELIEF_STROKE:
        active_stroke.reset(new ReliefStroke(scene.get()));
        cur_state = StrokeEditMode;
        break;
    case EXTRUSION_STROKE:
        active_stroke.reset(new ExtrusionStroke(scene.get()));
        cur_state = StrokeEditMode;
        break;
    case MOVE_STROKE:
        active_stroke.reset(new MoveStroke(scene.get()));
        cur_state = StrokeEditMode;
        break;
    default:
        VLogging.getLogger("MainEditorProxy").VWarning("unknown stroke type");
        break;
    }
}

bool MainEditorProxy::setupObjectCoordinate(CoordinateMode mode) {
    if (selected_obj_group.size()) {
        int size = 0;
        std::unordered_set<int> group_ids;
        for (auto &obj_id : selected_obj_group) {
            group_ids.insert(scene->getGroupID(obj_id));
        }
        std::pair<Utils::Transformf, bool> transform;
        // select a group
        if (group_ids.size() == 1 && *(group_ids.begin()) != -1) {
            int group_id = *(group_ids.begin());
            transform = scene->getObjectGroupTransform(group_id);
        } else if (group_ids.size() == 1 && *(group_ids.begin()) == -1) { // select a object
            int obj_id = *selected_obj_group.begin();
            transform = scene->getObjectTransform(obj_id);
        } else { // select mixed items, maybe objects or groups or both
            tmp_primitive_group.reset(new Geometry::PrimitiveGroup());
            for (auto &obj_id : selected_obj_group) {
                tmp_primitive_group->packIntoGroup(scene->getObject(obj_id)->shape());
            }
            transform = {tmp_primitive_group->worldTransform(), true};
        }
        VLogging.getLogger("ModelEditor").VDebug("object coord mode={}, origin={}", mode, transform.first.origin());
        coordinator->setTransform(transform.first, transform.second);
        coordinator->switchComponentMode(mode);
        return true;
    }
    return false;
}

std::pair<Utils::Transformf, bool> getPrimitiveTransform(Geometry::Primitive *prim, Scene *scene) {
    switch (prim->coordMode()) {
    case Utils::WorldCoordinate:
        return {prim->worldTransform(), true};
    case Utils::CameraCoordinate:
        return {Utils::Transform(scene->getCamera()->position, scene->getCamera()->u, scene->getCamera()->v,
                                 scene->getCamera()->direction),
                true};
    case Utils::LocalCoordinate:
        return {prim->localTransform(), false};
    default:
        break;
    }
    return {prim->worldTransform(), true};
}

bool MainEditorProxy::setupVertexCoordinate(CoordinateMode mode) {
    if (selected_vertex_group.size()) {
        int size = 0;
        Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
        std::pair<Utils::Transformf, bool> transform;
        if (selected_vertex_group.size() == 1 && selected_vertex_group.begin()->second.size() == 1) {
            // select one vertex on one object
            int obj_id = selected_vertex_group.begin()->first;
            int v_id = *(selected_vertex_group.begin()->second.begin());
            transform = getPrimitiveTransform(
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])->getVertices()[v_id],
                scene.get());
        } else {
            // select multiple object or multiple vertices
            tmp_primitive_group.reset(new Geometry::PrimitiveGroup());
            for (auto &vertex_group : selected_vertex_group) {
                int obj_id = vertex_group.first;
                std::shared_ptr<Geometry::PolygonMesh> mesh =
                    std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id));
                for (auto &v_id : vertex_group.second) {
                    std::shared_ptr<Geometry::HalfEdgeVertex> p(mesh->getVertices()[v_id]);
                    tmp_primitive_group->packIntoGroup(p);
                }
            }
            transform = {tmp_primitive_group->worldTransform(), true};
        }
        VLogging.getLogger("ModelEditor").VDebug("vertex coord mode={}, origin={}", mode, transform.first.origin());
        coordinator->setTransform(transform.first, transform.second);
        coordinator->switchComponentMode(mode);
        if (tmp_primitive_group)
            tmp_primitive_group.reset();
        return true;
    }
    return false;
}

bool MainEditorProxy::setupEdgeCoordinate(CoordinateMode mode) {
    if (selected_edge_group.size()) {
        int size = 0;
        Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
        std::pair<Utils::Transformf, bool> transform;
        if (selected_edge_group.size() == 1 && selected_edge_group.begin()->second.size() == 1) {
            // select one edge on one object
            int obj_id = selected_edge_group.begin()->first;
            uint64_t e_id = *(selected_edge_group.begin()->second.begin());
            transform =
                getPrimitiveTransform(std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])
                                          ->getUndirectedEdges()[e_id],
                                      scene.get());
        } else {
            // select multiple object or multiple edges
            tmp_primitive_group.reset(new Geometry::PrimitiveGroup());
            for (auto &edge_group : selected_edge_group) {
                int obj_id = edge_group.first;
                std::shared_ptr<Geometry::PolygonMesh> mesh =
                    std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id));
                for (auto &e_id : edge_group.second) {
                    std::shared_ptr<Geometry::MeshEdge> p(mesh->getUndirectedEdges()[e_id]);
                    tmp_primitive_group->packIntoGroup(p);
                }
            }
            transform = {tmp_primitive_group->worldTransform(), true};
        }
        VLogging.getLogger("ModelEditor").VDebug("edge coord mode={}, origin={}", mode, transform.first.origin());
        coordinator->setTransform(transform.first, transform.second);
        coordinator->switchComponentMode(mode);
        if (tmp_primitive_group)
            tmp_primitive_group.reset();
        return true;
    }
    return false;
}

bool MainEditorProxy::setupFaceCoordinate(CoordinateMode mode) {
    if (selected_face_group.size()) {
        int size = 0;
        Eigen::Vector3f centroid(Eigen::Vector3f::Zero());
        std::pair<Utils::Transformf, bool> transform;
        if (selected_face_group.size() == 1 && selected_face_group.begin()->second.size() == 1) {
            // select one face on one object
            int obj_id = selected_face_group.begin()->first;
            int f_id = *(selected_face_group.begin()->second.begin());
            transform = getPrimitiveTransform(
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObjects()[obj_id])->getFaces()[f_id],
                scene.get());
        } else {
            // select multiple object or multiple faces
            tmp_primitive_group.reset(new Geometry::PrimitiveGroup());
            for (auto &face_group : selected_face_group) {
                int obj_id = face_group.first;
                std::shared_ptr<Geometry::PolygonMesh> mesh =
                    std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(obj_id));
                for (auto &f_id : face_group.second) {
                    std::shared_ptr<Geometry::HalfEdgeFace> p(mesh->getFaces()[f_id]);
                    tmp_primitive_group->packIntoGroup(p);
                }
            }
            transform = {tmp_primitive_group->worldTransform(), true};
        }
        VLogging.getLogger("ModelEditor").VDebug("face coord mode={}, origin={}", mode, transform.first.origin());
        coordinator->setTransform(transform.first, transform.second);
        coordinator->switchComponentMode(mode);
        if (tmp_primitive_group)
            tmp_primitive_group.reset();
        return true;
    }
    return false;
}

bool MainEditorProxy::switchToOrthoCamera(Direction dir) {
    std::string camera_name;
    switch (dir) {
    case FORWARD:
        camera_name = "Front Viewer";
        break;
    case BACKWARD:
        camera_name = "Back Viewer";
        break;
    case LEFT:
        camera_name = "Left Viewer";
        break;
    case RIGHT:
        camera_name = "Right Viewer";
        break;
    case UP:
        camera_name = "Top Viewer";
        break;
    case DOWN:
        camera_name = "Bottom Viewer";
        break;
    }
    scene->setActiveCamera(camera_name);
    return true;
}

bool MainEditorProxy::switchToPerspCamera() {
    scene->setActiveCamera("Default Viewer");
    return true;
}

bool MainEditorProxy::cameraPositionMove(Direction dir) {
    Camera *active_camera = scene->getCamera();
    float move_rate = 0.1;
    Eigen::Vector3f move_vec(0.0, 0.0, 0.0);
    switch (dir) {
    case FORWARD:
        move_vec = move_rate * active_camera->direction;
        break;
    case BACKWARD:
        move_vec = -move_rate * active_camera->direction;
        break;
    case LEFT:
        move_vec = move_rate * active_camera->u;
        break;
    case RIGHT:
        move_vec = -move_rate * active_camera->u;
        break;
    case UP:
        move_vec = move_rate * active_camera->v;
        break;
    case DOWN:
        move_vec = -move_rate * active_camera->v;
        break;
    }
    active_camera->translate(move_vec);
    active_camera->updateViewMatrix();
    // light_transport_coeff.clear();
    // for (auto &obj : objects) {
    //     vector<Vector3f> normals;
    //     vector<Vector3f> vertex;
    //     obj->get_mesh()->getNormal(normals);
    //     obj->get_mesh()->getVertex(vertex);
    //     light_transport_coeff[obj->get_mesh()] =
    //     prt.evalLightTransport(normals, vertex, camera.position);
    // }

    return true;
}

bool MainEditorProxy::cameraRotateOrMove(const Eigen::Vector2f &screen_pos) {
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    Eigen::Vector2f screen_offset = cur_cursor_pos - prev_cursor_pos;
    if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
        scene->getCamera()->rotateView(Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
    } else if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
        scene->getCamera()->moveOnPlane(Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
    }
    return true;
}

bool MainEditorProxy::cameraFocusMove(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (camera->type == PERSPECTIVE_TYPE) {
        Eigen::Vector2f offset = cur_cursor_pos - prev_cursor_pos;
        Eigen::Vector2f move(offset.x() / window->width(), -offset.y() / window->height());
        if (move.norm() < 1e-6)
            return true;

        Eigen::Vector3f focus_ndc = camera->worldSpaceToNDCSpace(camera->focus);
        Eigen::Vector3f prev_ndc_pos;
        prev_ndc_pos.x() = (prev_cursor_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
        prev_ndc_pos.y() = -(prev_cursor_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
        prev_ndc_pos.z() = focus_ndc.z();
        Eigen::Vector3f cur_ndc_pos;
        cur_ndc_pos.x() = (cur_cursor_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
        cur_ndc_pos.y() = -(cur_cursor_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
        cur_ndc_pos.z() = focus_ndc.z();
        // prev current offset as focus offset
        Eigen::Vector3f focus_offset =
            camera->NDCSpaceToWorldSpace(cur_ndc_pos) - camera->NDCSpaceToWorldSpace(prev_ndc_pos);
        Eigen::Vector3f cur_focus = camera->focus + focus_offset;
        camera->direction = (cur_focus - camera->position).normalized();
        float radius = (camera->focus - camera->position).norm();
        camera->focus = camera->position + radius * camera->direction;
        float arc_y = focus_offset.dot(camera->v.normalized());
        float arc_x = focus_offset.dot(camera->u.normalized());
        float angle_y = arc_y / radius;
        float angle_x = arc_x / radius;
        camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
        camera->u = camera->v.cross(camera->direction);
        camera->updateViewMatrix();
    }
    return true;
}

bool MainEditorProxy::cameraViewScale(const Eigen::Vector2f &delta) {
    Camera *camera = scene->getCamera();
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        float scale_factor = 1.0;
        scale_factor = 1.0 + delta.y() / 1000.0;
        if (scale_factor <= 0.1)
            scale_factor = 0.1;
        camera->setScaleFactor(scale_factor);
    } else if (camera->type == PERSPECTIVE_TYPE) { // move on xOy plane of camera
        // camera->moveOnPlane(Eigen::Vector2f(delta.x() / window->width(), delta.y() / window->height()));
        float dist = delta.y() / window->height();
        float focus_dist = (camera->focus - camera->position).norm();
        if (dist < focus_dist) {
            camera->position += dist * camera->direction;
            camera->rotation.setIdentity();
            camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
            camera->u = camera->v.cross(camera->direction);
            camera->updateViewMatrix();
        }
    }
    return true;
}

bool MainEditorProxy::coordinateHighlight(const Eigen::Vector2f &screen_pos) {
    Camera *camera = scene->getCamera();
    Eigen::Vector3f ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    Eigen::Vector3f position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Eigen::Vector3f dir = (position - camera->position).normalized();

    Geometry::Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    coordinator->highlightHitComponent(ray);
    return true;
}

void MainEditorProxy::setEditMode(MainEditorState state) {
    cur_state = state;
    switch (state) {
    case ObjectEditMode:
        scene->render_graph.getPass<Render::ForwardRenderPass>("forward_pass")->setRenderMode(scene.get(), ENABLE_FACE);
        break;
    case VertexEditMode:
        scene->render_graph.getPass<Render::ForwardRenderPass>("forward_pass")
            ->setRenderMode(scene.get(), ENABLE_VERTEX | ENABLE_EDGE | ENABLE_FACE);
        break;
    case EdgeEditMode:
        scene->render_graph.getPass<Render::ForwardRenderPass>("forward_pass")
            ->setRenderMode(scene.get(), ENABLE_EDGE | ENABLE_FACE);
        break;
    case FaceEditMode:
        scene->render_graph.getPass<Render::ForwardRenderPass>("forward_pass")
            ->setRenderMode(scene.get(), ENABLE_EDGE | ENABLE_FACE);
        break;
    default:
        break;
    }
}
bool MainEditorProxy::highlightHitPrimitive(const Eigen::Vector2f &screen_pos) {
    highlight_vertex_group.clear();
    highlight_edge_group.clear();
    highlight_face_group.clear();
    std::pair<int, int> v_id = checkVertexHit(screen_pos);
    if (v_id.first == -1) {
        std::pair<int, uint64_t> e_id = checkEdgeHit(screen_pos);
        if (e_id.first == -1) {
            std::pair<int, int> f_id = checkFaceHit(screen_pos);
            if (f_id.first == -1)
                return false;
            highlight_face_group[f_id.first].insert(f_id.second);
            return true;
        }
        highlight_edge_group[e_id.first].insert(e_id.second);
        return true;
    }
    highlight_vertex_group[v_id.first].insert(v_id.second);
    return true;
}

bool MainEditorProxy::highlightHitVertex(const Eigen::Vector2f &screen_pos) {
    highlight_vertex_group.clear();
    std::pair<int, int> v_id = checkVertexHit(screen_pos);
    if (v_id.first == -1)
        return false;
    highlight_vertex_group[v_id.first].insert(v_id.second);
    return true;
}

bool MainEditorProxy::highlightHitEdge(const Eigen::Vector2f &screen_pos) {
    highlight_edge_group.clear();
    std::pair<int, uint64_t> e_id = checkEdgeHit(screen_pos);
    if (e_id.first == -1)
        return false;
    highlight_edge_group[e_id.first].insert(e_id.second);
    return true;
}

bool MainEditorProxy::highlightHitFace(const Eigen::Vector2f &screen_pos) {
    highlight_face_group.clear();
    std::pair<int, int> f_id = checkFaceHit(screen_pos);
    if (f_id.first == -1)
        return false;
    highlight_face_group[f_id.first].insert(f_id.second);
    return true;
}

bool MainEditorProxy::checkSelectedFaceRegion(const Eigen::Vector2f &start_pos, const Eigen::Vector2f &end_pos) {
    Eigen::Vector3f start_ndc_pos;
    start_ndc_pos.x() = (start_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    start_ndc_pos.y() = -(start_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    start_ndc_pos.z() = 1.0f;
    Eigen::Vector3f end_ndc_pos;
    end_ndc_pos.x() = (end_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    end_ndc_pos.y() = -(end_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    end_ndc_pos.z() = 1.0f;
    float min_x = start_ndc_pos.x() < end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float max_x = start_ndc_pos.x() > end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float min_y = start_ndc_pos.y() < end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();
    float max_y = start_ndc_pos.y() > end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();

    Geometry::ViewField region =
        scene->getCamera()->getSelectedRegion(Eigen::Vector3f(min_x, min_y, 1.0), Eigen::Vector3f(max_x, max_y, 1.0));
    Geometry::SurfaceFaceRelation relations;
    std::function<bool(Geometry::SurfaceRelationType)> filter = [](Geometry::SurfaceRelationType rel) {
        if (rel == Geometry::BELOW)
            return true;
        return false;
    };
    scene->regionSelect(region, relations, filter);
    int face_size = relations.face_id.size();
    for (int i = 0; i < face_size; ++i) {
        int obj_id = scene->getObjectID(relations.names[i]);
        selected_face_group[obj_id].insert(relations.face_id[i]);
        VLogging.getLogger("ModelEditor").VDebug("selected face id={}", relations.face_id[i]);
    }
    return true;
}

bool MainEditorProxy::checkSelectedEdgeRegion(const Eigen::Vector2f &start_pos, const Eigen::Vector2f &end_pos) {
    Eigen::Vector3f start_ndc_pos;
    start_ndc_pos.x() = (start_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    start_ndc_pos.y() = -(start_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    start_ndc_pos.z() = 1.0f;
    Eigen::Vector3f end_ndc_pos;
    end_ndc_pos.x() = (end_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    end_ndc_pos.y() = -(end_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    end_ndc_pos.z() = 1.0f;
    float min_x = start_ndc_pos.x() < end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float max_x = start_ndc_pos.x() > end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float min_y = start_ndc_pos.y() < end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();
    float max_y = start_ndc_pos.y() > end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();

    Geometry::ViewField region =
        scene->getCamera()->getSelectedRegion(Eigen::Vector3f(min_x, min_y, 1.0), Eigen::Vector3f(max_x, max_y, 1.0));
    Geometry::SurfaceEdgeRelation relations;
    std::function<bool(Geometry::SurfaceRelationType)> filter = [](Geometry::SurfaceRelationType rel) {
        if (rel == Geometry::BELOW)
            return true;
        return false;
    };
    scene->regionSelect(region, relations, filter);
    int edge_size = relations.edge_id.size();
    for (int i = 0; i < edge_size; ++i) {
        int obj_id = scene->getObjectID(relations.names[i]);
        selected_edge_group[obj_id].insert(relations.edge_id[i]);
        VLogging.getLogger("ModelEditor").VDebug("selected edge id={}", relations.edge_id[i]);
    }
    return true;
}

bool MainEditorProxy::checkSelectedVertexRegion(const Eigen::Vector2f &start_pos, const Eigen::Vector2f &end_pos) {
    Eigen::Vector3f start_ndc_pos;
    start_ndc_pos.x() = (start_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    start_ndc_pos.y() = -(start_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    start_ndc_pos.z() = 1.0f;
    Eigen::Vector3f end_ndc_pos;
    end_ndc_pos.x() = (end_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    end_ndc_pos.y() = -(end_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    end_ndc_pos.z() = 1.0f;
    float min_x = start_ndc_pos.x() < end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float max_x = start_ndc_pos.x() > end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float min_y = start_ndc_pos.y() < end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();
    float max_y = start_ndc_pos.y() > end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();

    Geometry::ViewField region =
        scene->getCamera()->getSelectedRegion(Eigen::Vector3f(min_x, min_y, 1.0), Eigen::Vector3f(max_x, max_y, 1.0));
    Geometry::SurfaceVertexRelation relations;
    std::function<bool(Geometry::SurfaceRelationType)> filter = [](Geometry::SurfaceRelationType rel) {
        if (rel == Geometry::BELOW)
            return true;
        return false;
    };
    scene->regionSelect(region, relations, filter);
    int vertex_size = relations.vertex_id.size();
    for (int i = 0; i < vertex_size; ++i) {
        int obj_id = scene->getObjectID(relations.names[i]);
        selected_vertex_group[obj_id].insert(relations.vertex_id[i]);
        VLogging.getLogger("ModelEditor").VDebug("selected vertex id={}", relations.vertex_id[i]);
    }
    return true;
}

void MainEditorProxy::rollBack() {
    // BinaryDeserializer deserializer(memo.pop());
    // deserializer >> cur_state;
    // deserializer >> selected_obj_group;
    // deserializer >> selected_face_group;
    // deserializer >> selected_edge_group;
    // deserializer >> selected_vertex_group;
}

bool MainEditorProxy::robotSim() {
    // test convex
    // std::shared_ptr<Geometry::PolygonMesh> bunny =
    //     std::make_shared<Geometry::PolygonMesh>(vernon_base_dir + "models/bunny.obj");
    std::shared_ptr<Geometry::PolygonMesh> bunny =
        std::make_shared<Geometry::PolygonMesh>(vernon_base_dir + "robotics/models/littledog/meshes/body.obj");
    Geometry::QuickHull algo(bunny.get());
    std::shared_ptr<Geometry::PolygonMesh> mesh(algo.generate());
    // scene->AddObject(std::make_shared<Geometry::Sphere>());
    // scene->addObject(std::make_shared<Geometry::Cube>());
    // scene->addObject(mesh);

    // PhysicsEngine::PhysicsSimulator sim;
    // sim.setScene(scene.get());
    // float _time_step = 20.0f;
    // float ts = 0;
    // while (ts < 10000.0) {
    //     auto prev = std::chrono::steady_clock::now();
    //     sim.update();
    //     window->repaint();
    //     auto after = std::chrono::steady_clock::now();
    //     auto ms_prev = std::chrono::duration_cast<std::chrono::milliseconds>(prev.time_since_epoch());
    //     auto ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
    //     while (ms_after.count() - ms_prev.count() < _time_step) {
    //         after = std::chrono::steady_clock::now();
    //         ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
    //     }
    //     ts += _time_step;
    // }
    return true;
}

MainEditorProxy::~MainEditorProxy() { Render::MaterialLibrary::instance().clearMaterialLibrary(); }

} // namespace Vernon
