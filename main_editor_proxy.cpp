#include <QGridLayout>

#include "editor/main_editor_window.h"
#include "utils/gltf.h"

namespace Vernon {

MainEditorProxy::MainEditorProxy() : is_inited(false), memo(10), cur_state(ObjectEditMode) {
    scene.reset(new Scene());
    transition<const VernonVector2 &>(
        ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), ObjectEditMode,
        [this](const VernonVector2 &screen_pos) -> bool { return tryToSelectObject(screen_pos); })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return tryToSelectObject(screen_pos, true); })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // std::cout << "sel mouse left release=" << screen_pos << std::endl;
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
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
        .transition<const VernonVector2 &>(VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           VertexEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // highlight hit vertex
                                               return highlightHitVertex(screen_pos);
                                           })
        .transition<const VernonVector2 &>(
            VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return tryToSelectVertex(screen_pos); })
        .transition<const VernonVector2 &>(
            VertexEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return tryToSelectVertex(screen_pos, true); })
        .transition<const VernonVector2 &>(VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease),
                                           VertexEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // scale object and display coordinator
                                               std::cout << "vertex release" << std::endl;
                                               prev_cursor_pos = cur_cursor_pos;
                                               cur_cursor_pos = screen_pos;
                                               return checkSelectedVertexRegion(prev_cursor_pos, cur_cursor_pos);
                                           })
        .transition<const VernonVector2 &>(
            VertexEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress), VertexEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition<const VernonVector2 &>(
            VertexEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), VertexEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition<const VernonVector2 &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           EdgeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // highlight hit vertex
                                               return highlightHitEdge(screen_pos);
                                           })
        .transition<const VernonVector2 &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                           EdgeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "edge press" << std::endl;
                                               return tryToSelectEdge(screen_pos);
                                           })
        .transition<const VernonVector2 &>(
            EdgeEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), EdgeEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return tryToSelectEdge(screen_pos, true); })
        .transition<const VernonVector2 &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease),
                                           EdgeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // scale object and display coordinator
                                               std::cout << "edge release" << std::endl;
                                               prev_cursor_pos = cur_cursor_pos;
                                               cur_cursor_pos = screen_pos;
                                               return checkSelectedEdgeRegion(prev_cursor_pos, cur_cursor_pos);
                                           })
        .transition<const VernonVector2 &>(EdgeEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress),
                                           EdgeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               cur_cursor_pos = screen_pos;
                                               return true;
                                           })
        .transition<const VernonVector2 &>(
            EdgeEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), EdgeEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition<const VernonVector2 &>(FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           FaceEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // highlight hit vertex
                                               return highlightHitFace(screen_pos);
                                           })
        .transition<const VernonVector2 &>(FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                           FaceEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "face press" << std::endl;
                                               return tryToSelectFace(screen_pos);
                                           })
        .transition<const VernonVector2 &>(
            FaceEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), FaceEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return tryToSelectFace(screen_pos, true); })
        .transition<const VernonVector2 &>(FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease),
                                           FaceEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // scale object and display coordinator
                                               std::cout << "face release" << std::endl;
                                               prev_cursor_pos = cur_cursor_pos;
                                               cur_cursor_pos = screen_pos;
                                               return checkSelectedFaceRegion(prev_cursor_pos, cur_cursor_pos);
                                           })
        .transition<const VernonVector2 &>(FaceEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MousePress),
                                           FaceEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               cur_cursor_pos = screen_pos;
                                               return true;
                                           })
        .transition<const VernonVector2 &>(
            FaceEditMode, VernonMouseEvent(Qt::AltModifier, Qt::LeftButton, MouseMove), FaceEditMode,
            [this](const VernonVector2 &screen_pos) -> bool { return cameraRotateOrMove(screen_pos); })
        .transition<const VernonVector2 &>(StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MousePress),
                                           StrokeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "stroke mouse press=" << screen_pos << std::endl;
                                               VernonVector2 pos;
                                               pos.x() = (screen_pos.x() - (width() >> 1)) / (width() >> 1);
                                               pos.y() = -(screen_pos.y() - (height() >> 1)) / (height() >> 1);
                                               active_stroke->strokeSampling(pos);
                                               return true;
                                           })
        .transition<const VernonVector2 &>(StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove),
                                           StrokeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "stroke mouse move=" << screen_pos << std::endl;
                                               VernonVector2 pos;
                                               pos.x() = (screen_pos.x() - (width() >> 1)) / (width() >> 1);
                                               pos.y() = -(screen_pos.y() - (height() >> 1)) / (height() >> 1);
                                               active_stroke->strokeSampling(pos);
                                               return true;
                                           })
        .transition<const VernonVector2 &>(
            StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), StrokeEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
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
        .transition<const VernonVector2 &>(ObjectTransformMode,
                                           VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), ObjectEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // check whether hit coordinator
                                               cur_cursor_pos = screen_pos;
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), ObjectTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), ObjectTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), ObjectTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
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
        .transition<const VernonVector2 &>(VertexTransformMode,
                                           VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), VertexEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // check whether hit coordinator
                                               cur_cursor_pos = screen_pos;
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), VertexTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateVertex(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), VertexTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateVertex(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), VertexTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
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
        .transition<const VernonVector2 &>(EdgeTransformMode,
                                           VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), EdgeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // check whether hit coordinator
                                               cur_cursor_pos = screen_pos;
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), EdgeTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateEdge(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), EdgeTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateEdge(trans);
                return true;
            })
        .transition<const VernonVector2 &>(EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           EdgeTransformMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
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
        .transition<const VernonVector2 &>(FaceTransformMode,
                                           VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), FaceEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // check whether hit coordinator
                                               cur_cursor_pos = screen_pos;
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), FaceTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateFace(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), FaceTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                screen_offset.x() = screen_offset.x() / (window->width() >> 1);
                screen_offset.y() = -screen_offset.y() / (window->height() >> 1);
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_offset);
                updateFace(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), FaceTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                return coordinateHighlight(screen_pos);
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera left press" << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseMove), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // move camera focus as game players view
                return cameraFocusMove(screen_pos);
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::ControlModifier, Qt::LeftButton, MouseRelease), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera left release" << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::RightButton, MousePress), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera right press" << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::RightButton, MouseMove), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
                    scene->getCamera()->moveOnDirection(
                        Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
                }
                std::cout << "camera right move" << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::RightButton, MouseRelease), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                cur_cursor_pos = screen_pos;
                std::cout << "camera right release" << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(ObjectEditMode, VernonWheelEvent(), ObjectEditMode,
                                           [this](const VernonVector2 &delta) -> bool {
                                               // inactive coordinator
                                               return cameraViewScale(delta);
                                           })
        .transition<const VernonVector2 &>(VertexEditMode, VernonWheelEvent(), VertexEditMode,
                                           [this](const VernonVector2 &delta) -> bool {
                                               // inactive coordinator
                                               return cameraViewScale(delta);
                                           })
        .transition<const VernonVector2 &>(EdgeEditMode, VernonWheelEvent(), EdgeEditMode,
                                           [this](const VernonVector2 &delta) -> bool {
                                               // inactive coordinator
                                               return cameraViewScale(delta);
                                           })
        .transition<const VernonVector2 &>(FaceEditMode, VernonWheelEvent(), FaceEditMode,
                                           [this](const VernonVector2 &delta) -> bool {
                                               // inactive coordinator
                                               return cameraViewScale(delta);
                                           })
        .transition<const VernonVector2 &>(
            MultiCutMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), MultiCutMode,
            [this](const VernonVector2 &screen_pos) -> bool { return highlightHitPrimitive(screen_pos); })
        .transition<const VernonVector2 &>(
            MultiCutMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), MultiCutMode,
            [this](const VernonVector2 &screen_pos) -> bool { return processMultiCut(screen_pos); })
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
    float near = 0.1;
    float far = 1000.0f;
    float aspect = static_cast<float>(w) / h;
    Camera *default_camera = scene->getCamera("Default Viewer");
    dynamic_cast<PerspectiveCamera *>(default_camera)->setPerspective(45.0f, w, h, near, far);
    Camera *front_camera = scene->getCamera("Front Viewer");
    dynamic_cast<OrthographicCamera *>(front_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);
    Camera *back_camera = scene->getCamera("Back Viewer");
    dynamic_cast<OrthographicCamera *>(back_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);
    Camera *left_camera = scene->getCamera("Left Viewer");
    dynamic_cast<OrthographicCamera *>(left_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);
    Camera *right_camera = scene->getCamera("Right Viewer");
    dynamic_cast<OrthographicCamera *>(right_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);
    Camera *top_camera = scene->getCamera("Top Viewer");
    dynamic_cast<OrthographicCamera *>(top_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);
    Camera *bottom_camera = scene->getCamera("Bottom Viewer");
    dynamic_cast<OrthographicCamera *>(bottom_camera)->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);
}

void MainEditorProxy::switchEditMode(MainEditorState mode) { cur_state = mode; }

int MainEditorProxy::width() { return window->width(); }
int MainEditorProxy::height() { return window->height(); }

bool MainEditorProxy::tryToSelectObject(const VernonVector2 &screen_pos, bool increment) {
    std::cout << "mouse left press=" << screen_pos << std::endl;
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_obj_group.clear();
    int obj_id = checkObjectHit(screen_pos);
    if (obj_id == -1)
        return false;
    PolygonMesh *obj = std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id]).get();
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

bool MainEditorProxy::tryToSelectVertex(const VernonVector2 &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_vertex_group.clear();
    std::pair<int, int> v_id = checkVertexHit(screen_pos);
    std::cout << "o_id=" << v_id.first << ",v_id=" << v_id.second << std::endl;
    if (v_id.first == -1)
        return false;
    HalfEdgeVertex *vertex =
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[v_id.first])->getVertices()[v_id.second];
    updatePropertyWidget(*vertex);
    selected_vertex_group[v_id.first].insert(v_id.second);
    return true;
}

bool MainEditorProxy::tryToSelectEdge(const VernonVector2 &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_edge_group.clear();
    std::pair<int, uint64_t> e_id = checkEdgeHit(screen_pos);
    if (e_id.first == -1)
        return false;
    MeshEdge *edge =
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[e_id.first])->getUniqueEdges()[e_id.second];
    updatePropertyWidget(*edge);
    selected_edge_group[e_id.first].insert(e_id.second);
    return true;
}

bool MainEditorProxy::tryToSelectFace(const VernonVector2 &screen_pos, bool increment) {
    cur_cursor_pos = screen_pos;
    if (!increment)
        selected_face_group.clear();
    std::pair<int, int> f_id = checkFaceHit(screen_pos);
    if (f_id.first == -1)
        return false;
    HalfEdgeFace *face =
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[f_id.first])->getFaces()[f_id.second];
    updatePropertyWidget(*face);
    selected_face_group[f_id.first].insert(f_id.second);
    return true;
}

bool MainEditorProxy::packSelectedObject() {
    scene->packToGroup(selected_obj_group);
    return true;
}

bool MainEditorProxy::deleteSelectedObject() {
    for (auto &obj_id : selected_obj_group) {
        scene->deleteObject(scene->getObject(obj_id));
    }
    selected_obj_group.clear();
    return true;
}

bool MainEditorProxy::deleteSelectedVertex() {
    for (auto &vertex_group : selected_vertex_group) {
        int obj_id = vertex_group.first;
        for (auto &v_id : vertex_group.second) {
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->deleteVertex(v_id);
        }
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->meshFinalized();
    }
    selected_vertex_group.clear();
    return true;
}

bool MainEditorProxy::deleteSelectedEdge() {
    for (auto &edge_group : selected_edge_group) {
        int obj_id = edge_group.first;
        for (auto &e_id : edge_group.second) {
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->deleteEdge(e_id);
        }
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->meshFinalized();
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
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->deleteFace(f_id);
        }
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->meshFinalized();
    }
    selected_face_group.clear();
    return true;
}

bool MainEditorProxy::processMultiCut(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    bool clear_info = false;
    MeshVertexIntersection vertex_inter;
    scene->rayIntersect(ray, vertex_inter);
    if (vertex_inter.is_hit) {
        std::cout << "hit vertex: " << vertex_inter.vertex_id << std::endl;
        int obj_id = scene->getObjectID(vertex_inter.obj_name);
        highlight_vertex_group[obj_id].insert(vertex_inter.vertex_id);
        if (multcut_path_vertex_info.size())
            clear_info = true;
        multcut_path_vertex_info.emplace_back(std::pair<int, int>(0, vertex_inter.vertex_id));
        if (clear_info) {
            int u = multcut_path_vertex_info[multcut_path_vertex_info.size() - 2].second;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->addEdge(u, vertex_inter.vertex_id);
            multcut_path_vertex_info.clear();
            multcut_path_vertex_info.emplace_back(std::pair<int, int>(0, vertex_inter.vertex_id));
        }
        return true;
    }
    MeshEdgeIntersection edge_inter;
    scene->rayIntersect(ray, edge_inter);
    if (edge_inter.is_hit) {
        std::cout << "hit edge: " << edge_inter.edge_id << std::endl;
        int obj_id = scene->getObjectID(edge_inter.obj_name);
        highlight_edge_group[obj_id].insert(edge_inter.edge_id);
        if (multcut_path_vertex_info.size())
            clear_info = true;
        VernonVector3 hit_pos = ray.getHitPos(edge_inter.t);
        int v_id = std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))
                       ->addVertexOnEdge(edge_inter.edge_id, hit_pos);
        multcut_path_vertex_info.emplace_back(std::pair<int, int>(1, v_id));
        if (clear_info) {
            int u = multcut_path_vertex_info[multcut_path_vertex_info.size() - 2].second;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->addEdge(u, v_id);
            multcut_path_vertex_info.clear();
            multcut_path_vertex_info.emplace_back(std::pair<int, int>(1, v_id));
        }
        return true;
    }
    MeshFaceIntersection face_inter;
    scene->rayIntersect(ray, face_inter);
    if (face_inter.is_hit && multcut_path_vertex_info.size()) {
        std::cout << "hit face: " << face_inter.face_id << std::endl;
        int obj_id = scene->getObjectID(face_inter.obj_name);
        highlight_face_group[obj_id].insert(face_inter.face_id);
        VernonVector3 hit_pos = ray.getHitPos(face_inter.t);
        int v_id = std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))
                       ->addVertexOnFace(face_inter.face_id, hit_pos);
        multcut_path_vertex_info.emplace_back(std::pair<int, int>(2, v_id));
        int u = multcut_path_vertex_info[multcut_path_vertex_info.size() - 2].second;
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id))->addEdge(u, v_id, face_inter.face_id);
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
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
            ->mirrorOnPlane(PlaneSurface(VernonVector3::Zero(), VernonVector3(1.0, 0.0, 0.0)));
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateObject(const VernonMatrix4 &trans) {
    VernonVector3 centroid(VernonVector3::Zero());
    for (auto &obj_id : selected_obj_group) {
        int group_id = scene->getGroupID(obj_id);
        if (group_id == -1) {
            scene->getObjects()[obj_id]->primitiveTransform(trans);
        } else {
            scene->getObjectGroup()[group_id]->primitiveTransform(trans);
        }
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateVertex(const VernonMatrix4 &trans) {
    VernonVector3 centroid(VernonVector3::Zero());
    for (auto &vertex_group : selected_vertex_group) {
        int obj_id = vertex_group.first;
        for (auto &v_id : vertex_group.second) {
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->getVertices()[v_id]
                ->primitiveTransform(trans);
        }
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->meshUpdate();
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateEdge(const VernonMatrix4 &trans) {
    VernonVector3 centroid(VernonVector3::Zero());
    for (auto &edge_group : selected_edge_group) {
        int obj_id = edge_group.first;
        for (auto &e_id : edge_group.second) {
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->getUniqueEdges()[e_id]
                ->primitiveTransform(trans);
        }
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->meshUpdate();
    }
    scene->bvhRebuild();
}

void MainEditorProxy::updateFace(const VernonMatrix4 &trans) {
    VernonVector3 centroid(VernonVector3::Zero());
    for (auto &face_group : selected_face_group) {
        int obj_id = face_group.first;
        for (auto &f_id : face_group.second) {
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->getFaces()[f_id]
                ->primitiveTransform(trans);
        }
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->meshUpdate();
    }
    scene->bvhRebuild();
}

int MainEditorProxy::checkObjectHit(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    ObjectIntersection inter;
    scene->rayIntersect(ray, inter);
    printf("hit object : %d, %f\n", inter.is_hit, inter.t);
    if (!inter.is_hit)
        return -1;
    return scene->getObjectID(inter.obj_name);
}

std::pair<int, int> MainEditorProxy::checkVertexHit(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    MeshVertexIntersection inter;
    scene->rayIntersect(ray, inter);
    if (!inter.is_hit)
        return {-1, -1};
    return std::pair<int, int>(scene->getObjectID(inter.obj_name), inter.vertex_id);
}

std::pair<int, uint64_t> MainEditorProxy::checkEdgeHit(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    MeshEdgeIntersection inter;
    scene->rayIntersect(ray, inter);
    if (!inter.is_hit)
        return {-1, -1};
    return std::pair<int, uint64_t>(scene->getObjectID(inter.obj_name), inter.edge_id);
}

std::pair<int, int> MainEditorProxy::checkFaceHit(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    MeshFaceIntersection inter;
    scene->rayIntersect(ray, inter);
    if (!inter.is_hit)
        return std::pair<int, int>(-1, -1);
    return std::pair<int, int>(scene->getObjectID(inter.obj_name), inter.face_id);
}

void MainEditorProxy::checkCoordinatorHit(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    if (camera->type == ORTHOGRAPHIC_TYPE) {
        ray.position = position - camera->z_far * camera->direction;
        ray.direction = camera->direction;
    }
    coordinator->updateActiveComponent(ray);
}

void MainEditorProxy::loadObject(const std::string &filename) { scene->loadObject(filename); }

void MainEditorProxy::saveObject(const std::string &filename) {
    for (auto &obj_id : selected_obj_group) {
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->saveToFile(filename);
    }
}

void MainEditorProxy::createBasicObject(BasicObjectType type) {
    switch (type) {
    case MeshPlane: {
        shared_ptr<Plane> plane = make_shared<Plane>();
        scene->AddObject(plane);
        break;
    }
    case MeshCube: {
        shared_ptr<Cube> cube = make_shared<Cube>();
        scene->AddObject(cube);
        break;
    }
    case MeshSphere: {
        shared_ptr<Sphere> sphere = make_shared<Sphere>();
        sphere->generateShpere();
        scene->AddObject(sphere);
        break;
    }
    default:
        break;
    }
    updateSceneHierarchy();
}

void MainEditorProxy::setRenderMode(int mode) { scene->setRenderMode(mode); }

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
        std::shared_ptr<Plane> img_plane = std::make_shared<Plane>(filename);
        Eigen::Vector3f place_pos = 200 * camera->direction;
        Eigen::Vector3f target_normal = -camera->direction;
        float cos_theta = target_normal.dot(Eigen::Vector3f(0.0, 1.0, 0.0));
        Eigen::Vector3f axis = Eigen::Vector3f(0.0, 1.0, 0.0).cross(target_normal);
        if (camera->name == "Front Viewer") {
            // std::cout<<"front viewer" << std::endl;
            img_plane->primitiveRotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Right Viewer") {
            // std::cout<<"right viewer" << std::endl;
            img_plane->primitiveRotate(PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
            img_plane->primitiveRotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Back Viewer") {
            // std::cout<<"back viewer" << std::endl;
            img_plane->primitiveRotate(PI, Eigen::Vector3f(0.0, 1.0, 0.0));
            img_plane->primitiveRotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Left Viewer") {
            // std::cout<<"left viewer" << std::endl;
            img_plane->primitiveRotate(-PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
            img_plane->primitiveRotate(std::acos(cos_theta), axis);
        } else if (camera->name == "Bottom Viewer") {
            // std::cout<<"bottom viewer" << std::endl;
            img_plane->primitiveRotate(PI, Eigen::Vector3f(1.0, 0.0, 0.0));
        }
        img_plane->primitiveTranslate(place_pos);
        scene->AddObject(img_plane);
    }
}

void MainEditorProxy::setRenderOption(bool enable_GI) { scene->setRenderOption(enable_GI); }

void MainEditorProxy::smooth(int level, bool is_global_smooth) {
    for (auto &obj_id : selected_obj_group) {
        scene->getObjects()[obj_id]->smooth(level, is_global_smooth);
    }
}

void MainEditorProxy::applyMaterial() {}

void MainEditorProxy::resetMaterial() {}

void MainEditorProxy::applyPhysicalTrait() {}

void MainEditorProxy::resetPhysicalTrait() {}

void MainEditorProxy::updateSceneHierarchy() {
    for (auto &obj : scene->getObjects()) {
        std::cout << "obj name=" << obj.second->name << std::endl;
        std::unordered_map<int, HalfEdgeVertex *> &vertices =
            std::dynamic_pointer_cast<PolygonMesh>(obj.second)->getVertices();
        for (auto &vertex : vertices) {
            std::cout << "vertex name=" << vertex.second->name << std::endl;
        }
        std::unordered_map<uint64_t, MeshEdge *> &edges =
            std::dynamic_pointer_cast<PolygonMesh>(obj.second)->getUniqueEdges();
        for (auto &edge : edges) {
            std::cout << "edge name=" << edge.second->name << std::endl;
        }
        std::unordered_map<int, HalfEdgeFace *> &faces = std::dynamic_pointer_cast<PolygonMesh>(obj.second)->getFaces();
        for (auto &face : faces) {
            std::cout << "face name=" << face.second->name << std::endl;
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

void MainEditorProxy::initScene() {
    if (is_inited)
        return;
    scene->initScene();
    // initilized default materials
    MaterialLibrary::instance().initMaterialLibrary();
    // config render Pass
    std::vector<std::string> faces{
        vernon_base_dir + "models/cubemap/Skybox/skybox/right.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/left.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/top.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/bottom.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/front.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/back.jpg",
    };
    //    vector<std::string> faces{
    //        "models/cubemap/Skybox/posx.jpg",
    //        "models/cubemap/Skybox/negx.jpg",
    //        "models/cubemap/Skybox/posy.jpg",
    //        "models/cubemap/Skybox/negy.jpg",
    //        "models/cubemap/Skybox/posz.jpg",
    //        "models/cubemap/Skybox/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/Indoor/posx.jpg",
    //        "models/cubemap/Indoor/negx.jpg",
    //        "models/cubemap/Indoor/posy.jpg",
    //        "models/cubemap/Indoor/negy.jpg",
    //        "models/cubemap/Indoor/posz.jpg",
    //        "models/cubemap/Indoor/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/GraceCathedral/posx.jpg",
    //        "models/cubemap/GraceCathedral/negx.jpg",
    //        "models/cubemap/GraceCathedral/posy.jpg",
    //        "models/cubemap/GraceCathedral/negy.jpg",
    //        "models/cubemap/GraceCathedral/posz.jpg",
    //        "models/cubemap/GraceCathedral/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/CornellBox/posx.jpg",
    //        "models/cubemap/CornellBox/negx.jpg",
    //        "models/cubemap/CornellBox/posy.jpg",
    //        "models/cubemap/CornellBox/negy.jpg",
    //        "models/cubemap/CornellBox/posz.jpg",
    //        "models/cubemap/CornellBox/negz.jpg",
    //    };

    CascadedShadowMapPass *shadow_pass =
        scene->render_graph.buildPass<CascadedShadowMapPass, int, int, Scene *, int>(2048, 2048, scene.get(), 1);
    // GBufferPass *gbuffer_pass = scene->render_graph.buildPass<GBufferPass, GLuint, Scene
    // *>(shadow_pass->getShadowTexture(0), scene.get());
    scene->render_graph.buildPass<EnvironmentPass, Scene *>(scene.get());
    CustomedRenderPass *customed_pass = scene->render_graph.buildPass<CustomedRenderPass, Scene *>(scene.get());
    customed_pass->render_func = [this]() {
        for (auto &obj_id : selected_obj_group) {
            scene->getObjects()[obj_id]->renderSilhouette();
        }
        for (auto &v_group : selected_vertex_group) {
            int obj_id = v_group.first;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->hightlightVertices(v_group.second, Eigen::Vector3f(1.0f, 1.0f, 0.0f));
        }
        for (auto &e_group : selected_edge_group) {
            int obj_id = e_group.first;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->hightlightEdges(e_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f));
        }
        for (auto &f_group : selected_face_group) {
            int obj_id = f_group.first;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->hightlightFaces(f_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f));
        }
        for (auto &v_group : highlight_vertex_group) {
            int obj_id = v_group.first;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->hightlightVertices(v_group.second, Eigen::Vector3f(1.0f, 0.56f, 0.0f));
        }
        for (auto &e_group : highlight_edge_group) {
            int obj_id = e_group.first;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->hightlightEdges(e_group.second, Eigen::Vector3f(1.0, 0.0, 0.0));
        }
        for (auto &f_group : highlight_face_group) {
            int obj_id = f_group.first;
            std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                ->hightlightFaces(f_group.second, Eigen::Vector3f(1.0, 0.0, 0.0));
        }
    };
    // scene->render_graph.buildPass<CubeMapEnvironmentPass, const std::vector<std::string> &, Scene *>(faces,
    // scene.get());
    scene->render_graph.buildPass<ForwardRenderPass, Scene *>(scene.get());
    // default light
    //    Eigen::Vector3f pos(0, 80, 80);
    //    Eigen::Vector3f intensity(5000, 5000, 5000);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(intensity, lightDir, pos));
    // cave light
    //     Eigen::Vector3f pos(-0.45, 5.40507, 0.637043);
    //     Eigen::Vector3f radiance(20, 20, 20);
    //     Eigen::Vector3f lightDir(0.39048811, -0.89896828, 0.19843153);
    //     unique_ptr<DirectionalLight> default_light(
    //            new DirectionalLight(radiance, lightDir, pos));

    // pbr light
    Eigen::Vector3f pos(30, 30, 30);
    Eigen::Vector3f radiance(0.8, 0.8, 0.8);
    Eigen::Vector3f lightDir(-1, -1, -1);
    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));

    //    Eigen::Vector3f pos(0, 300, 300);
    //    Eigen::Vector3f intensity(10000, 10000, 10000);
    //    Eigen::Vector3f radiance(2, 2, 2);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    // spolt light
    //    unique_ptr<SpotLight> default_light(new SpotLight(Eigen::Vector3f(0, 300, 300),
    //                                                      Eigen::Vector3f(0, -1, -1),
    //                                                      Eigen::Vector3f(9000, 9000, 9000),
    //                                                      glm::cos(glm::radians(12.5f)),
    //                                                      glm::cos(glm::radians(17.5f))));
    // terrain light
    //    Eigen::Vector3f pos(0, 300, 300);
    //    Eigen::Vector3f radiance(5, 5, 5);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    scene->AddLight(std::move(default_light));
    float near = 0.1;
    float far = 1000.0f;
    float aspect = static_cast<float>(width()) / height();
    // default camera
    std::unique_ptr<PerspectiveCamera> default_camera =
        std::make_unique<PerspectiveCamera>(Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero());
    default_camera->setPerspective(45.0f, width(), height(), near, far);

    std::unique_ptr<OrthographicCamera> front_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, 500.0f), Eigen::Vector3f::Zero());
    front_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);

    std::unique_ptr<OrthographicCamera> back_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, -500.0f), Eigen::Vector3f::Zero());
    back_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);

    std::unique_ptr<OrthographicCamera> left_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(-500.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    left_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);

    std::unique_ptr<OrthographicCamera> right_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(500.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    right_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);

    std::unique_ptr<OrthographicCamera> top_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, 500.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, -1.0));
    top_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);

    std::unique_ptr<OrthographicCamera> bottom_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, -500.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, 1.0));
    bottom_viewer->setOrth(-2.0 * aspect, 2.0 * aspect, -2.0, 2.0, near, far);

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
    VernonTimer::sceneStartup();
    is_inited = true;
}

void MainEditorProxy::render() {
    auto begin = std::chrono::steady_clock::now();
    auto begin_ms = chrono::duration_cast<chrono::milliseconds>(begin.time_since_epoch());
    glClearColor(0.4f, 0.4f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_PROGRAM_POINT_SIZE);
    scene->render();

    if (active_stroke)
        active_stroke->strokeDisplay();
    bool transform_mode = cur_state == ObjectTransformMode || cur_state == VertexTransformMode ||
                          cur_state == EdgeTransformMode || cur_state == FaceTransformMode;
    if (coordinator && transform_mode) {
        coordinator->render();
    }

    auto end = std::chrono::steady_clock::now();
    auto end_ms = chrono::duration_cast<chrono::milliseconds>(end.time_since_epoch());
    // printf("fps=%f\n", 1000.0 / (end_ms.count() - begin_ms.count()));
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
        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
            ->subdivision(CATNULLCLARK_SUBDIVISION, level);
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
        VERNON_LOG(WARNING) << "unknown stroke type" << endl;
        break;
    }
}

bool MainEditorProxy::setupObjectCoordinate(CoordinateMode mode) {
    if (selected_obj_group.size()) {
        int size = 0;
        unordered_set<int> group_ids;
        for (auto &obj_id : selected_obj_group) {
            group_ids.insert(scene->getGroupID(obj_id));
        }
        Transform *transform = nullptr;
        // select a group
        std::cout << "group id size=" << group_ids.size() << std::endl;
        if (group_ids.size() == 1 && *(group_ids.begin()) != -1) {
            int group_id = *(group_ids.begin());
            transform = scene->getObjectGroup()[group_id]->getCurrenTransform();
        } else { // select mixed items, maybe objects or groups or both
            tmp_primitive_group.reset(new PrimitiveGroup<Primitive>());
            for (auto &obj_id : selected_obj_group) {
                tmp_primitive_group->packIntoGroup(scene->getObjects()[obj_id].get());
            }
            transform = tmp_primitive_group->getCurrenTransform();
        }
        std::cout << "mode=" << mode << ", origin=" << transform->origin << std::endl;
        coordinator->setTransform(transform);
        coordinator->switchComponentMode(mode);
        return true;
    }
    return false;
}

bool MainEditorProxy::setupVertexCoordinate(CoordinateMode mode) {
    if (selected_vertex_group.size()) {
        int size = 0;
        VernonVector3 centroid(VernonVector3::Zero());
        Transform *transform = nullptr;
        if (selected_vertex_group.size() == 1 && selected_vertex_group.begin()->second.size() == 1) {
            // select one vertex on one object
            int obj_id = selected_vertex_group.begin()->first;
            int v_id = *(selected_vertex_group.begin()->second.begin());
            transform = std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                            ->getVertices()[v_id]
                            ->getCurrenTransform();
        } else {
            // select multiple object or multiple vertices
            tmp_primitive_group.reset(new PrimitiveGroup<Primitive>());
            for (auto &vertex_group : selected_vertex_group) {
                int obj_id = vertex_group.first;
                for (auto &v_id : vertex_group.second) {
                    tmp_primitive_group->packIntoGroup(
                        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->getVertices()[v_id]);
                }
            }
            transform = tmp_primitive_group->getCurrenTransform();
        }
        std::cout << "mode=" << mode << ", origin=" << transform->origin << std::endl;
        coordinator->setTransform(transform);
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
        VernonVector3 centroid(VernonVector3::Zero());
        Transform *transform = nullptr;
        if (selected_edge_group.size() == 1 && selected_edge_group.begin()->second.size() == 1) {
            // select one edge on one object
            int obj_id = selected_edge_group.begin()->first;
            uint64_t e_id = *(selected_edge_group.begin()->second.begin());
            transform = std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                            ->getUniqueEdges()[e_id]
                            ->getCurrenTransform();
        } else {
            // select multiple object or multiple edges
            tmp_primitive_group.reset(new PrimitiveGroup<Primitive>());
            for (auto &edge_group : selected_edge_group) {
                int obj_id = edge_group.first;
                for (auto &e_id : edge_group.second) {
                    tmp_primitive_group->packIntoGroup(
                        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->getUniqueEdges()[e_id]);
                }
            }
            transform = tmp_primitive_group->getCurrenTransform();
        }
        std::cout << "mode=" << mode << ", origin=" << transform->origin << std::endl;
        coordinator->setTransform(transform);
        coordinator->switchComponentMode(mode);
        return true;
    }
    return false;
}

bool MainEditorProxy::setupFaceCoordinate(CoordinateMode mode) {
    if (selected_face_group.size()) {
        int size = 0;
        VernonVector3 centroid(VernonVector3::Zero());
        Transform *transform = nullptr;
        if (selected_face_group.size() == 1 && selected_face_group.begin()->second.size() == 1) {
            // select one face on one object
            int obj_id = selected_face_group.begin()->first;
            int f_id = *(selected_face_group.begin()->second.begin());
            transform = std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])
                            ->getFaces()[f_id]
                            ->getCurrenTransform();
        } else {
            // select multiple object or multiple faces
            tmp_primitive_group.reset(new PrimitiveGroup<Primitive>());
            for (auto &face_group : selected_face_group) {
                int obj_id = face_group.first;
                for (auto &f_id : face_group.second) {
                    tmp_primitive_group->packIntoGroup(
                        std::dynamic_pointer_cast<PolygonMesh>(scene->getObjects()[obj_id])->getFaces()[f_id]);
                }
            }
            transform = tmp_primitive_group->getCurrenTransform();
        }
        std::cout << "mode=" << mode << ", origin=" << transform->origin << std::endl;
        coordinator->setTransform(transform);
        coordinator->switchComponentMode(mode);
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
    Vector3f move_vec(0.0, 0.0, 0.0);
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
    //    light_transport_coeff.clear();
    //    for (auto &obj : objects) {
    //        vector<Vector3f> normals;
    //        vector<Vector3f> vertex;
    //        obj->get_mesh()->getNormal(normals);
    //        obj->get_mesh()->getVertex(vertex);
    //        light_transport_coeff[obj->get_mesh()] =
    //        prt.evalLightTransport(normals, vertex, camera.position);
    //    }

    return true;
}

bool MainEditorProxy::cameraRotateOrMove(const VernonVector2 &screen_pos) {
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
    if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
        scene->getCamera()->rotateView(Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
    } else if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
        scene->getCamera()->moveOnPlane(Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
    }
    return true;
}

bool MainEditorProxy::cameraFocusMove(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    prev_cursor_pos = cur_cursor_pos;
    cur_cursor_pos = screen_pos;
    if (camera->type == PERSPECTIVE_TYPE) {
        VernonVector2 offset = cur_cursor_pos - prev_cursor_pos;
        Vector2f move(offset.x() / window->width(), -offset.y() / window->height());
        if (move.norm() < 1e-6)
            return true;
        // rotate camera focus and also up vector to cross PI / 2 boundry
        Vector3f move_vec = (-move.x() * camera->u + move.y() * camera->v).normalized();
        Vector3f prev_dir = camera->direction;
        float radius = (camera->focus - camera->position).norm();
        Vector3f focus_offset = radius * (-move.x() * camera->u + move.y() * camera->v);
        Vector3f axis = prev_dir.cross(move_vec);
        float cos_theta = std::cos(move.norm());
        float sin_theta = std::sin(move.norm());
        // camera->up = rotateWithAxis(camera->up, axis, sin_theta, cos_theta);
        camera->direction = rotateWithAxis(camera->direction, axis, sin_theta, cos_theta);
        camera->focus = camera->position + camera->direction * radius;
        camera->rotation.setIdentity();
        camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
        camera->u = camera->v.cross(camera->direction);
        camera->updateViewMatrix();
        /*Vector3f axis = camera->u;
        camera->up = rotateWithAxis(camera->up, axis, std::sin(move.y()), std::cos(move.y()));
        camera->direction = (camera->focus + focus_offset - camera->position).normalized();
        camera->focus = camera->position + camera->direction * radius;
        camera->rotation.setIdentity();
        camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
        camera->u = camera->v.cross(camera->direction);
        camera->updateViewMatrix();*/
    }
    return true;
}

bool MainEditorProxy::cameraViewScale(const VernonVector2 &delta) {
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
    std::cout << "wheel move" << std::endl;
    return true;
}

bool MainEditorProxy::coordinateHighlight(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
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
        scene->setRenderMode(ENABLE_FACE);
        break;
    case VertexEditMode:
        scene->setRenderMode(ENABLE_VERTEX | ENABLE_EDGE | ENABLE_FACE);
        break;
    case EdgeEditMode:
        scene->setRenderMode(ENABLE_EDGE | ENABLE_FACE);
        break;
    case FaceEditMode:
        scene->setRenderMode(ENABLE_EDGE | ENABLE_FACE);
        break;
    default:
        break;
    }
}
bool MainEditorProxy::highlightHitPrimitive(const VernonVector2 &screen_pos) {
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

bool MainEditorProxy::highlightHitVertex(const VernonVector2 &screen_pos) {
    highlight_vertex_group.clear();
    std::pair<int, int> v_id = checkVertexHit(screen_pos);
    if (v_id.first == -1)
        return false;
    highlight_vertex_group[v_id.first].insert(v_id.second);
    return true;
}

bool MainEditorProxy::highlightHitEdge(const VernonVector2 &screen_pos) {
    highlight_edge_group.clear();
    std::pair<int, uint64_t> e_id = checkEdgeHit(screen_pos);
    if (e_id.first == -1)
        return false;
    highlight_edge_group[e_id.first].insert(e_id.second);
    return true;
}

bool MainEditorProxy::highlightHitFace(const VernonVector2 &screen_pos) {
    highlight_face_group.clear();
    std::pair<int, int> f_id = checkFaceHit(screen_pos);
    if (f_id.first == -1)
        return false;
    highlight_face_group[f_id.first].insert(f_id.second);
    return true;
}

bool MainEditorProxy::checkSelectedFaceRegion(const VernonVector2 &start_pos, const VernonVector2 &end_pos) {
    VernonVector3 start_ndc_pos;
    start_ndc_pos.x() = (start_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    start_ndc_pos.y() = -(start_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    start_ndc_pos.z() = 1.0f;
    VernonVector3 end_ndc_pos;
    end_ndc_pos.x() = (end_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    end_ndc_pos.y() = -(end_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    end_ndc_pos.z() = 1.0f;
    float min_x = start_ndc_pos.x() < end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float max_x = start_ndc_pos.x() > end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float min_y = start_ndc_pos.y() < end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();
    float max_y = start_ndc_pos.y() > end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();

    ViewField region =
        scene->getCamera()->getSelectedRegion(VernonVector3(min_x, min_y, 1.0), VernonVector3(max_x, max_y, 1.0));
    SurfaceFaceRelation relations;
    std::function<bool(SurfaceRelationType)> filter = [](SurfaceRelationType rel) {
        if (rel == BELOW)
            return true;
        return false;
    };
    scene->regionSelect(region, relations, filter);
    int face_size = relations.face_id.size();
    std::cout << "select face size=" << face_size << std::endl;
    for (int i = 0; i < face_size; ++i) {
        int obj_id = scene->getObjectID(relations.obj_name[i]);
        selected_face_group[obj_id].insert(relations.face_id[i]);
        std::cout << "face id=" << relations.face_id[i] << std::endl;
    }
    return true;
}

bool MainEditorProxy::checkSelectedEdgeRegion(const VernonVector2 &start_pos, const VernonVector2 &end_pos) {
    VernonVector3 start_ndc_pos;
    start_ndc_pos.x() = (start_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    start_ndc_pos.y() = -(start_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    start_ndc_pos.z() = 1.0f;
    VernonVector3 end_ndc_pos;
    end_ndc_pos.x() = (end_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    end_ndc_pos.y() = -(end_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    end_ndc_pos.z() = 1.0f;
    float min_x = start_ndc_pos.x() < end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float max_x = start_ndc_pos.x() > end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float min_y = start_ndc_pos.y() < end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();
    float max_y = start_ndc_pos.y() > end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();

    ViewField region =
        scene->getCamera()->getSelectedRegion(VernonVector3(min_x, min_y, 1.0), VernonVector3(max_x, max_y, 1.0));
    SurfaceEdgeRelation relations;
    std::function<bool(SurfaceRelationType)> filter = [](SurfaceRelationType rel) {
        if (rel == BELOW)
            return true;
        return false;
    };
    scene->regionSelect(region, relations, filter);
    int edge_size = relations.edge_id.size();
    std::cout << "select edge size=" << edge_size << std::endl;
    for (int i = 0; i < edge_size; ++i) {
        int obj_id = scene->getObjectID(relations.obj_name[i]);
        selected_edge_group[obj_id].insert(relations.edge_id[i]);
        std::cout << "edge id=" << relations.edge_id[i] << std::endl;
    }
    return true;
}

bool MainEditorProxy::checkSelectedVertexRegion(const VernonVector2 &start_pos, const VernonVector2 &end_pos) {
    VernonVector3 start_ndc_pos;
    start_ndc_pos.x() = (start_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    start_ndc_pos.y() = -(start_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    start_ndc_pos.z() = 1.0f;
    VernonVector3 end_ndc_pos;
    end_ndc_pos.x() = (end_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    end_ndc_pos.y() = -(end_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    end_ndc_pos.z() = 1.0f;
    float min_x = start_ndc_pos.x() < end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float max_x = start_ndc_pos.x() > end_ndc_pos.x() ? start_ndc_pos.x() : end_ndc_pos.x();
    float min_y = start_ndc_pos.y() < end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();
    float max_y = start_ndc_pos.y() > end_ndc_pos.y() ? start_ndc_pos.y() : end_ndc_pos.y();

    ViewField region =
        scene->getCamera()->getSelectedRegion(VernonVector3(min_x, min_y, 1.0), VernonVector3(max_x, max_y, 1.0));
    SurfaceVertexRelation relations;
    std::function<bool(SurfaceRelationType)> filter = [](SurfaceRelationType rel) {
        if (rel == BELOW)
            return true;
        return false;
    };
    scene->regionSelect(region, relations, filter);
    int vertex_size = relations.vertex_id.size();
    std::cout << "select vertex size=" << vertex_size << std::endl;
    for (int i = 0; i < vertex_size; ++i) {
        int obj_id = scene->getObjectID(relations.obj_name[i]);
        selected_vertex_group[obj_id].insert(relations.vertex_id[i]);
        std::cout << "vertex id=" << relations.vertex_id[i] << std::endl;
    }
    return true;
}

void MainEditorProxy::rollBack() {
    //    BinaryDeserializer deserializer(memo.pop());
    //    deserializer >> cur_state;
    //    deserializer >> selected_obj_group;
    //    deserializer >> selected_face_group;
    //    deserializer >> selected_edge_group;
    //    deserializer >> selected_vertex_group;
}

MainEditorProxy::~MainEditorProxy() { MaterialLibrary::instance().clearMaterialLibrary(); }

} // namespace Vernon
