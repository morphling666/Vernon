#include "main_editor_proxy.h"
#include "utils/gltf.h"

namespace Vernon {

MainEditorProxy::MainEditorProxy(QOpenGLWidget *w) : window(w), memo(10), cur_state(ObjectEditMode) {
    scene.reset(new Scene(w));
    transition<const VernonVector2 &>(ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                      ObjectEditMode,
                                      [this](const VernonVector2 &screen_pos) -> bool {
                                          std::cout << "mouse left press=" << screen_pos << std::endl;
                                          cur_cursor_pos = screen_pos;
                                          selected_obj_group.clear();
                                          int group_id = checkObjectHit(screen_pos);
                                          if (group_id == -1)
                                              return false;
                                          selected_obj_group.insert(group_id);
                                          return true;
                                      })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                int group_id = checkObjectHit(screen_pos);
                if (group_id == -1)
                    return false;
                selected_obj_group.insert(group_id);
                return true;
            })
        .transition<const VernonVector2 &>(ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove),
                                           ObjectEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "sel mouse left release=" << screen_pos << std::endl;
                                               prev_cursor_pos = cur_cursor_pos;
                                               cur_cursor_pos = screen_pos;
                                               VernonVector2 screen_offset = cur_cursor_pos - prev_cursor_pos;
                                               if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
                                                   scene->getCamera()->moveOnDirection(Eigen::Vector2f(
                                                       screen_offset.x() / width(), -screen_offset.y() / height()));
                                               }
                                               return true;
                                           })
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), ObjectEditMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                std::cout << "sel mouse left release=" << screen_pos << std::endl;
                cur_cursor_pos = screen_pos;
                return true;
            })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // translate object and display coordinator
                        if (selected_obj_group.size()) {
                            int size = 0;
                            VernonVector3 centroid(VernonVector3::Zero());
                            for (auto &g_id : selected_obj_group) {
                                std::unordered_set<int> &obj_id = scene->getObjectInGroup(g_id);
                                size += obj_id.size();
                                for (auto &o_id : obj_id) {
                                    centroid += scene->getObjects()[o_id]->centroid;
                                }
                            }
                            centroid /= size;
                            coordinator->updateOrigin(centroid);
                            coordinator->switchComponentMode(MOVE_MODE);
                            return true;
                        }
                        return false;
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // rotate object and display coordinator
                        if (selected_obj_group.size()) {
                            int size = 0;
                            VernonVector3 centroid(VernonVector3::Zero());
                            for (auto &g_id : selected_obj_group) {
                                std::unordered_set<int> &obj_id = scene->getObjectInGroup(g_id);
                                size += obj_id.size();
                                for (auto &o_id : obj_id) {
                                    centroid += scene->getObjects()[o_id]->centroid;
                                }
                            }
                            centroid /= size;
                            coordinator->updateOrigin(centroid);
                            coordinator->switchComponentMode(ROTATE_MODE);
                            return true;
                        }
                        return false;
                    })
        .transition(ObjectEditMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        if (selected_obj_group.size()) {
                            int size = 0;
                            VernonVector3 centroid(VernonVector3::Zero());
                            for (auto &g_id : selected_obj_group) {
                                std::unordered_set<int> &obj_id = scene->getObjectInGroup(g_id);
                                size += obj_id.size();
                                for (auto &o_id : obj_id) {
                                    centroid += scene->getObjects()[o_id]->centroid;
                                }
                            }
                            centroid /= size;
                            coordinator->updateOrigin(centroid);
                            coordinator->switchComponentMode(SCALE_MODE);
                            return true;
                        }
                        return false;
                    })
        .transition<const VernonVector2 &>(VertexEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                           VertexEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "sel mouse move=" << screen_pos << std::endl;
                                               selected_vertex_group.clear();
                                               std::pair<int, int> v_id = checkVertexHit(screen_pos);
                                               if (v_id.first == -1)
                                                   return false;
                                               selected_vertex_group[v_id.first].insert(v_id.second);
                                               return true;
                                           })
        .transition<const VernonVector2 &>(EdgeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                           EdgeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "sel mouse move=" << screen_pos << std::endl;
                                               selected_edge_group.clear();
                                               std::pair<int, int> e_id = checkEdgeHit(screen_pos);
                                               if (e_id.first == -1)
                                                   return false;
                                               selected_edge_group[e_id.first].insert(e_id.second);
                                               return true;
                                           })
        .transition<const VernonVector2 &>(FaceEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                           FaceEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "sel mouse move=" << screen_pos << std::endl;
                                               selected_face_group.clear();
                                               std::pair<int, int> f_id = checkFaceHit(screen_pos);
                                               if (f_id.first == -1)
                                                   return false;
                                               selected_face_group[f_id.first].insert(f_id.second);
                                               return true;
                                           })
        .transition<const VernonVector2 &>(StrokeEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           StrokeEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "stroke mouse move=" << screen_pos << std::endl;
                                               return true;
                                           })
        .transition(ObjectTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(MOVE_MODE);
                        return true;
                    })
        .transition(ObjectTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(ROTATE_MODE);
                        return false;
                    })
        .transition(ObjectTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), ObjectTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(SCALE_MODE);
                        return false;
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
                if (coordinator) {
                    Camera *camera = scene->getCamera();
                    VernonVector3 ndc_pos;
                    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
                    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
                    ndc_pos.z() = 1.0f;
                    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
                    Vector3f dir = (position - camera->position).normalized();

                    Ray3f ray(camera->position, dir);
                    coordinator->highlightHitComponent(ray);
                }
                return true;
            })
        .transition(VertexTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_T, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(MOVE_MODE);
                        return true;
                    })
        .transition(VertexTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_R, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(ROTATE_MODE);
                        return false;
                    })
        .transition(VertexTransformMode, VernonKeyboardEvent(Qt::NoModifier, Qt::Key_F, KeyPress), VertexTransformMode,
                    [this]() -> bool {
                        // scale object and display coordinator
                        coordinator->switchComponentMode(SCALE_MODE);
                        return false;
                    })
        .transition<const VernonVector2 &>(VertexTransformMode,
                                           VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress), VertexEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               // check whether hit coordinator
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), VertexTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_pos);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), VertexTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_pos);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            VertexTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), VertexTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                if (coordinator) {
                    Camera *camera = scene->getCamera();
                    VernonVector3 ndc_pos;
                    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
                    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
                    ndc_pos.z() = 1.0f;
                    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
                    Vector3f dir = (position - camera->position).normalized();

                    Ray3f ray(camera->position, dir);
                    coordinator->highlightHitComponent(ray);
                }
                return true;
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
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), EdgeTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_pos);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), EdgeTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_pos);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            EdgeTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), EdgeTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                if (coordinator) {
                    Camera *camera = scene->getCamera();
                    VernonVector3 ndc_pos;
                    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
                    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
                    ndc_pos.z() = 1.0f;
                    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
                    Vector3f dir = (position - camera->position).normalized();

                    Ray3f ray(camera->position, dir);
                    coordinator->highlightHitComponent(ray);
                }
                return true;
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
                                               checkCoordinatorHit(screen_pos);
                                               if (coordinator->active_component == COMPONENT_NONE)
                                                   return true;
                                               return false;
                                           })
        .transition<const VernonVector2 &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseMove), FaceTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // transform obj
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_pos);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), FaceTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                Eigen::Matrix4f trans = coordinator->updatePosition(screen_pos);
                updateObject(trans);
                return true;
            })
        .transition<const VernonVector2 &>(
            FaceTransformMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove), FaceTransformMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                // inactive coordinator
                if (coordinator) {
                    Camera *camera = scene->getCamera();
                    VernonVector3 ndc_pos;
                    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
                    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
                    ndc_pos.z() = 1.0f;
                    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
                    Vector3f dir = (position - camera->position).normalized();

                    Ray3f ray(camera->position, dir);
                    coordinator->highlightHitComponent(ray);
                }
                return true;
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
                // inactive coordinator
                Camera *camera = scene->getCamera();
                prev_cursor_pos = cur_cursor_pos;
                cur_cursor_pos = screen_pos;
                VernonVector2 offset = cur_cursor_pos - prev_cursor_pos;
                Vector2f move(offset.x() / window->width(), -offset.y() / window->height());
                if (move.norm() < 1e-6)
                    return true;
                // rotate camera focus and also up vector to cross PI / 2 boundry
                Vector3f prev_dir = camera->direction;
                float radius = (camera->focus - camera->position).norm();
                Vector3f focus_offset = radius * (-move.x() * camera->u + move.y() * camera->v);
                // Vector3f axis = prev_dir.cross(focus_offset);
                // active_camera->rotate(move.norm(), axis);
                // active_camera->updateViewMatrix();
                Vector3f axis = camera->u;
                camera->up = rotateWithAxis(camera->up, axis, std::sin(move.y()), std::cos(move.y()));
                camera->direction = (camera->focus + focus_offset - camera->position).normalized();
                camera->focus = camera->position + camera->direction * radius;
                camera->rotation.setIdentity();
                camera->v = (camera->up - camera->up.dot(camera->direction) * camera->direction).normalized();
                camera->u = camera->v.cross(camera->direction);
                camera->updateViewMatrix();
                std::cout << "camera left move" << std::endl;
                return true;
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
                    scene->getCamera()->rotateView(
                        Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
                } else if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
                    scene->getCamera()->moveOnPlane(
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
        .transition<const VernonVector2 &>(
            ObjectEditMode, VernonWheelEvent(), ObjectEditMode, [this](const VernonVector2 &delta) -> bool {
                // inactive coordinator
                Camera *camera = scene->getCamera();
                if (camera->type == ORTHOGRAPHIC_TYPE) {
                    float scale_factor = 1.0;
                    scale_factor = 1.0 + delta.y() / 1000.0;
                    if (scale_factor <= 0.1)
                        scale_factor = 0.1;
                    camera->setScaleFactor(scale_factor);
                } else if (camera->type == PERSPECTIVE_TYPE) { // move on xOy plane of camera
                    camera->moveOnPlane(Eigen::Vector2f(delta.x() / window->width(), delta.y() / window->height()));
                }
                std::cout << "wheel move" << std::endl;
                return true;
            });
}

void MainEditorProxy::setProxy(QOpenGLWidget *w) {
    window = w;
    scene.reset(new Scene(w));
}

void MainEditorProxy::switchEditMode(MainEditorState mode) { cur_state = mode; }

void MainEditorProxy::updateObject(const VernonMatrix4 &trans) {
    VernonVector3 centroid(VernonVector3::Zero());
    for (auto &g_id : selected_obj_group) {
        std::unordered_set<int> &obj_id = scene->getObjectInGroup(g_id);
        for (auto &o_id : obj_id) {
            scene->getObjects()[o_id]->primitiveTransform(trans);
        }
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
    ObjectIntersection inter;
    scene->rayIntersect(ray, inter);
    printf("hit object : %d, %f\n", inter.is_hit, inter.t);
    if (!inter.is_hit)
        return -1;
    return scene->getGroupID(inter.obj_name);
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
    MeshVertexIntersection inter;
    scene->rayIntersect(ray, inter);
    if (!inter.is_hit)
        return {-1, -1};
    return std::pair<int, int>(scene->getGroupID(inter.obj_name), inter.vertex_id);
}

std::pair<int, int> MainEditorProxy::checkEdgeHit(const VernonVector2 &screen_pos) {
    Camera *camera = scene->getCamera();
    VernonVector3 ndc_pos;
    ndc_pos.x() = (screen_pos.x() - (window->width() >> 1)) / (window->width() >> 1);
    ndc_pos.y() = -(screen_pos.y() - (window->height() >> 1)) / (window->height() >> 1);
    ndc_pos.z() = 1.0f;
    VernonVector3 position = camera->NDCSpaceToWorldSpace(ndc_pos);
    Vector3f dir = (position - camera->position).normalized();

    Ray3f ray(camera->position, dir);
    MeshEdgeIntersection inter;
    scene->rayIntersect(ray, inter);
    if (!inter.is_hit)
        return {-1, -1};
    return std::pair<int, int>(scene->getGroupID(inter.obj_name), 0);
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
    MeshFaceIntersection inter;
    scene->rayIntersect(ray, inter);
    if (!inter.is_hit)
        return std::pair<int, int>(-1, -1);
    return std::pair<int, int>(scene->getGroupID(inter.obj_name), inter.face_id);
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
    coordinator->updateActiveComponent(ray);
}

void MainEditorProxy::loadObject(const std::string &filename) { scene->loadObject(filename); }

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
}

void MainEditorProxy::setRenderMode(int mode) { scene->setRenderMode(mode); }
void MainEditorProxy::reconstructObject(const std::string &filename) { scene->loadObject(filename, POINTS_CLOUD); }

void MainEditorProxy::loadGLTF(const std::string &filename) {
    GLTF gltf;
    // gltf.loadGLTF(filename);
    gltf.addToScene(scene.get());
}

void MainEditorProxy::updateSceneHierarchy() {}

void MainEditorProxy::initScene() {
    scene->initScene();
    // initilized default materials
    MaterialFactory::initMaterialFactory();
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
    //    Eigen::Vector3f pos(30, 30, 30);
    //    Eigen::Vector3f radiance(100, 100, 100);
    //    Eigen::Vector3f lightDir(-1, -1, -1);
    //    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));

    Eigen::Vector3f pos(0, 300, 300);
    Eigen::Vector3f intensity(10000, 10000, 10000);
    Eigen::Vector3f radiance(2, 2, 2);
    Eigen::Vector3f lightDir(0, -1, -1);
    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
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
    // default camera
    std::unique_ptr<PerspectiveCamera> default_camera =
        std::make_unique<PerspectiveCamera>(Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero());
    default_camera->setPerspective(45.0f, width(), height(), near, far);

    std::unique_ptr<OrthographicCamera> front_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, 1000.0f), Eigen::Vector3f::Zero());
    front_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> back_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, -1000.0f), Eigen::Vector3f::Zero());
    back_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> left_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(-1000.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    left_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> right_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(1000.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    right_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> top_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, 1000.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, -1.0));
    top_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> bottom_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, -1000.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, 1.0));
    bottom_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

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
}

void MainEditorProxy::render() {
    auto begin = std::chrono::steady_clock::now();
    auto begin_ms = chrono::duration_cast<chrono::milliseconds>(begin.time_since_epoch());
    glClearColor(0.8f, 0.8f, 0.8f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    scene->render();
    if (selected_obj_group.size()) {
        for (auto &g_id : selected_obj_group) {
            std::unordered_set<int> &obj_id = scene->getObjectInGroup(g_id);
            for (auto &o_id : obj_id) {
                scene->getObjects()[o_id]->renderSilhouette();
            }
        }
    }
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

void MainEditorProxy::rollBack() {
    //    BinaryDeserializer deserializer(memo.pop());
    //    deserializer >> cur_state;
    //    deserializer >> selected_obj_group;
    //    deserializer >> selected_face_group;
    //    deserializer >> selected_edge_group;
    //    deserializer >> selected_vertex_group;
}

MainEditorProxy::~MainEditorProxy() {}

} // namespace Vernon
