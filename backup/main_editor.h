#ifndef MAIN_EDITOR_H
#define MAIN_EDITOR_H

#include "material_editor/material_editor.h"
#include "object_hierarchy.h"
#include <QMainWindow>

QT_BEGIN_NAMESPACE
namespace Ui {
class MainEditor;
}
QT_END_NAMESPACE

class MainEditor : public QMainWindow {
    Q_OBJECT
public:
    MainEditor(QWidget *parent = nullptr);
    ~MainEditor();
    MaterialEditor *material_editor;

private:
    void updateHierarchy();
    PrimitiveHierarchy *hierarchy;
    Ui::MainEditor *ui;
public slots:
    void set_mesh();
    void reconstruct_mesh();
    void load_gltf();
    void get_uvmap();
    void set_delaunay();
    void set_voronoi();
    void set_points_count();
    void set_smooth_level();
    void set_subdivision_level();
    void set_level_of_detail();
    void generate_sphere();
    void generate_cube();
    void generate_curve();
    void generate_plane();
    void set_display_mode();
    void status_update();
    void simulation_start();
    void simulation_reset();
    void material_apply();
    void material_reset();
    void property_apply();
    void property_reset();
    void set_render_option();
    void create_material();
    void active_view_stroke();
    void active_engrave_stroke();
    void active_relief_stroke();
    void active_creave_stroke();
    void active_shading_stroke();
    void active_extrusion_stroke();
    void active_move_stroke();
private slots:
    void on_tabWidget_tabBarClicked(int index);
};
#endif // MAIN_EDITOR_H
