#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include "material_editor.h"

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private:
    Ui::MainWindow *ui;
    //MaterialEditor material_editor;
    std::unique_ptr<MaterialEditor> material_editor;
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
#endif // MAINWINDOW_H
