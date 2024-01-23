#ifndef MAIN_EDITOR_WINDOW_H
#define MAIN_EDITOR_WINDOW_H

#include <QComboBox>
#include <QFileSystemModel>
#include <QMainWindow>
#include <QTabWidget>
#include <QToolBar>
#include <QToolButton>

#include "main_editor_widget.h"
#include "material_editor/material_editor.h"
#include "object_hierarchy.h"

namespace Ui {
class MainEditorWindow;
}

class MainEditorWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainEditorWindow(QWidget *parent = nullptr);
    void resizeEvent(QResizeEvent *event) override;
    void addChildNode(QTreeWidgetItem *parent, Vernon::Geometry::Primitive *prim);
    void clearHierarchy();
    void updateHierarchy();
    ~MainEditorWindow();
    Vernon::MainEditorProxy proxy;
    MaterialEditor *material_editor = nullptr;
    QFileSystemModel *dir_model;

private:
    void setupToolBars();
    void setupCentralWidget();
    void setupHierarchyWidget();
    void setupAssetsWidget();
    void setupPropertyWidget();
    void setupSignalSlot();
    Ui::MainEditorWindow *ui;
    // Editor Mode combobox
    QComboBox *mode_box;
    QToolButton *open_tool;
    QToolButton *save_tool;
    QToolBar *mode_bar;
    // display widget of perspective, front, back, left, right, top, bottom view
    MainEditorWidget *perspective_widget;
    MainEditorWidget *front_widget;
    MainEditorWidget *backward_widget;
    MainEditorWidget *left_widget;
    MainEditorWidget *right_widget;
    MainEditorWidget *top_widget;
    MainEditorWidget *bottom_widget;
    PrimitiveHierarchy *hierarchy;
    // create basic shape
    QToolButton *cube_tool;
    QToolButton *cylinder_tool;
    QToolButton *sphere_tool;
    QToolButton *plane_tool;
    QToolButton *cone_tool;
    QToolButton *curve_tool;
    // edite tool
    QToolButton *multicut_tool;
    QToolButton *meshcut_tool;
    QToolButton *mirror_tool;
    // stroke for modeling
    QToolButton *select_tool;
    QToolButton *engrave_tool;
    QToolButton *relief_tool;
    QToolButton *creave_tool;
    QToolButton *shading_tool;
    QToolButton *extrusion_tool;
    QToolButton *move_tool;
public slots:
    void loadObject();
    void saveObject();
    void reconstruct_mesh();
    void loadGLTF();
    void importImagePlane();
    void meshSubdivision();
    void get_uvmap();
    void set_delaunay();
    void set_voronoi();
    void set_points_count();
    void set_smooth_level();
    void set_level_of_detail();
    void createSphere();
    void createCube();
    void createCurve();
    void createPlane();
    void startMultiCut();
    void startMeshCut();
    void mirror();
    void set_display_mode();
    void status_update();
    void simulation_start();
    void simulation_reset();
    void material_apply();
    void material_reset();
    void property_apply();
    void property_reset();
    void setRenderOption();
    void createMaterial();
    void switchFunctionMode();
    void active_view_stroke();
    void active_engrave_stroke();
    void active_relief_stroke();
    void active_creave_stroke();
    void active_shading_stroke();
    void active_extrusion_stroke();
    void active_move_stroke();
};

#endif // MAIN_EDITOR_WINDOW_H
