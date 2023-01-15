#include "mainwindow.h"
#include "ui_mainwindow.h"
#include <QToolBar>

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent), material_editor(NULL), ui(new Ui::MainWindow) {
    ui->setupUi(this);
    ui->openGLWidget->setMouseTracking(true);
    connect(ui->actionload_file_obj, SIGNAL(triggered()), this,
            SLOT(set_mesh()));
    connect(ui->actionLoad_Points_Cloud, SIGNAL(triggered()), this,
            SLOT(reconstruct_mesh()));
    connect(ui->actionLoad_GLTF, SIGNAL(triggered()), this, SLOT(load_gltf()));
    connect(ui->actionUV_map, SIGNAL(triggered()), this, SLOT(get_uvmap()));
    connect(ui->Delaunay, SIGNAL(stateChanged(int)), this,
            SLOT(set_delaunay()));
    connect(ui->Voronoi, SIGNAL(stateChanged(int)), this, SLOT(set_voronoi()));
    connect(ui->pointsCount, SIGNAL(valueChanged(int)), this,
            SLOT(set_points_count()));
    connect(ui->smoothLevel, SIGNAL(valueChanged(int)), this,
            SLOT(set_smooth_level()));
    connect(ui->Subdivsion, SIGNAL(valueChanged(int)), this,
            SLOT(set_subdivision_level()));
    connect(ui->globalSmooth, SIGNAL(stateChanged(int)), this,
            SLOT(set_smooth_level()));
    connect(ui->LOD, SIGNAL(valueChanged(int)), this,
            SLOT(set_level_of_detail()));
    connect(ui->actionPoints_Mode, SIGNAL(triggered()), this,
            SLOT(set_display_mode()));
    connect(ui->actionEdges_Mode, SIGNAL(triggered()), this,
            SLOT(set_display_mode()));
    connect(ui->actionFaces_Mode, SIGNAL(triggered()), this,
            SLOT(set_display_mode()));
    connect(ui->Sphere, SIGNAL(clicked()), this, SLOT(generate_sphere()));
    connect(ui->Cube, SIGNAL(clicked()), this, SLOT(generate_cube()));
    connect(ui->Curve, SIGNAL(clicked()), this, SLOT(generate_curve()));
    connect(ui->Plane, SIGNAL(clicked()), this, SLOT(generate_plane()));
    connect(ui->tabWidget, SIGNAL(tabBarClicked(int)), this,
            SLOT(on_tabWidget_tabBarClicked(int)));

    connect(ui->sim_start, SIGNAL(clicked()), this, SLOT(simulation_start()));
    connect(ui->sim_reset, SIGNAL(clicked()), this, SLOT(simulation_reset()));

    connect(ui->material_apply, SIGNAL(clicked()), this,
            SLOT(material_apply()));
    connect(ui->material_reset, SIGNAL(clicked()), this,
            SLOT(material_reset()));

    connect(ui->property_apply, SIGNAL(clicked()), this,
            SLOT(property_apply()));
    connect(ui->property_reset, SIGNAL(clicked()), this,
            SLOT(property_reset()));

    connect(ui->actionGlobal_Illumination, SIGNAL(triggered()), this,
            SLOT(set_render_option()));

    connect(ui->actionCreate_Material, SIGNAL(triggered()), this,
            SLOT(create_material()));
    connect(ui->viewStroke, SIGNAL(clicked()), this,
            SLOT(active_view_stroke()));
    connect(ui->engraveStroke, SIGNAL(clicked()), this,
            SLOT(active_engrave_stroke()));
    connect(ui->reliefStroke, SIGNAL(clicked()), this,
            SLOT(active_relief_stroke()));
    connect(ui->creaveStroke, SIGNAL(clicked()), this,
            SLOT(active_creave_stroke()));
    connect(ui->shadingStroke, SIGNAL(clicked()), this,
            SLOT(active_shading_stroke()));
    connect(ui->extrusionStroke, SIGNAL(clicked()), this,
            SLOT(active_extrusion_stroke()));
    connect(ui->moveStroke, SIGNAL(clicked()), this,
            SLOT(active_move_stroke()));
    ui->tabWidget->setTabText(0, "Property");
    ui->tabWidget->setTabText(1, "Material");
    ui->tabWidget->setTabText(2, "Animation");
    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    //    ui->sceneNodeWidget->setWindowTitle("Scene Nodes");
    //    ui->toolWidget->setWindowTitle("Tools");
    //    ui->assetWidget->setWindowTitle("Assets File");
    //    ui->propertyWidget->setWindowTitle("Settings");

    ui->openGLWidget->setUI(ui);
}

void MainWindow::set_mesh() {
    QString objFilename =
        QFileDialog::getOpenFileName(NULL, "Open Object File", ".", "*.obj");
    string filename = objFilename.toStdString();
    ui->openGLWidget->loadObject(filename);
}

void MainWindow::set_display_mode() {
    bool points_mode = ui->actionPoints_Mode->isChecked();
    bool edges_mode = ui->actionEdges_Mode->isChecked();
    bool faces_mode = ui->actionFaces_Mode->isChecked();
    int render_mode = 0;
    if (points_mode)
        render_mode |= ENABLE_VERTEX;
    if (edges_mode)
        render_mode |= ENABLE_EDGE;
    if (faces_mode)
        render_mode |= ENABLE_FACE;
    ui->openGLWidget->setRenderMode(render_mode);
}

void MainWindow::reconstruct_mesh() {
    QString objFilename = QFileDialog::getOpenFileName(
        NULL, "Open Points Cloud File", ".", "*.obj");
    string filename = objFilename.toStdString();
    ui->openGLWidget->reconstruct_mesh(filename);
}

void MainWindow::load_gltf() {
    QString objFilename =
        QFileDialog::getOpenFileName(NULL, "Open GLTF File", ".", "*.gltf");
    string filename = objFilename.toStdString();
    ui->openGLWidget->load_gltf(filename);
}

void MainWindow::set_delaunay() {
    bool is_checked = ui->Delaunay->isChecked();
    ui->openGLWidget->set_delaunay(is_checked);
}

void MainWindow::set_voronoi() {
    bool is_checked = ui->Voronoi->isChecked();
    ui->openGLWidget->set_voronoi(is_checked);
}

void MainWindow::set_points_count() {
    int count = ui->pointsCount->value();
    ui->openGLWidget->set_points_count(count);
}

void MainWindow::set_smooth_level() {
    int level = ui->smoothLevel->value();
    bool is_global = ui->globalSmooth->isChecked();
    ui->openGLWidget->set_smooth_level(level, is_global);
}

void MainWindow::set_subdivision_level() {
    int level = ui->Subdivsion->value();
    ui->openGLWidget->set_subdivision_level(level);
}

void MainWindow::get_uvmap() { ui->openGLWidget->get_uvmap(); }

void MainWindow::set_level_of_detail() {
    int level = ui->LOD->value();
    ui->openGLWidget->set_level_of_detail(level);
}

void MainWindow::generate_sphere() { ui->openGLWidget->generate_sphere(); }

void MainWindow::generate_cube() { ui->openGLWidget->generate_cube(); }

void MainWindow::generate_curve() {}

void MainWindow::generate_plane() { ui->openGLWidget->generate_plane(); }

void MainWindow::status_update() { ui->openGLWidget->status_update(); }

void MainWindow::simulation_start() { ui->openGLWidget->simulation_start(); }

void MainWindow::simulation_reset() { ui->openGLWidget->simulation_reset(); }

void MainWindow::material_apply() { ui->openGLWidget->material_apply(); }

void MainWindow::material_reset() { ui->openGLWidget->material_reset(); }

void MainWindow::property_apply() { ui->openGLWidget->property_apply(); }

void MainWindow::property_reset() { ui->openGLWidget->property_reset(); }

void MainWindow::set_render_option() {
    bool enable_global_illumination =
        ui->actionGlobal_Illumination->isChecked();
    ui->openGLWidget->set_render_option(enable_global_illumination);
}

void MainWindow::create_material() {
    if (!material_editor)
        material_editor = new MaterialEditor(this);
    material_editor->showMaximized();
}

void MainWindow::active_view_stroke() {
    ui->openGLWidget->active_stroke(Vernon::VIEW_STROKE);
}

void MainWindow::active_engrave_stroke() {
    ui->openGLWidget->active_stroke(Vernon::ENGRAVE_STROKE);
}

void MainWindow::active_relief_stroke() {
    ui->openGLWidget->active_stroke(Vernon::RELIEF_STROKE);
}

void MainWindow::active_creave_stroke() {
    ui->openGLWidget->active_stroke(Vernon::CREASE_STROKE);
}

void MainWindow::active_shading_stroke() {
    ui->openGLWidget->active_stroke(Vernon::SHADING_STROKE);
}

void MainWindow::active_extrusion_stroke() {
    ui->openGLWidget->active_stroke(Vernon::EXTRUSION_STROKE);
}

void MainWindow::active_move_stroke() {
    ui->openGLWidget->active_stroke(Vernon::MOVE_STROKE);
}

MainWindow::~MainWindow() {
    if (material_editor)
        delete material_editor;
    delete ui;
}

void MainWindow::on_tabWidget_tabBarClicked(int index) {
    // printf("index=%d\n", index);
}
