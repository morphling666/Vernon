#include "mainwindow.h"
#include "ui_mainwindow.h"

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow) {
    ui->setupUi(this);
    ui->openGLWidget->setMouseTracking(true);
    connect(ui->actionload_file_obj, SIGNAL(triggered()), this,
            SLOT(set_mesh()));
    connect(ui->actionLoad_Points_Cloud, SIGNAL(triggered()), this,
            SLOT(reconstruct_mesh()));
    connect(ui->actionUV_map, SIGNAL(triggered()), this, SLOT(get_uvmap()));
    connect(ui->Delaunay, SIGNAL(stateChanged(int)), this,
            SLOT(set_delaunay()));
    connect(ui->Voronoi, SIGNAL(stateChanged(int)), this, SLOT(set_voronoi()));
    connect(ui->pointsCount, SIGNAL(valueChanged(int)), this,
            SLOT(set_points_count()));
    connect(ui->smoothLevel, SIGNAL(valueChanged(int)), this,
            SLOT(set_smooth_level()));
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
    int render_mode = (points_mode << 2) | (edges_mode << 1) | faces_mode;
    ui->openGLWidget->setRenderMode(render_mode);
}

void MainWindow::reconstruct_mesh() {
    QString objFilename = QFileDialog::getOpenFileName(
        NULL, "Open Points Cloud File", ".", "*.obj");
    string filename = objFilename.toStdString();
    ui->openGLWidget->reconstruct_mesh(filename);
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

void MainWindow::get_uvmap() { ui->openGLWidget->get_uvmap(); }

void MainWindow::set_level_of_detail() {
    int level = ui->LOD->value();
    ui->openGLWidget->set_level_of_detail(level);
}

void MainWindow::generate_sphere() { ui->openGLWidget->generate_sphere(); }

void MainWindow::generate_cube() { }
void MainWindow::generate_curve() { }

MainWindow::~MainWindow() { delete ui; }
