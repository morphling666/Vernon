#include "main_editor_window.h"
#include "ui_main_editor_window.h"
#include <QComboBox>
#include <QGridLayout>
#include <QResizeEvent>
#include <QStringList>
#include <QTreeWidgetItem>
#include <iostream>

MainEditorWindow::MainEditorWindow(QWidget *parent) : QMainWindow(parent), ui(new Ui::MainEditorWindow) {
    ui->setupUi(this);
    setWindowIcon(QIcon((vernon::vernon_base_dir + "assets/icons/vernon_ico.png").c_str()));
    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);

    ui->hierarchy_widget->setMinimumWidth(widthMM() / 6);
    ui->assets_widget->setMinimumHeight(heightMM() / 8);
    ui->property_widget->setMinimumWidth(widthMM() / 6);

    setupToolBars();
    setupCentralWidget();
    setupHierarchyWidget();
    setupAssetsWidget();
    setupPropertyWidget();
    setupSignalSlot();
}

void MainEditorWindow::setupToolBars() {
    addToolBarBreak();
    mode_box = new QComboBox;
    // mode_box->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    QStringList modes;
    modes << "modeling"
          << "simulation";
    mode_box->addItems(modes);

    open_tool = new QToolButton;
    open_tool->setText("Open");
    open_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/folder.png").c_str()));
    open_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    save_tool = new QToolButton;
    save_tool->setText("Save");
    save_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/floppy-disk.png").c_str()));
    save_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    ui->setting_bar->addWidget(mode_box);
    ui->setting_bar->addWidget(open_tool);
    ui->setting_bar->addWidget(save_tool);
    // mode bar
    mode_bar = new QToolBar;
    addToolBar(mode_bar);

    cube_tool = new QToolButton;
    cube_tool->setText("Cube");
    cube_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/cube.png").c_str()));
    cube_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    sphere_tool = new QToolButton;
    sphere_tool->setText("Sphere");
    sphere_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/sphere.png").c_str()));
    sphere_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    plane_tool = new QToolButton;
    plane_tool->setText("Plane");
    plane_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/grid.png").c_str()));
    plane_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    curve_tool = new QToolButton;
    curve_tool->setText("Curve");
    curve_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/curve.png").c_str()));
    curve_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    multicut_tool = new QToolButton;
    multicut_tool->setText("MultiCut");
    multicut_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/knife.png").c_str()));
    multicut_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    meshcut_tool = new QToolButton;
    meshcut_tool->setText("MeshCut");
    meshcut_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/cut.png").c_str()));
    meshcut_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    mirror_tool = new QToolButton;
    mirror_tool->setText("Mirror");
    mirror_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/mirror.png").c_str()));
    mirror_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);
    mode_bar->addWidget(cube_tool);
    mode_bar->addWidget(sphere_tool);
    mode_bar->addWidget(plane_tool);
    mode_bar->addWidget(curve_tool);
    mode_bar->addSeparator();
    mode_bar->addWidget(multicut_tool);
    mode_bar->addWidget(meshcut_tool);
    mode_bar->addWidget(mirror_tool);
}

void MainEditorWindow::setupCentralWidget() {
    // display window
    perspective_widget = new MainEditorWidget(proxy, this);
    perspective_widget->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    // strokes for editor
    select_tool = new QToolButton(ui->centralwidget);
    select_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    select_tool->setText("Select");
    select_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/cursor.png").c_str()));
    select_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    engrave_tool = new QToolButton(ui->centralwidget);
    engrave_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    engrave_tool->setText("Engrave");
    engrave_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/artist.png").c_str()));
    engrave_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    relief_tool = new QToolButton(ui->centralwidget);
    relief_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    relief_tool->setText("Relief");
    relief_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/artist.png").c_str()));
    relief_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    creave_tool = new QToolButton(ui->centralwidget);
    creave_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    creave_tool->setText("Creave");
    creave_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/artist.png").c_str()));
    creave_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    shading_tool = new QToolButton(ui->centralwidget);
    shading_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    shading_tool->setText("Shading");
    shading_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/artist.png").c_str()));
    shading_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    extrusion_tool = new QToolButton(ui->centralwidget);
    extrusion_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    extrusion_tool->setText("Extrusion");
    extrusion_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/artist.png").c_str()));
    extrusion_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    move_tool = new QToolButton(ui->centralwidget);
    move_tool->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    move_tool->setText("Move");
    move_tool->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/artist.png").c_str()));
    move_tool->setToolButtonStyle(Qt::ToolButtonIconOnly);

    QGridLayout *grid_layout = new QGridLayout;
    grid_layout->setSpacing(2);
    grid_layout->setContentsMargins(2, 2, 2, 2);
    int minimal_width = 60;
    int minimal_height = 60;
    int minimal_tool_width = 3;
    int minimal_tool_height = 5;
    grid_layout->addWidget(perspective_widget, 0, 0, minimal_height, minimal_width);
    grid_layout->addWidget(select_tool, minimal_tool_height, minimal_width, minimal_tool_height, minimal_tool_width);
    grid_layout->addWidget(engrave_tool, 2 * minimal_tool_height, minimal_width, minimal_tool_height,
                           minimal_tool_width);
    grid_layout->addWidget(relief_tool, 3 * minimal_tool_height, minimal_width, minimal_tool_height,
                           minimal_tool_width);
    grid_layout->addWidget(creave_tool, 4 * minimal_tool_height, minimal_width, minimal_tool_height,
                           minimal_tool_width);
    grid_layout->addWidget(shading_tool, 5 * minimal_tool_height, minimal_width, minimal_tool_height,
                           minimal_tool_width);
    grid_layout->addWidget(extrusion_tool, 6 * minimal_tool_height, minimal_width, minimal_tool_height,
                           minimal_tool_width);
    grid_layout->addWidget(move_tool, 7 * minimal_tool_height, minimal_width, minimal_tool_height, minimal_tool_width);
    ui->centralwidget->setLayout(grid_layout);
    // bind perspective window to proxy
    // TODO: bind all windows and make scene could display in all window
    proxy.bindWindw("default_window", perspective_widget->display_window);
}

void MainEditorWindow::setupHierarchyWidget() {
    QGridLayout *grid_layout = new QGridLayout;
    grid_layout->setSpacing(0);
    grid_layout->setContentsMargins(0, 0, 0, 0);

    hierarchy = new PrimitiveHierarchy(ui->hierarchy_contents, this);
    hierarchy->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    hierarchy->setColumnCount(1);
    hierarchy->setHeaderLabel("Scene");

    grid_layout->addWidget(hierarchy);
    ui->hierarchy_contents->setLayout(grid_layout);
    proxy.setHierarchyWidget(hierarchy);
}

void MainEditorWindow::setupAssetsWidget() {
    ui->assets_contents->layout()->setSpacing(0);
    ui->assets_contents->layout()->setContentsMargins(0, 0, 0, 0);
    dir_model = new QFileSystemModel(ui->assets_contents);
    dir_model->setRootPath(vernon::vernon_base_dir.c_str());
    ui->fileView->setModel(dir_model);
    ui->fileView->setRootIndex(dir_model->index((vernon::vernon_base_dir + "models").c_str()));
}

void MainEditorWindow::setupPropertyWidget() {
    ui->property_tab->setTabText(0, "Primitive");
    ui->property_tab->setTabText(1, "Material");
    ui->property_tab->setTabText(2, "Physical");
    ui->property_tab->setTabPosition(QTabWidget::East);
    // ui->property_tab->setTabShape(QTabWidget::Triangular);
    proxy.setPropertyWidget(ui->primitiveScrollAreaWidget);
}

void MainEditorWindow::setupSignalSlot() {
    // action signal
    connect(ui->actionLoad_Object, SIGNAL(triggered()), this, SLOT(loadObject()));
    connect(ui->actionLoad_Points_Cloud, SIGNAL(triggered()), this, SLOT(loadObject()));
    connect(ui->actionLoad_GLTF, SIGNAL(triggered()), this, SLOT(loadGLTF()));
    connect(ui->actionImport_Image, SIGNAL(triggered()), this, SLOT(importImagePlane()));
    connect(ui->actionGlobal_Illumin, SIGNAL(triggered()), this, SLOT(setRenderOption()));
    connect(ui->actionsubdivision, SIGNAL(triggered()), this, SLOT(meshSubdivision()));
    connect(ui->actionCreate_Material, SIGNAL(triggered()), this, SLOT(createMaterial()));
    // mode box signal
    connect(mode_box, SIGNAL(currentIndexChanged(int)), this, SLOT(switchFunctionMode()));
    // tool bar signal
    connect(open_tool, SIGNAL(clicked()), this, SLOT(loadObject()));
    connect(save_tool, SIGNAL(clicked()), this, SLOT(saveObject()));

    connect(cube_tool, SIGNAL(clicked()), this, SLOT(createCube()));
    connect(sphere_tool, SIGNAL(clicked()), this, SLOT(createSphere()));
    connect(plane_tool, SIGNAL(clicked()), this, SLOT(createPlane()));
    connect(curve_tool, SIGNAL(clicked()), this, SLOT(createCurve()));

    connect(multicut_tool, SIGNAL(clicked()), this, SLOT(startMultiCut()));
    connect(meshcut_tool, SIGNAL(clicked()), this, SLOT(startMeshCut()));
    connect(mirror_tool, SIGNAL(clicked()), this, SLOT(mirror()));
}

void MainEditorWindow::resizeEvent(QResizeEvent *event) {
    QMainWindow::resizeEvent(event);
    QSize size = event->size();
    ui->hierarchy_widget->setMinimumWidth(size.width() / 6);
    ui->assets_widget->setMinimumHeight(size.height() / 8);
    ui->property_widget->setMinimumWidth(size.width() / 6);
    update();
}

void MainEditorWindow::addChildNode(QTreeWidgetItem *parent, vernon::geometry::Primitive *prim) {
    // if (!prim->children.size())
    //     return;
    // for (auto &child : prim->children) {
    //     QTreeWidgetItem *node_item = new QTreeWidgetItem();
    //     node_item->setText(0, QString(child.second->name.data()));
    //     parent->addChild(node_item);
    //     addChildNode(node_item, child.second);
    // }
}

void MainEditorWindow::clearHierarchy() { hierarchy->clear(); }

void MainEditorWindow::updateHierarchy() {
    clearHierarchy();

    std::unordered_map<int, std::shared_ptr<vernon::geometry::Object>> &objs = proxy.getObjects();
    for (auto &obj : objs) {
        QTreeWidgetItem *tree_item = new QTreeWidgetItem(hierarchy);
        tree_item->setText(0, QString(obj.second->name().data()));
        addChildNode(tree_item, obj.second->shape().get());
    }
    hierarchy->update();
}

void MainEditorWindow::loadObject() {
    QString objFilename = QFileDialog::getOpenFileName(NULL, "Open Object File", ".", "*.obj");
    std::string filename = objFilename.toStdString();
    proxy.loadObject(filename);
    updateHierarchy();
}

void MainEditorWindow::saveObject() {
    QString objFilename = QFileDialog::getSaveFileName();
    std::string filename = objFilename.toStdString();
    proxy.saveObject(filename);
}

void MainEditorWindow::set_display_mode() {
    bool points_mode = false; // ui->actionPoints_Mode->isChecked();
    bool edges_mode = false;  // ui->actionEdges_Mode->isChecked();
    bool faces_mode = true;   // ui->actionFaces_Mode->isChecked();
    int render_mode = 0;
    if (points_mode)
        render_mode |= ENABLE_VERTEX;
    if (edges_mode)
        render_mode |= ENABLE_EDGE;
    if (faces_mode)
        render_mode |= ENABLE_FACE;
    proxy.setRenderMode(render_mode);
}

void MainEditorWindow::reconstruct_mesh() {
    QString objFilename = QFileDialog::getOpenFileName(NULL, "Open Points Cloud File", ".", "*.obj");
    std::string filename = objFilename.toStdString();
    proxy.reconstructObject(filename);
    updateHierarchy();
}

void MainEditorWindow::loadGLTF() {
    QString objFilename = QFileDialog::getOpenFileName(NULL, "Open GLTF File", ".", "*.gltf");
    std::string filename = objFilename.toStdString();
    proxy.loadGLTF(filename);
    updateHierarchy();
}

void MainEditorWindow::importImagePlane() {
    QString img_path = QFileDialog::getOpenFileName(NULL, "Open Image File", ".", "Image(*.jpg *.jpeg *.png)");
    if (!img_path.size())
        return;
    proxy.importImagePlane(img_path.toStdString());
    updateHierarchy();
}

void MainEditorWindow::set_delaunay() {
    // bool is_checked = ui->Delaunay->isChecked();
    // ui->mainEditorViewer->set_delaunay(is_checked);
}

void MainEditorWindow::set_voronoi() {
    // bool is_checked = ui->Voronoi->isChecked();
    // ui->mainEditorViewer->set_voronoi(is_checked);
}

void MainEditorWindow::set_points_count() {
    // int count = ui->pointsCount->value();
    // ui->mainEditorViewer->set_points_count(count);
}

void MainEditorWindow::set_smooth_level() {
    //    int level = ui->smoothLevel->value();
    //    bool is_global = ui->globalSmooth->isChecked();
    //    ui->mainEditorViewer->set_smooth_level(level, is_global);
    proxy.smooth(1);
}

void MainEditorWindow::meshSubdivision() {
    proxy.subdivision(1);
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::get_uvmap() {
    // ui->mainEditorViewer->get_uvmap();
}

void MainEditorWindow::set_level_of_detail() {
    //    int level = ui->LOD->value();
    //    ui->mainEditorViewer->set_level_of_detail(level);
}

void MainEditorWindow::createSphere() {
    proxy.createBasicObject(vernon::geometry::MeshSphere);
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::createCube() {
    proxy.createBasicObject(vernon::geometry::MeshCube);
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::createCurve() {}

void MainEditorWindow::createPlane() {
    proxy.createBasicObject(vernon::geometry::MeshPlane);
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::startMultiCut() {
    // multicut_tool->setEnabled(false);
    proxy.startMultiCut();
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::startMeshCut() {
    proxy.startMeshCut();
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::mirror() {
    proxy.mirror();
    updateHierarchy();
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::status_update() {
    // ui->mainEditorViewer->status_update();
}

void MainEditorWindow::simulation_start() {
    // ui->mainEditorViewer->simulation_start();
}

void MainEditorWindow::simulation_reset() {
    // ui->mainEditorViewer->simulation_reset();
}

void MainEditorWindow::material_apply() { proxy.applyMaterial(); }

void MainEditorWindow::material_reset() { proxy.resetMaterial(); }

void MainEditorWindow::property_apply() {
    // ui->mainEditorViewer->property_apply();
}

void MainEditorWindow::property_reset() { // ui->mainEditorViewer->property_reset();
}

void MainEditorWindow::setRenderOption() {
    bool enable_global_illumination = ui->actionGlobal_Illumin->isChecked();
    proxy.setRenderOption(enable_global_illumination);
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::createMaterial() {
    if (!material_editor)
        material_editor = new MaterialEditor(this);
    material_editor->showMaximized();
}

void MainEditorWindow::switchFunctionMode() {
    QString mode_str = mode_box->currentText();
    std::unordered_map<QString, vernon::EditorFunctionMode> function_mode;
    function_mode["modeling"] = vernon::ModelingMode;
    function_mode["simulation"] = vernon::SimulationMode;
    if (function_mode.count(mode_str)) {
        std::cout << "mode_str=" << mode_str.toStdString() << std::endl;
        proxy.switchEditorFunction(function_mode[mode_str]);
    }
    perspective_widget->display_window->repaint();
}

void MainEditorWindow::active_view_stroke() { proxy.activeStroke(vernon::VIEW_STROKE); }

void MainEditorWindow::active_engrave_stroke() { proxy.activeStroke(vernon::ENGRAVE_STROKE); }

void MainEditorWindow::active_relief_stroke() { proxy.activeStroke(vernon::RELIEF_STROKE); }

void MainEditorWindow::active_creave_stroke() { proxy.activeStroke(vernon::CREASE_STROKE); }

void MainEditorWindow::active_shading_stroke() { proxy.activeStroke(vernon::SHADING_STROKE); }

void MainEditorWindow::active_extrusion_stroke() { proxy.activeStroke(vernon::EXTRUSION_STROKE); }

void MainEditorWindow::active_move_stroke() { proxy.activeStroke(vernon::MOVE_STROKE); }

MainEditorWindow::~MainEditorWindow() { delete ui; }
