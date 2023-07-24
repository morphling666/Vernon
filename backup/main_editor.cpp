#include "main_editor.h"
#include "ui_main_editor.h"
#include <QTimer>
#include <QToolBar>

MainEditor::MainEditor(QWidget *parent) : QMainWindow(parent), material_editor(NULL), ui(new Ui::MainEditor) {
    ui->setupUi(this);
    ui->mainEditorViewer->setMouseTracking(true);
    connect(ui->actionload_file_obj, SIGNAL(triggered()), this, SLOT(set_mesh()));
    connect(ui->actionLoad_Points_Cloud, SIGNAL(triggered()), this, SLOT(reconstruct_mesh()));
    connect(ui->actionLoad_GLTF, SIGNAL(triggered()), this, SLOT(load_gltf()));
    connect(ui->actionUV_map, SIGNAL(triggered()), this, SLOT(get_uvmap()));
    connect(ui->Delaunay, SIGNAL(stateChanged(int)), this, SLOT(set_delaunay()));
    connect(ui->Voronoi, SIGNAL(stateChanged(int)), this, SLOT(set_voronoi()));
    connect(ui->pointsCount, SIGNAL(valueChanged(int)), this, SLOT(set_points_count()));
    connect(ui->smoothLevel, SIGNAL(valueChanged(int)), this, SLOT(set_smooth_level()));
    connect(ui->Subdivsion, SIGNAL(valueChanged(int)), this, SLOT(set_subdivision_level()));
    connect(ui->globalSmooth, SIGNAL(stateChanged(int)), this, SLOT(set_smooth_level()));
    connect(ui->LOD, SIGNAL(valueChanged(int)), this, SLOT(set_level_of_detail()));
    connect(ui->actionPoints_Mode, SIGNAL(triggered()), this, SLOT(set_display_mode()));
    connect(ui->actionEdges_Mode, SIGNAL(triggered()), this, SLOT(set_display_mode()));
    connect(ui->actionFaces_Mode, SIGNAL(triggered()), this, SLOT(set_display_mode()));
    connect(ui->Sphere, SIGNAL(clicked()), this, SLOT(generate_sphere()));
    connect(ui->Cube, SIGNAL(clicked()), this, SLOT(generate_cube()));
    connect(ui->Curve, SIGNAL(clicked()), this, SLOT(generate_curve()));
    connect(ui->Plane, SIGNAL(clicked()), this, SLOT(generate_plane()));
    connect(ui->tabWidget, SIGNAL(tabBarClicked(int)), this, SLOT(on_tabWidget_tabBarClicked(int)));

    connect(ui->sim_start, SIGNAL(clicked()), this, SLOT(simulation_start()));
    connect(ui->sim_reset, SIGNAL(clicked()), this, SLOT(simulation_reset()));

    connect(ui->material_apply, SIGNAL(clicked()), this, SLOT(material_apply()));
    connect(ui->material_reset, SIGNAL(clicked()), this, SLOT(material_reset()));

    //    connect(ui->property_apply, SIGNAL(clicked()), this, SLOT(property_apply()));
    //    connect(ui->property_reset, SIGNAL(clicked()), this, SLOT(property_reset()));

    connect(ui->actionGlobal_Illumination, SIGNAL(triggered()), this, SLOT(set_render_option()));

    connect(ui->actionCreate_Material, SIGNAL(triggered()), this, SLOT(create_material()));
    connect(ui->viewStroke, SIGNAL(clicked()), this, SLOT(active_view_stroke()));
    connect(ui->engraveStroke, SIGNAL(clicked()), this, SLOT(active_engrave_stroke()));
    connect(ui->reliefStroke, SIGNAL(clicked()), this, SLOT(active_relief_stroke()));
    connect(ui->creaveStroke, SIGNAL(clicked()), this, SLOT(active_creave_stroke()));
    connect(ui->shadingStroke, SIGNAL(clicked()), this, SLOT(active_shading_stroke()));
    connect(ui->extrusionStroke, SIGNAL(clicked()), this, SLOT(active_extrusion_stroke()));
    connect(ui->moveStroke, SIGNAL(clicked()), this, SLOT(active_move_stroke()));
    ui->tabWidget->setTabText(0, "Property");
    ui->tabWidget->setTabText(1, "Material");
    ui->tabWidget->setTabText(2, "Animation");
    setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);
    setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
    ui->mainEditorViewer->setUI(ui);
    hierarchy = nullptr;
}

void addChildNode(QTreeWidgetItem *parent, Vernon::Primitive *prim) {
    if (!prim->children.size())
        return;
    for (auto &child : prim->children) {
        QTreeWidgetItem *node_item = new QTreeWidgetItem();
        // node_item->setText(colume, QString(child.second->name.data()));
        node_item->setText(0, QString(child.second->name.data()));
        parent->addChild(node_item);
        addChildNode(node_item, child.second);
    }
}

void MainEditor::updateHierarchy() {
    //ui->toolWidget->setWindowFlags(ui->toolWidget->windowFlags() & ~Qt::WindowTitleHint);
    if (hierarchy)
        delete hierarchy;
    hierarchy = new PrimitiveHierarchy(ui->treeView, this);
    std::unordered_map<int, std::shared_ptr<Vernon::Object>> &objs = ui->mainEditorViewer->getObjects();
    hierarchy->setColumnCount(1);
    hierarchy->setHeaderLabel("Scene");
    for (auto &obj : objs) {
        QTreeWidgetItem *tree_item = new QTreeWidgetItem(hierarchy);
        // tree_item->setText(colume, QString(obj.second->name.data()));
        tree_item->setText(0, QString(obj.second->name.data()));
        addChildNode(tree_item, obj.second.get());
    }
    hierarchy->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    hierarchy->show();
}

void MainEditor::set_mesh() {
    QString objFilename = QFileDialog::getOpenFileName(NULL, "Open Object File", ".", "*.obj");
    string filename = objFilename.toStdString();
    ui->mainEditorViewer->loadObject(filename);
}

void MainEditor::set_display_mode() {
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
    ui->mainEditorViewer->setRenderMode(render_mode);
}

void MainEditor::reconstruct_mesh() {
    QString objFilename = QFileDialog::getOpenFileName(NULL, "Open Points Cloud File", ".", "*.obj");
    string filename = objFilename.toStdString();
    ui->mainEditorViewer->reconstruct_mesh(filename);
}

void MainEditor::load_gltf() {
    QString objFilename = QFileDialog::getOpenFileName(NULL, "Open GLTF File", ".", "*.gltf");
    string filename = objFilename.toStdString();
    ui->mainEditorViewer->load_gltf(filename);
}

void MainEditor::set_delaunay() {
    bool is_checked = ui->Delaunay->isChecked();
    ui->mainEditorViewer->set_delaunay(is_checked);
}

void MainEditor::set_voronoi() {
    bool is_checked = ui->Voronoi->isChecked();
    ui->mainEditorViewer->set_voronoi(is_checked);
}

void MainEditor::set_points_count() {
    int count = ui->pointsCount->value();
    ui->mainEditorViewer->set_points_count(count);
}

void MainEditor::set_smooth_level() {
    int level = ui->smoothLevel->value();
    bool is_global = ui->globalSmooth->isChecked();
    ui->mainEditorViewer->set_smooth_level(level, is_global);
}

void MainEditor::set_subdivision_level() {
    int level = ui->Subdivsion->value();
    ui->mainEditorViewer->set_subdivision_level(level);
}

void MainEditor::get_uvmap() { ui->mainEditorViewer->get_uvmap(); }

void MainEditor::set_level_of_detail() {
    int level = ui->LOD->value();
    ui->mainEditorViewer->set_level_of_detail(level);
}

void MainEditor::generate_sphere() {
    ui->mainEditorViewer->generate_sphere();
    updateHierarchy();
}

void MainEditor::generate_cube() {
    ui->mainEditorViewer->generate_cube();
    updateHierarchy();
}

void MainEditor::generate_curve() {}

void MainEditor::generate_plane() { ui->mainEditorViewer->generate_plane(); }

void MainEditor::status_update() { ui->mainEditorViewer->status_update(); }

void MainEditor::simulation_start() { ui->mainEditorViewer->simulation_start(); }

void MainEditor::simulation_reset() { ui->mainEditorViewer->simulation_reset(); }

void MainEditor::material_apply() { ui->mainEditorViewer->material_apply(); }

void MainEditor::material_reset() { ui->mainEditorViewer->material_reset(); }

void MainEditor::property_apply() { ui->mainEditorViewer->property_apply(); }

void MainEditor::property_reset() { ui->mainEditorViewer->property_reset(); }

void MainEditor::set_render_option() {
    bool enable_global_illumination = ui->actionGlobal_Illumination->isChecked();
    ui->mainEditorViewer->set_render_option(enable_global_illumination);
}

void MainEditor::create_material() {
    if (!material_editor)
        material_editor = new MaterialEditor(this);
    material_editor->showMaximized();
}

void MainEditor::active_view_stroke() { ui->mainEditorViewer->active_stroke(Vernon::VIEW_STROKE); }

void MainEditor::active_engrave_stroke() { ui->mainEditorViewer->active_stroke(Vernon::ENGRAVE_STROKE); }

void MainEditor::active_relief_stroke() { ui->mainEditorViewer->active_stroke(Vernon::RELIEF_STROKE); }

void MainEditor::active_creave_stroke() { ui->mainEditorViewer->active_stroke(Vernon::CREASE_STROKE); }

void MainEditor::active_shading_stroke() { ui->mainEditorViewer->active_stroke(Vernon::SHADING_STROKE); }

void MainEditor::active_extrusion_stroke() { ui->mainEditorViewer->active_stroke(Vernon::EXTRUSION_STROKE); }

void MainEditor::active_move_stroke() { ui->mainEditorViewer->active_stroke(Vernon::MOVE_STROKE); }

MainEditor::~MainEditor() {
    if (material_editor)
        delete material_editor;
    delete ui;
}

void MainEditor::on_tabWidget_tabBarClicked(int index) {
    // printf("index=%d\n", index);
}
