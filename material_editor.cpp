#include "material_editor.h"
#include "ui_material_editor.h"
#include <QGridLayout>

MaterialEditor::MaterialEditor(QWidget *parent) :
    QMainWindow(parent),
    ui(new Ui::MaterialEditor)
{
    ui->setupUi(this);
    ui->property_panel->setTabText(0, "Parameter");
    ui->property_panel->setTabText(1, "Property");
    ui->control_panel->setTabText(0, "node_view");
    ui->control_panel->setTabText(1, "node_detail");
    // ui->edit_panel->setStyleSheet(QString("border:2px solid grey"));
    ui->edit_panel->setContextMenuPolicy(Qt::CustomContextMenu);

    ui->edit_panel->menu.addAction("MaterialNode");
    ui->edit_panel->menu.addAction("CustomedNode");
    ui->edit_panel->menu.addAction("ConstantNode");
    ui->edit_panel->menu.addAction("AddNode");
}

MaterialEditor::~MaterialEditor()
{
    delete ui;
}
