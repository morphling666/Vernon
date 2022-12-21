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
    connect(ui->actioncompile, SIGNAL(triggered()), this,
            SLOT(compileMaterial()));
    addCategory();

}

void MaterialEditor::addCategory() {
    tree_widget = new QTreeWidget(ui->control_panel->currentWidget());
    tree_widget->setColumnCount(1);
    tree_widget->setHeaderLabel("Material Node");
    for (int i = 0; i < 3; ++i) {
        QTreeWidgetItem *tree_item = new QTreeWidgetItem(tree_widget);
        tree_item->setText(0, category_list[i]);
        for (auto &ct : Vernon::MaterialNodeFactory::instance().getCategoryClass(category_list[i].toStdString())) {
            addChildNode(tree_item, QString(ct.first.data()));
        }
    }
    tree_widget->show();
}

void MaterialEditor::addChildNode(QTreeWidgetItem *parent, const QString &name) {
    QTreeWidgetItem *node_item = new QTreeWidgetItem();
    node_item->setText(0, name);
    parent->addChild(node_item);
}

void MaterialEditor::compileMaterial() {
    ui->edit_panel->compile();
}

MaterialEditor::~MaterialEditor()
{
    delete ui;
}
