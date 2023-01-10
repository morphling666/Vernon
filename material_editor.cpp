#include "material_editor.h"
#include "ui_material_editor.h"
#include <QGridLayout>
#include <QSpinBox>
#include <QLineEdit>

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
    std::cout<<"init_window="<<this<<std::endl;
}

void MaterialEditor::addCategory() {
    QGridLayout *grid_layout = new QGridLayout;
    tree_widget = new NodesPanel(ui->control_panel->currentWidget(), this);
    tree_widget->setColumnCount(1);
    tree_widget->setHeaderLabel("Nodes Library");
    for (int i = 0; i < 5; ++i) {
        QTreeWidgetItem *tree_item = new QTreeWidgetItem(tree_widget);
        tree_item->setText(0, category_list[i]);
        for (auto &ct : Vernon::MaterialNodeFactory::instance().getCategoryClass(category_list[i].toStdString())) {
            addChildNode(tree_item, QString(ct.first.data()));
        }
    }
    grid_layout->addWidget(tree_widget);
    ui->control_panel->currentWidget()->setLayout(grid_layout);
    tree_widget->show();
}

void MaterialEditor::addChildNode(QTreeWidgetItem *parent, const QString &name) {
    QTreeWidgetItem *node_item = new QTreeWidgetItem();
    node_item->setText(0, name);
    parent->addChild(node_item);
}

void MaterialEditor::compileMaterial() {
    material_name = "customed_material";
    ui->edit_panel->compile(material_name);
}

void MaterialEditor::moveNodeToEditPanel(const QString &name, const QPoint &pos) {
    QPoint local_pos = ui->edit_panel->mapFromGlobal(pos);
    if (local_pos.x() >= 0 && local_pos.x() <= ui->edit_panel->geometry().width() &&
            local_pos.y() >= 0 && local_pos.y() <= ui->edit_panel->geometry().height()) {
        ui->edit_panel->createNode(name, local_pos);
    }
}

void MaterialEditor::propertyPanelDisplay(MaterialNodeWidget *wn_widget) {
    QGroupBox *combo_box = new QGroupBox("Detail", ui->property_panel->currentWidget());
    QGridLayout *grid_layout = new QGridLayout;
    int i = 0;
    for (auto &input: wn_widget->material_node->node_inputs) {
        if (input.second.type() == typeid (float)) {
            std::cout<<"float"<<std::endl;
            QDoubleSpinBox *box = new QDoubleSpinBox(combo_box);
            QLineEdit *line = new QLineEdit(QString(input.first.data()), combo_box);
            box->setValue(std::any_cast<float>(input.second));
            grid_layout->addWidget(line, i, 0);
            grid_layout->addWidget(box, i, 1);
            ++i;
        }
        else if (input.second.type() == typeid (Eigen::Vector3f)) {
            std::cout<<"float"<<std::endl;
            Vernon::reflection::TypeInfo<Eigen::Vector3f>::fields.forEach([&](auto field) {
                QDoubleSpinBox *box = new QDoubleSpinBox(combo_box);
                QLineEdit *line = new QLineEdit(QString(field.name.data()), combo_box);
                box->setValue((std::any_cast<Eigen::Vector3f>(input.second).*(field.value))());
                grid_layout->addWidget(line, i, 0);
                grid_layout->addWidget(box, i, 1);
                ++i;
            });
            std::cout<<"vec3"<<std::endl;
        } else if (input.second.type() == typeid (Eigen::Vector4f)) {
            std::cout<<"vec4"<<std::endl;
            Vernon::reflection::TypeInfo<Eigen::Vector4f>::fields.forEach([&](auto field) {
                QDoubleSpinBox *box = new QDoubleSpinBox(combo_box);
                QLineEdit *line = new QLineEdit(QString(field.name.data()), combo_box);
                box->setValue((std::any_cast<Eigen::Vector4f>(input.second).*(field.value))());
                grid_layout->addWidget(line, i, 0);
                grid_layout->addWidget(box, i, 1);
                ++i;
            });
        } else if (input.second.type() == typeid (int)) {
            QSpinBox *box = new QSpinBox(combo_box);
            QLineEdit *line = new QLineEdit(QString(input.first.data()), combo_box);
            box->setValue(std::any_cast<int>(input.second));
            grid_layout->addWidget(line, i, 0);
            grid_layout->addWidget(box, i, 1);
            ++i;
        } else if (input.second.type() == typeid (std::string)) {
//            QSpinBox *box = new QSpinBox(combo_box);
//            QLineEdit *line = new QLineEdit(QString(input.first.data()), combo_box);
//            box->setValue(std::any_cast<int>(input.second));
//            grid_layout->addWidget(line, i, 0);
//            grid_layout->addWidget(box, i, 1);
//            ++i;
        }
    }
    combo_box->setLayout(grid_layout);
    combo_box->show();
}

MaterialEditor::~MaterialEditor()
{
    delete ui;
}
