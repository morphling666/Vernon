#ifndef MATERIAL_EDITOR_H
#define MATERIAL_EDITOR_H

//#include "MyOpenGLWidget.h"
#include "editor_widget.h"
#include "nodes_panel.h"

namespace Ui {
class MaterialEditor;
}

class MaterialEditor : public QMainWindow
{
    Q_OBJECT

public:
    explicit MaterialEditor(QWidget *parent = nullptr);
    Ui::MaterialEditor *getUI() { return ui; }
    void moveNodeToEditPanel(const QString &name, const QPoint &pos);
    ~MaterialEditor();
    QString category_list[5] = {"Constants", "MaterialNode", "Samplers", "Inputs", "Utils"};
public slots:
    void compileMaterial();
    void propertyPanelDisplay(MaterialNodeWidget *wn_widget);
private:
    void addCategory();
    void addChildNode(QTreeWidgetItem *parent, const QString &name);
    Ui::MaterialEditor *ui;
    NodesPanel *tree_widget;
    std::string material_name;

};

#endif // MATERIAL_EDITOR_H
