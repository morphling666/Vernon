#ifndef MATERIAL_EDITOR_H
#define MATERIAL_EDITOR_H

#include <QMainWindow>
#include <QTreeWidget>
#include "MyOpenGLWidget.h"

namespace Ui {
class MaterialEditor;
}

class MaterialEditor : public QMainWindow
{
    Q_OBJECT

public:
    explicit MaterialEditor(QWidget *parent = nullptr);
    ~MaterialEditor();
    QString category_list[4] = {"Constant", "Expression", "MaterialNode", "Utils"};
public slots:
    void compileMaterial();
private:
    void addCategory();
    void addChildNode(QTreeWidgetItem *parent, const QString &name);
    Ui::MaterialEditor *ui;
    QTreeWidget *tree_widget;

};

#endif // MATERIAL_EDITOR_H
