#ifndef MATERIAL_EDITOR_H
#define MATERIAL_EDITOR_H

#include <QMainWindow>

namespace Ui {
class MaterialEditor;
}

class MaterialEditor : public QMainWindow
{
    Q_OBJECT

public:
    explicit MaterialEditor(QWidget *parent = nullptr);
    ~MaterialEditor();

private:
    Ui::MaterialEditor *ui;
};

#endif // MATERIAL_EDITOR_H
