#include "material_editor.h"
#include "ui_material_editor.h"

MaterialEditor::MaterialEditor(QWidget *parent) :
    QMainWindow(parent),
    ui(new Ui::MaterialEditor)
{
    ui->setupUi(this);
}

MaterialEditor::~MaterialEditor()
{
    delete ui;
}
