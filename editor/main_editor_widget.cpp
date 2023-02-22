#include "main_editor_widget.h"

MainEditorWidget::MainEditorWidget(QWidget *parent) : QWidget(parent) {
    display_window = new MainEditorViewer(this);
    QGridLayout *grid_layout = new QGridLayout;
    for (int i = 0; i < 5; ++i) {
        std::string title("button" + std::to_string(i));
        QPushButton *button = new QPushButton(QString(title.data()), this);
        quick_tools.emplace_back(button);
        grid_layout->addWidget(button, 0, i);
    }
    grid_layout->addWidget(display_window, 1, 0, 5, 5);
    setLayout(grid_layout);
}

MainEditorWidget::~MainEditorWidget() {
    // delete display_window;
    for (int i = 0; i < (int)quick_tools.size(); ++i) {
        delete quick_tools[i];
    }
}
