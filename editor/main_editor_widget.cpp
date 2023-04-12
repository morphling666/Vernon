#include "main_editor_widget.h"

MainEditorWidget::MainEditorWidget(Vernon::MainEditorProxy &proxy_, QWidget *parent) : QWidget(parent) {
    display_window = new MainEditorViewer(proxy_, this);
    quick_tools = new QToolButton(this);
    smooth_tools = new QToolButton(this);
    quick_tools->setText("line");
    smooth_tools->setText("smooth");
    QGridLayout *grid_layout = new QGridLayout;
    int minimal_width = 50;
    int minimal_height = 30;
    int minimal_tool_width = 2;
    int minimal_tool_height = 1;
    grid_layout->addWidget(quick_tools, 0, 0, minimal_tool_height, minimal_tool_width);
    grid_layout->addWidget(smooth_tools, 0, minimal_tool_width, minimal_tool_height, minimal_tool_width);
    grid_layout->addWidget(display_window, minimal_tool_height, 0, minimal_height - minimal_tool_height, minimal_width);
    setLayout(grid_layout);
}

MainEditorWidget::~MainEditorWidget() {
    // delete display_window;
}
