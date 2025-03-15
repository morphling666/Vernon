#include "main_editor_widget.h"

MainEditorWidget::MainEditorWidget(vernon::MainEditorProxy &proxy_, QWidget *parent) : QWidget(parent) {
    display_window = new MainEditorViewer(proxy_, this);
    display_window->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    quick_tools = new QToolButton(this);
    quick_tools->setText("line");
    quick_tools->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    quick_tools->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/mesh.png").c_str()));
    quick_tools->setToolButtonStyle(Qt::ToolButtonIconOnly);

    smooth_tools = new QToolButton(this);
    smooth_tools->setText("smooth");
    smooth_tools->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    smooth_tools->setIcon(QIcon((vernon::vernon_base_dir + "assets/icons/eye.png").c_str()));
    smooth_tools->setToolButtonStyle(Qt::ToolButtonIconOnly);

    QGridLayout *grid_layout = new QGridLayout;
    grid_layout->setSpacing(2);
    grid_layout->setContentsMargins(2, 2, 2, 2);
    int minimal_width = 50;
    int minimal_height = 50;
    int minimal_tool_width = 2;
    int minimal_tool_height = 2;
    grid_layout->addWidget(display_window, minimal_tool_height, 0, minimal_height, minimal_width);
    grid_layout->addWidget(quick_tools, 0, 0, minimal_tool_height, minimal_tool_width);
    grid_layout->addWidget(smooth_tools, 0, minimal_tool_width, minimal_tool_height, minimal_tool_width);
    setLayout(grid_layout);
}

MainEditorWidget::~MainEditorWidget() {
    // delete display_window;
}
