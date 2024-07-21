/********************************************************************************
** Form generated from reading UI file 'main_editor_window.ui'
**
** Created by: Qt User Interface Compiler version 6.5.2
**
** WARNING! All changes made in this file will be lost when recompiling UI file!
********************************************************************************/

#ifndef UI_MAIN_EDITOR_WINDOW_H
#define UI_MAIN_EDITOR_WINDOW_H

#include <QtCore/QVariant>
#include <QtGui/QAction>
#include <QtWidgets/QApplication>
#include <QtWidgets/QDockWidget>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QHeaderView>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QScrollArea>
#include <QtWidgets/QStatusBar>
#include <QtWidgets/QTabWidget>
#include <QtWidgets/QToolBar>
#include <QtWidgets/QTreeView>
#include <QtWidgets/QWidget>

QT_BEGIN_NAMESPACE

class Ui_MainEditorWindow {
public:
    QAction *actionLoad_Object;
    QAction *actionLoad_Points_Cloud;
    QAction *actionLoad_GLTF;
    QAction *actionSave_Object;
    QAction *actionexpand_UV;
    QAction *actionCreate_Material;
    QAction *actionAdd_Edge;
    QAction *actionMerge_Vertex;
    QAction *actionExtrude_Face;
    QAction *actionCreate_Terrian;
    QAction *actionImport_Image;
    QAction *actionGlobal_Illumin;
    QAction *actionsubdivision;
    QWidget *centralwidget;
    QMenuBar *menubar;
    QMenu *menuFile;
    QMenu *menuEdit;
    QMenu *menuMesh;
    QMenu *menuMaterial;
    QMenu *menuTerrian;
    QMenu *menuView;
    QMenu *menuImport_Plane;
    QMenu *menuRender;
    QStatusBar *statusbar;
    QDockWidget *hierarchy_widget;
    QWidget *hierarchy_contents;
    QDockWidget *property_widget;
    QWidget *property_contents;
    QGridLayout *gridLayout_2;
    QTabWidget *property_tab;
    QWidget *primitive_info;
    QGridLayout *gridLayout_3;
    QScrollArea *primitiveScrollArea;
    QWidget *primitiveScrollAreaWidget;
    QWidget *material_info;
    QGridLayout *gridLayout_4;
    QScrollArea *materialScrollArea;
    QWidget *materialScrollAreaWidget;
    QWidget *physical_info;
    QGridLayout *gridLayout_5;
    QScrollArea *physicalScrollArea;
    QWidget *physicalScrollAreaWidget;
    QDockWidget *assets_widget;
    QWidget *assets_contents;
    QGridLayout *gridLayout;
    QTreeView *fileView;
    QToolBar *setting_bar;

    void setupUi(QMainWindow *MainEditorWindow) {
        if (MainEditorWindow->objectName().isEmpty())
            MainEditorWindow->setObjectName("MainEditorWindow");
        MainEditorWindow->resize(800, 600);
        actionLoad_Object = new QAction(MainEditorWindow);
        actionLoad_Object->setObjectName("actionLoad_Object");
        actionLoad_Points_Cloud = new QAction(MainEditorWindow);
        actionLoad_Points_Cloud->setObjectName("actionLoad_Points_Cloud");
        actionLoad_GLTF = new QAction(MainEditorWindow);
        actionLoad_GLTF->setObjectName("actionLoad_GLTF");
        actionSave_Object = new QAction(MainEditorWindow);
        actionSave_Object->setObjectName("actionSave_Object");
        actionexpand_UV = new QAction(MainEditorWindow);
        actionexpand_UV->setObjectName("actionexpand_UV");
        actionCreate_Material = new QAction(MainEditorWindow);
        actionCreate_Material->setObjectName("actionCreate_Material");
        actionAdd_Edge = new QAction(MainEditorWindow);
        actionAdd_Edge->setObjectName("actionAdd_Edge");
        actionMerge_Vertex = new QAction(MainEditorWindow);
        actionMerge_Vertex->setObjectName("actionMerge_Vertex");
        actionExtrude_Face = new QAction(MainEditorWindow);
        actionExtrude_Face->setObjectName("actionExtrude_Face");
        actionCreate_Terrian = new QAction(MainEditorWindow);
        actionCreate_Terrian->setObjectName("actionCreate_Terrian");
        actionImport_Image = new QAction(MainEditorWindow);
        actionImport_Image->setObjectName("actionImport_Image");
        actionGlobal_Illumin = new QAction(MainEditorWindow);
        actionGlobal_Illumin->setObjectName("actionGlobal_Illumin");
        actionGlobal_Illumin->setCheckable(true);
        actionsubdivision = new QAction(MainEditorWindow);
        actionsubdivision->setObjectName("actionsubdivision");
        centralwidget = new QWidget(MainEditorWindow);
        centralwidget->setObjectName("centralwidget");
        MainEditorWindow->setCentralWidget(centralwidget);
        menubar = new QMenuBar(MainEditorWindow);
        menubar->setObjectName("menubar");
        menubar->setGeometry(QRect(0, 0, 800, 24));
        menuFile = new QMenu(menubar);
        menuFile->setObjectName("menuFile");
        menuEdit = new QMenu(menubar);
        menuEdit->setObjectName("menuEdit");
        menuMesh = new QMenu(menubar);
        menuMesh->setObjectName("menuMesh");
        menuMaterial = new QMenu(menubar);
        menuMaterial->setObjectName("menuMaterial");
        menuTerrian = new QMenu(menubar);
        menuTerrian->setObjectName("menuTerrian");
        menuView = new QMenu(menubar);
        menuView->setObjectName("menuView");
        menuImport_Plane = new QMenu(menuView);
        menuImport_Plane->setObjectName("menuImport_Plane");
        menuRender = new QMenu(menubar);
        menuRender->setObjectName("menuRender");
        MainEditorWindow->setMenuBar(menubar);
        statusbar = new QStatusBar(MainEditorWindow);
        statusbar->setObjectName("statusbar");
        MainEditorWindow->setStatusBar(statusbar);
        hierarchy_widget = new QDockWidget(MainEditorWindow);
        hierarchy_widget->setObjectName("hierarchy_widget");
        QSizePolicy sizePolicy(QSizePolicy::MinimumExpanding, QSizePolicy::MinimumExpanding);
        sizePolicy.setHorizontalStretch(0);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(hierarchy_widget->sizePolicy().hasHeightForWidth());
        hierarchy_widget->setSizePolicy(sizePolicy);
        hierarchy_contents = new QWidget();
        hierarchy_contents->setObjectName("hierarchy_contents");
        QSizePolicy sizePolicy1(QSizePolicy::Expanding, QSizePolicy::Expanding);
        sizePolicy1.setHorizontalStretch(0);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(hierarchy_contents->sizePolicy().hasHeightForWidth());
        hierarchy_contents->setSizePolicy(sizePolicy1);
        hierarchy_widget->setWidget(hierarchy_contents);
        MainEditorWindow->addDockWidget(Qt::LeftDockWidgetArea, hierarchy_widget);
        property_widget = new QDockWidget(MainEditorWindow);
        property_widget->setObjectName("property_widget");
        sizePolicy.setHeightForWidth(property_widget->sizePolicy().hasHeightForWidth());
        property_widget->setSizePolicy(sizePolicy);
        property_contents = new QWidget();
        property_contents->setObjectName("property_contents");
        sizePolicy1.setHeightForWidth(property_contents->sizePolicy().hasHeightForWidth());
        property_contents->setSizePolicy(sizePolicy1);
        gridLayout_2 = new QGridLayout(property_contents);
#ifndef Q_OS_MAC
        gridLayout_2->setSpacing(-1);
#endif
        gridLayout_2->setObjectName("gridLayout_2");
        gridLayout_2->setContentsMargins(0, 0, 0, 0);
        property_tab = new QTabWidget(property_contents);
        property_tab->setObjectName("property_tab");
        primitive_info = new QWidget();
        primitive_info->setObjectName("primitive_info");
        gridLayout_3 = new QGridLayout(primitive_info);
        gridLayout_3->setObjectName("gridLayout_3");
        gridLayout_3->setContentsMargins(0, 0, 0, 0);
        primitiveScrollArea = new QScrollArea(primitive_info);
        primitiveScrollArea->setObjectName("primitiveScrollArea");
        primitiveScrollArea->setWidgetResizable(true);
        primitiveScrollAreaWidget = new QWidget();
        primitiveScrollAreaWidget->setObjectName("primitiveScrollAreaWidget");
        primitiveScrollAreaWidget->setGeometry(QRect(0, 0, 148, 244));
        primitiveScrollArea->setWidget(primitiveScrollAreaWidget);

        gridLayout_3->addWidget(primitiveScrollArea, 0, 0, 1, 1);

        property_tab->addTab(primitive_info, QString());
        material_info = new QWidget();
        material_info->setObjectName("material_info");
        gridLayout_4 = new QGridLayout(material_info);
        gridLayout_4->setObjectName("gridLayout_4");
        gridLayout_4->setContentsMargins(0, 0, 0, 0);
        materialScrollArea = new QScrollArea(material_info);
        materialScrollArea->setObjectName("materialScrollArea");
        materialScrollArea->setWidgetResizable(true);
        materialScrollAreaWidget = new QWidget();
        materialScrollAreaWidget->setObjectName("materialScrollAreaWidget");
        materialScrollAreaWidget->setGeometry(QRect(0, 0, 148, 244));
        materialScrollArea->setWidget(materialScrollAreaWidget);

        gridLayout_4->addWidget(materialScrollArea, 0, 0, 1, 1);

        property_tab->addTab(material_info, QString());
        physical_info = new QWidget();
        physical_info->setObjectName("physical_info");
        gridLayout_5 = new QGridLayout(physical_info);
        gridLayout_5->setObjectName("gridLayout_5");
        gridLayout_5->setContentsMargins(0, 0, 0, 0);
        physicalScrollArea = new QScrollArea(physical_info);
        physicalScrollArea->setObjectName("physicalScrollArea");
        physicalScrollArea->setWidgetResizable(true);
        physicalScrollAreaWidget = new QWidget();
        physicalScrollAreaWidget->setObjectName("physicalScrollAreaWidget");
        physicalScrollAreaWidget->setGeometry(QRect(0, 0, 148, 244));
        physicalScrollArea->setWidget(physicalScrollAreaWidget);

        gridLayout_5->addWidget(physicalScrollArea, 0, 0, 1, 1);

        property_tab->addTab(physical_info, QString());

        gridLayout_2->addWidget(property_tab, 0, 0, 1, 1);

        property_widget->setWidget(property_contents);
        MainEditorWindow->addDockWidget(Qt::RightDockWidgetArea, property_widget);
        assets_widget = new QDockWidget(MainEditorWindow);
        assets_widget->setObjectName("assets_widget");
        sizePolicy.setHeightForWidth(assets_widget->sizePolicy().hasHeightForWidth());
        assets_widget->setSizePolicy(sizePolicy);
        assets_widget->setFeatures(QDockWidget::DockWidgetClosable | QDockWidget::DockWidgetFloatable |
                                   QDockWidget::DockWidgetMovable);
        assets_contents = new QWidget();
        assets_contents->setObjectName("assets_contents");
        sizePolicy1.setHeightForWidth(assets_contents->sizePolicy().hasHeightForWidth());
        assets_contents->setSizePolicy(sizePolicy1);
        gridLayout = new QGridLayout(assets_contents);
        gridLayout->setObjectName("gridLayout");
        fileView = new QTreeView(assets_contents);
        fileView->setObjectName("fileView");

        gridLayout->addWidget(fileView, 0, 0, 1, 1);

        assets_widget->setWidget(assets_contents);
        MainEditorWindow->addDockWidget(Qt::BottomDockWidgetArea, assets_widget);
        setting_bar = new QToolBar(MainEditorWindow);
        setting_bar->setObjectName("setting_bar");
        MainEditorWindow->addToolBar(Qt::TopToolBarArea, setting_bar);

        menubar->addAction(menuFile->menuAction());
        menubar->addAction(menuView->menuAction());
        menubar->addAction(menuEdit->menuAction());
        menubar->addAction(menuMesh->menuAction());
        menubar->addAction(menuMaterial->menuAction());
        menubar->addAction(menuRender->menuAction());
        menubar->addAction(menuTerrian->menuAction());
        menuFile->addAction(actionLoad_Object);
        menuFile->addAction(actionLoad_Points_Cloud);
        menuFile->addAction(actionLoad_GLTF);
        menuFile->addAction(actionSave_Object);
        menuEdit->addAction(actionAdd_Edge);
        menuEdit->addAction(actionMerge_Vertex);
        menuEdit->addAction(actionExtrude_Face);
        menuMesh->addAction(actionexpand_UV);
        menuMesh->addAction(actionsubdivision);
        menuMaterial->addAction(actionCreate_Material);
        menuTerrian->addAction(actionCreate_Terrian);
        menuView->addAction(menuImport_Plane->menuAction());
        menuImport_Plane->addAction(actionImport_Image);
        menuRender->addAction(actionGlobal_Illumin);

        retranslateUi(MainEditorWindow);

        property_tab->setCurrentIndex(0);

        QMetaObject::connectSlotsByName(MainEditorWindow);
    } // setupUi

    void retranslateUi(QMainWindow *MainEditorWindow) {
        MainEditorWindow->setWindowTitle(QCoreApplication::translate("MainEditorWindow", "Vernon", nullptr));
        actionLoad_Object->setText(QCoreApplication::translate("MainEditorWindow", "Load Object", nullptr));
        actionLoad_Points_Cloud->setText(QCoreApplication::translate("MainEditorWindow", "Load Points Cloud", nullptr));
        actionLoad_GLTF->setText(QCoreApplication::translate("MainEditorWindow", "Load GLTF", nullptr));
        actionSave_Object->setText(QCoreApplication::translate("MainEditorWindow", "Save Object", nullptr));
        actionexpand_UV->setText(QCoreApplication::translate("MainEditorWindow", "expand UV", nullptr));
        actionCreate_Material->setText(QCoreApplication::translate("MainEditorWindow", "Create Material", nullptr));
        actionAdd_Edge->setText(QCoreApplication::translate("MainEditorWindow", "Add Edge", nullptr));
        actionMerge_Vertex->setText(QCoreApplication::translate("MainEditorWindow", "Merge Vertex", nullptr));
        actionExtrude_Face->setText(QCoreApplication::translate("MainEditorWindow", "Extrude Face", nullptr));
        actionCreate_Terrian->setText(QCoreApplication::translate("MainEditorWindow", "Create Terrian", nullptr));
        actionImport_Image->setText(QCoreApplication::translate("MainEditorWindow", "Import Image", nullptr));
        actionGlobal_Illumin->setText(QCoreApplication::translate("MainEditorWindow", "Global Illumin", nullptr));
        actionsubdivision->setText(QCoreApplication::translate("MainEditorWindow", "subdivision", nullptr));
        menuFile->setTitle(QCoreApplication::translate("MainEditorWindow", "File", nullptr));
        menuEdit->setTitle(QCoreApplication::translate("MainEditorWindow", "Edit", nullptr));
        menuMesh->setTitle(QCoreApplication::translate("MainEditorWindow", "Mesh", nullptr));
        menuMaterial->setTitle(QCoreApplication::translate("MainEditorWindow", "Material", nullptr));
        menuTerrian->setTitle(QCoreApplication::translate("MainEditorWindow", "Terrian", nullptr));
        menuView->setTitle(QCoreApplication::translate("MainEditorWindow", "View", nullptr));
        menuImport_Plane->setTitle(QCoreApplication::translate("MainEditorWindow", "Import Plane", nullptr));
        menuRender->setTitle(QCoreApplication::translate("MainEditorWindow", "Render", nullptr));
        property_tab->setTabText(property_tab->indexOf(primitive_info),
                                 QCoreApplication::translate("MainEditorWindow", "Tab 1", nullptr));
        property_tab->setTabText(property_tab->indexOf(material_info),
                                 QCoreApplication::translate("MainEditorWindow", "Tab 2", nullptr));
        property_tab->setTabText(property_tab->indexOf(physical_info),
                                 QCoreApplication::translate("MainEditorWindow", "\351\241\265", nullptr));
        setting_bar->setWindowTitle(QCoreApplication::translate("MainEditorWindow", "toolBar", nullptr));
    } // retranslateUi
};

namespace Ui {
class MainEditorWindow : public Ui_MainEditorWindow {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MAIN_EDITOR_WINDOW_H
