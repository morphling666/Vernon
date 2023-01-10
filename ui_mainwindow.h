/********************************************************************************
** Form generated from reading UI file 'mainwindow.ui'
**
** Created by: Qt User Interface Compiler version 6.2.0
**
** WARNING! All changes made in this file will be lost when recompiling UI file!
********************************************************************************/

#ifndef UI_MAINWINDOW_H
#define UI_MAINWINDOW_H

#include <QtCore/QVariant>
#include <QtGui/QAction>
#include <QtWidgets/QApplication>
#include <QtWidgets/QCheckBox>
#include <QtWidgets/QDockWidget>
#include <QtWidgets/QDoubleSpinBox>
#include <QtWidgets/QFrame>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QHBoxLayout>
#include <QtWidgets/QHeaderView>
#include <QtWidgets/QLabel>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QRadioButton>
#include <QtWidgets/QScrollArea>
#include <QtWidgets/QSpinBox>
#include <QtWidgets/QTabWidget>
#include <QtWidgets/QToolButton>
#include <QtWidgets/QTreeView>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QWidget>
#include "MyOpenGLWidget.h"

QT_BEGIN_NAMESPACE

class Ui_MainWindow
{
public:
    QAction *actionload_file_obj;
    QAction *actionUV_map;
    QAction *actionLoad_Points_Cloud;
    QAction *actionPoints_Mode;
    QAction *actionEdges_Mode;
    QAction *actionFaces_Mode;
    QAction *actionLoad_GLTF;
    QAction *actionGlobal_Illumination;
    QAction *actionCreate_Material;
    QWidget *centralwidget;
    QHBoxLayout *horizontalLayout_2;
    QHBoxLayout *horizontalLayout;
    MyOpenGLWidget *openGLWidget;
    QVBoxLayout *verticalLayout_2;
    QToolButton *viewStroke;
    QToolButton *moveStroke;
    QToolButton *engraveStroke;
    QToolButton *reliefStroke;
    QToolButton *extrusionStroke;
    QToolButton *creaveStroke;
    QToolButton *shadingStroke;
    QMenuBar *menubar;
    QMenu *menuFile;
    QMenu *menuMesh;
    QMenu *menuView;
    QMenu *menuRender;
    QMenu *menuMaterial;
    QDockWidget *toolWidget;
    QWidget *dockWidgetContents_6;
    QHBoxLayout *horizontalLayout_6;
    QGridLayout *gridLayout_3;
    QFrame *line_2;
    QFrame *line;
    QToolButton *createProject;
    QFrame *line_4;
    QToolButton *openProject;
    QToolButton *Curve;
    QSpinBox *smoothLevel;
    QLabel *label_3;
    QLabel *label_6;
    QToolButton *Cube;
    QSpinBox *LOD;
    QFrame *line_8;
    QCheckBox *globalSmooth;
    QLabel *label_26;
    QToolButton *Plane;
    QToolButton *saveChange;
    QFrame *line_6;
    QFrame *line_7;
    QToolButton *Sphere;
    QFrame *line_5;
    QSpinBox *Subdivsion;
    QLabel *label_4;
    QSpinBox *pointsCount;
    QCheckBox *Delaunay;
    QCheckBox *Voronoi;
    QFrame *line_3;
    QDockWidget *propertyWidget;
    QWidget *dockWidgetContents_10;
    QHBoxLayout *horizontalLayout_3;
    QTabWidget *tabWidget;
    QWidget *Basic;
    QLabel *label_7;
    QLabel *label_8;
    QLabel *label_9;
    QLabel *label_10;
    QLabel *label_11;
    QLabel *label_12;
    QLabel *label_13;
    QLabel *label_14;
    QLabel *label_15;
    QDoubleSpinBox *pos_x;
    QDoubleSpinBox *pos_y;
    QDoubleSpinBox *pos_z;
    QDoubleSpinBox *scale_x;
    QDoubleSpinBox *scale_y;
    QDoubleSpinBox *scale_z;
    QDoubleSpinBox *angle_x;
    QDoubleSpinBox *angle_y;
    QDoubleSpinBox *angle_z;
    QCheckBox *colidable;
    QCheckBox *freezed;
    QPushButton *property_apply;
    QPushButton *property_reset;
    QWidget *Material;
    QLabel *label_23;
    QDoubleSpinBox *ambient_y;
    QDoubleSpinBox *ambient_z;
    QLabel *label_24;
    QDoubleSpinBox *diffuse_x;
    QDoubleSpinBox *diffuse_y;
    QDoubleSpinBox *diffuse_z;
    QLabel *label_25;
    QDoubleSpinBox *specular_x;
    QDoubleSpinBox *specular_y;
    QDoubleSpinBox *specular_z;
    QPushButton *material_apply;
    QPushButton *material_reset;
    QWidget *verticalLayoutWidget;
    QVBoxLayout *verticalLayout;
    QRadioButton *axis_aligned_box;
    QRadioButton *sphere_box;
    QWidget *gridLayoutWidget_2;
    QGridLayout *gridLayout_2;
    QRadioButton *cloth;
    QRadioButton *rigid_body;
    QRadioButton *elastic_body;
    QRadioButton *fluid;
    QDoubleSpinBox *ambient_x;
    QWidget *Simulation;
    QDoubleSpinBox *gravity_acc;
    QLabel *label_16;
    QLabel *label_17;
    QDoubleSpinBox *gravity_x;
    QDoubleSpinBox *gravity_y;
    QDoubleSpinBox *gravity_z;
    QLabel *label_18;
    QLabel *label_19;
    QLabel *label_20;
    QLabel *label_21;
    QDoubleSpinBox *fps;
    QLabel *label_22;
    QDoubleSpinBox *sim_time;
    QPushButton *sim_start;
    QPushButton *sim_cancel;
    QPushButton *sim_reset;
    QDockWidget *sceneNodeWidget;
    QWidget *dockWidgetContents;
    QHBoxLayout *horizontalLayout_5;
    QTreeView *treeView;
    QDockWidget *assetWidget;
    QWidget *dockWidgetContents_2;
    QHBoxLayout *horizontalLayout_4;
    QScrollArea *scrollArea;
    QWidget *scrollAreaWidgetContents;

    void setupUi(QMainWindow *MainWindow)
    {
        if (MainWindow->objectName().isEmpty())
            MainWindow->setObjectName(QString::fromUtf8("MainWindow"));
        MainWindow->resize(1024, 680);
        QSizePolicy sizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy.setHorizontalStretch(0);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(MainWindow->sizePolicy().hasHeightForWidth());
        MainWindow->setSizePolicy(sizePolicy);
        actionload_file_obj = new QAction(MainWindow);
        actionload_file_obj->setObjectName(QString::fromUtf8("actionload_file_obj"));
        QFont font;
        font.setPointSize(12);
        actionload_file_obj->setFont(font);
        actionUV_map = new QAction(MainWindow);
        actionUV_map->setObjectName(QString::fromUtf8("actionUV_map"));
        actionLoad_Points_Cloud = new QAction(MainWindow);
        actionLoad_Points_Cloud->setObjectName(QString::fromUtf8("actionLoad_Points_Cloud"));
        actionPoints_Mode = new QAction(MainWindow);
        actionPoints_Mode->setObjectName(QString::fromUtf8("actionPoints_Mode"));
        actionPoints_Mode->setCheckable(true);
        actionEdges_Mode = new QAction(MainWindow);
        actionEdges_Mode->setObjectName(QString::fromUtf8("actionEdges_Mode"));
        actionEdges_Mode->setCheckable(true);
        actionFaces_Mode = new QAction(MainWindow);
        actionFaces_Mode->setObjectName(QString::fromUtf8("actionFaces_Mode"));
        actionFaces_Mode->setCheckable(true);
        actionFaces_Mode->setChecked(true);
        actionLoad_GLTF = new QAction(MainWindow);
        actionLoad_GLTF->setObjectName(QString::fromUtf8("actionLoad_GLTF"));
        actionGlobal_Illumination = new QAction(MainWindow);
        actionGlobal_Illumination->setObjectName(QString::fromUtf8("actionGlobal_Illumination"));
        actionGlobal_Illumination->setCheckable(true);
        actionCreate_Material = new QAction(MainWindow);
        actionCreate_Material->setObjectName(QString::fromUtf8("actionCreate_Material"));
        centralwidget = new QWidget(MainWindow);
        centralwidget->setObjectName(QString::fromUtf8("centralwidget"));
        horizontalLayout_2 = new QHBoxLayout(centralwidget);
        horizontalLayout_2->setObjectName(QString::fromUtf8("horizontalLayout_2"));
        horizontalLayout = new QHBoxLayout();
        horizontalLayout->setObjectName(QString::fromUtf8("horizontalLayout"));
        openGLWidget = new MyOpenGLWidget(centralwidget);
        openGLWidget->setObjectName(QString::fromUtf8("openGLWidget"));
        openGLWidget->setFocusPolicy(Qt::StrongFocus);

        horizontalLayout->addWidget(openGLWidget);

        verticalLayout_2 = new QVBoxLayout();
        verticalLayout_2->setObjectName(QString::fromUtf8("verticalLayout_2"));
        viewStroke = new QToolButton(centralwidget);
        viewStroke->setObjectName(QString::fromUtf8("viewStroke"));

        verticalLayout_2->addWidget(viewStroke);

        moveStroke = new QToolButton(centralwidget);
        moveStroke->setObjectName(QString::fromUtf8("moveStroke"));

        verticalLayout_2->addWidget(moveStroke);

        engraveStroke = new QToolButton(centralwidget);
        engraveStroke->setObjectName(QString::fromUtf8("engraveStroke"));

        verticalLayout_2->addWidget(engraveStroke);

        reliefStroke = new QToolButton(centralwidget);
        reliefStroke->setObjectName(QString::fromUtf8("reliefStroke"));

        verticalLayout_2->addWidget(reliefStroke);

        extrusionStroke = new QToolButton(centralwidget);
        extrusionStroke->setObjectName(QString::fromUtf8("extrusionStroke"));

        verticalLayout_2->addWidget(extrusionStroke);

        creaveStroke = new QToolButton(centralwidget);
        creaveStroke->setObjectName(QString::fromUtf8("creaveStroke"));

        verticalLayout_2->addWidget(creaveStroke);

        shadingStroke = new QToolButton(centralwidget);
        shadingStroke->setObjectName(QString::fromUtf8("shadingStroke"));

        verticalLayout_2->addWidget(shadingStroke);


        horizontalLayout->addLayout(verticalLayout_2);


        horizontalLayout_2->addLayout(horizontalLayout);

        MainWindow->setCentralWidget(centralwidget);
        menubar = new QMenuBar(MainWindow);
        menubar->setObjectName(QString::fromUtf8("menubar"));
        menubar->setGeometry(QRect(0, 0, 1024, 24));
        menuFile = new QMenu(menubar);
        menuFile->setObjectName(QString::fromUtf8("menuFile"));
        menuMesh = new QMenu(menubar);
        menuMesh->setObjectName(QString::fromUtf8("menuMesh"));
        menuView = new QMenu(menubar);
        menuView->setObjectName(QString::fromUtf8("menuView"));
        menuRender = new QMenu(menubar);
        menuRender->setObjectName(QString::fromUtf8("menuRender"));
        menuMaterial = new QMenu(menubar);
        menuMaterial->setObjectName(QString::fromUtf8("menuMaterial"));
        MainWindow->setMenuBar(menubar);
        toolWidget = new QDockWidget(MainWindow);
        toolWidget->setObjectName(QString::fromUtf8("toolWidget"));
        toolWidget->setFeatures(QDockWidget::NoDockWidgetFeatures);
        toolWidget->setAllowedAreas(Qt::LeftDockWidgetArea|Qt::RightDockWidgetArea|Qt::TopDockWidgetArea);
        dockWidgetContents_6 = new QWidget();
        dockWidgetContents_6->setObjectName(QString::fromUtf8("dockWidgetContents_6"));
        horizontalLayout_6 = new QHBoxLayout(dockWidgetContents_6);
        horizontalLayout_6->setObjectName(QString::fromUtf8("horizontalLayout_6"));
        gridLayout_3 = new QGridLayout();
        gridLayout_3->setObjectName(QString::fromUtf8("gridLayout_3"));
        line_2 = new QFrame(dockWidgetContents_6);
        line_2->setObjectName(QString::fromUtf8("line_2"));
        line_2->setFrameShape(QFrame::VLine);
        line_2->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_2, 0, 7, 1, 1);

        line = new QFrame(dockWidgetContents_6);
        line->setObjectName(QString::fromUtf8("line"));
        line->setFrameShape(QFrame::VLine);
        line->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line, 0, 14, 1, 1);

        createProject = new QToolButton(dockWidgetContents_6);
        createProject->setObjectName(QString::fromUtf8("createProject"));

        gridLayout_3->addWidget(createProject, 0, 0, 1, 1);

        line_4 = new QFrame(dockWidgetContents_6);
        line_4->setObjectName(QString::fromUtf8("line_4"));
        line_4->setFrameShape(QFrame::VLine);
        line_4->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_4, 0, 10, 1, 1);

        openProject = new QToolButton(dockWidgetContents_6);
        openProject->setObjectName(QString::fromUtf8("openProject"));

        gridLayout_3->addWidget(openProject, 0, 1, 1, 1);

        Curve = new QToolButton(dockWidgetContents_6);
        Curve->setObjectName(QString::fromUtf8("Curve"));
        QSizePolicy sizePolicy1(QSizePolicy::Expanding, QSizePolicy::Fixed);
        sizePolicy1.setHorizontalStretch(0);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(Curve->sizePolicy().hasHeightForWidth());
        Curve->setSizePolicy(sizePolicy1);
        Curve->setFont(font);

        gridLayout_3->addWidget(Curve, 0, 16, 1, 1);

        smoothLevel = new QSpinBox(dockWidgetContents_6);
        smoothLevel->setObjectName(QString::fromUtf8("smoothLevel"));
        sizePolicy1.setHeightForWidth(smoothLevel->sizePolicy().hasHeightForWidth());
        smoothLevel->setSizePolicy(sizePolicy1);

        gridLayout_3->addWidget(smoothLevel, 0, 5, 1, 1);

        label_3 = new QLabel(dockWidgetContents_6);
        label_3->setObjectName(QString::fromUtf8("label_3"));
        label_3->setFont(font);
        label_3->setTextFormat(Qt::AutoText);

        gridLayout_3->addWidget(label_3, 0, 4, 1, 1);

        label_6 = new QLabel(dockWidgetContents_6);
        label_6->setObjectName(QString::fromUtf8("label_6"));
        label_6->setFont(font);
        label_6->setTextFormat(Qt::AutoText);

        gridLayout_3->addWidget(label_6, 1, 4, 1, 1);

        Cube = new QToolButton(dockWidgetContents_6);
        Cube->setObjectName(QString::fromUtf8("Cube"));
        sizePolicy1.setHeightForWidth(Cube->sizePolicy().hasHeightForWidth());
        Cube->setSizePolicy(sizePolicy1);
        Cube->setFont(font);

        gridLayout_3->addWidget(Cube, 0, 15, 1, 1);

        LOD = new QSpinBox(dockWidgetContents_6);
        LOD->setObjectName(QString::fromUtf8("LOD"));
        sizePolicy1.setHeightForWidth(LOD->sizePolicy().hasHeightForWidth());
        LOD->setSizePolicy(sizePolicy1);
        LOD->setMaximum(10000);

        gridLayout_3->addWidget(LOD, 1, 5, 1, 1);

        line_8 = new QFrame(dockWidgetContents_6);
        line_8->setObjectName(QString::fromUtf8("line_8"));
        line_8->setFrameShape(QFrame::VLine);
        line_8->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_8, 1, 3, 1, 1);

        globalSmooth = new QCheckBox(dockWidgetContents_6);
        globalSmooth->setObjectName(QString::fromUtf8("globalSmooth"));
        globalSmooth->setFont(font);

        gridLayout_3->addWidget(globalSmooth, 0, 6, 1, 1);

        label_26 = new QLabel(dockWidgetContents_6);
        label_26->setObjectName(QString::fromUtf8("label_26"));
        label_26->setFont(font);
        label_26->setTextFormat(Qt::AutoText);

        gridLayout_3->addWidget(label_26, 0, 8, 1, 1);

        Plane = new QToolButton(dockWidgetContents_6);
        Plane->setObjectName(QString::fromUtf8("Plane"));
        sizePolicy1.setHeightForWidth(Plane->sizePolicy().hasHeightForWidth());
        Plane->setSizePolicy(sizePolicy1);
        Plane->setFont(font);

        gridLayout_3->addWidget(Plane, 1, 15, 1, 1);

        saveChange = new QToolButton(dockWidgetContents_6);
        saveChange->setObjectName(QString::fromUtf8("saveChange"));

        gridLayout_3->addWidget(saveChange, 0, 2, 1, 1);

        line_6 = new QFrame(dockWidgetContents_6);
        line_6->setObjectName(QString::fromUtf8("line_6"));
        line_6->setFrameShape(QFrame::VLine);
        line_6->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_6, 1, 14, 1, 1);

        line_7 = new QFrame(dockWidgetContents_6);
        line_7->setObjectName(QString::fromUtf8("line_7"));
        line_7->setFrameShape(QFrame::VLine);
        line_7->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_7, 0, 3, 1, 1);

        Sphere = new QToolButton(dockWidgetContents_6);
        Sphere->setObjectName(QString::fromUtf8("Sphere"));
        sizePolicy1.setHeightForWidth(Sphere->sizePolicy().hasHeightForWidth());
        Sphere->setSizePolicy(sizePolicy1);
        Sphere->setFont(font);

        gridLayout_3->addWidget(Sphere, 1, 16, 1, 1);

        line_5 = new QFrame(dockWidgetContents_6);
        line_5->setObjectName(QString::fromUtf8("line_5"));
        line_5->setFrameShape(QFrame::VLine);
        line_5->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_5, 1, 10, 1, 1);

        Subdivsion = new QSpinBox(dockWidgetContents_6);
        Subdivsion->setObjectName(QString::fromUtf8("Subdivsion"));
        sizePolicy1.setHeightForWidth(Subdivsion->sizePolicy().hasHeightForWidth());
        Subdivsion->setSizePolicy(sizePolicy1);
        Subdivsion->setMaximum(10000);

        gridLayout_3->addWidget(Subdivsion, 0, 9, 1, 1);

        label_4 = new QLabel(dockWidgetContents_6);
        label_4->setObjectName(QString::fromUtf8("label_4"));
        label_4->setFont(font);

        gridLayout_3->addWidget(label_4, 0, 11, 1, 1);

        pointsCount = new QSpinBox(dockWidgetContents_6);
        pointsCount->setObjectName(QString::fromUtf8("pointsCount"));
        sizePolicy1.setHeightForWidth(pointsCount->sizePolicy().hasHeightForWidth());
        pointsCount->setSizePolicy(sizePolicy1);
        pointsCount->setMaximum(999);

        gridLayout_3->addWidget(pointsCount, 0, 12, 1, 1);

        Delaunay = new QCheckBox(dockWidgetContents_6);
        Delaunay->setObjectName(QString::fromUtf8("Delaunay"));
        sizePolicy1.setHeightForWidth(Delaunay->sizePolicy().hasHeightForWidth());
        Delaunay->setSizePolicy(sizePolicy1);
        Delaunay->setFont(font);

        gridLayout_3->addWidget(Delaunay, 1, 11, 1, 1);

        Voronoi = new QCheckBox(dockWidgetContents_6);
        Voronoi->setObjectName(QString::fromUtf8("Voronoi"));
        sizePolicy1.setHeightForWidth(Voronoi->sizePolicy().hasHeightForWidth());
        Voronoi->setSizePolicy(sizePolicy1);
        Voronoi->setFont(font);

        gridLayout_3->addWidget(Voronoi, 1, 12, 1, 1);

        line_3 = new QFrame(dockWidgetContents_6);
        line_3->setObjectName(QString::fromUtf8("line_3"));
        line_3->setFrameShape(QFrame::VLine);
        line_3->setFrameShadow(QFrame::Sunken);

        gridLayout_3->addWidget(line_3, 1, 7, 1, 1);


        horizontalLayout_6->addLayout(gridLayout_3);

        toolWidget->setWidget(dockWidgetContents_6);
        MainWindow->addDockWidget(Qt::TopDockWidgetArea, toolWidget);
        propertyWidget = new QDockWidget(MainWindow);
        propertyWidget->setObjectName(QString::fromUtf8("propertyWidget"));
        dockWidgetContents_10 = new QWidget();
        dockWidgetContents_10->setObjectName(QString::fromUtf8("dockWidgetContents_10"));
        horizontalLayout_3 = new QHBoxLayout(dockWidgetContents_10);
        horizontalLayout_3->setObjectName(QString::fromUtf8("horizontalLayout_3"));
        tabWidget = new QTabWidget(dockWidgetContents_10);
        tabWidget->setObjectName(QString::fromUtf8("tabWidget"));
        tabWidget->setEnabled(true);
        QSizePolicy sizePolicy2(QSizePolicy::Maximum, QSizePolicy::Expanding);
        sizePolicy2.setHorizontalStretch(0);
        sizePolicy2.setVerticalStretch(0);
        sizePolicy2.setHeightForWidth(tabWidget->sizePolicy().hasHeightForWidth());
        tabWidget->setSizePolicy(sizePolicy2);
        Basic = new QWidget();
        Basic->setObjectName(QString::fromUtf8("Basic"));
        label_7 = new QLabel(Basic);
        label_7->setObjectName(QString::fromUtf8("label_7"));
        label_7->setGeometry(QRect(30, 20, 21, 16));
        label_8 = new QLabel(Basic);
        label_8->setObjectName(QString::fromUtf8("label_8"));
        label_8->setGeometry(QRect(30, 50, 21, 16));
        label_9 = new QLabel(Basic);
        label_9->setObjectName(QString::fromUtf8("label_9"));
        label_9->setGeometry(QRect(30, 80, 21, 16));
        label_10 = new QLabel(Basic);
        label_10->setObjectName(QString::fromUtf8("label_10"));
        label_10->setGeometry(QRect(30, 110, 51, 20));
        label_11 = new QLabel(Basic);
        label_11->setObjectName(QString::fromUtf8("label_11"));
        label_11->setGeometry(QRect(30, 140, 51, 20));
        label_12 = new QLabel(Basic);
        label_12->setObjectName(QString::fromUtf8("label_12"));
        label_12->setGeometry(QRect(30, 170, 51, 20));
        label_13 = new QLabel(Basic);
        label_13->setObjectName(QString::fromUtf8("label_13"));
        label_13->setGeometry(QRect(30, 200, 51, 20));
        label_14 = new QLabel(Basic);
        label_14->setObjectName(QString::fromUtf8("label_14"));
        label_14->setGeometry(QRect(30, 230, 51, 20));
        label_15 = new QLabel(Basic);
        label_15->setObjectName(QString::fromUtf8("label_15"));
        label_15->setGeometry(QRect(30, 260, 51, 20));
        pos_x = new QDoubleSpinBox(Basic);
        pos_x->setObjectName(QString::fromUtf8("pos_x"));
        pos_x->setGeometry(QRect(90, 20, 101, 22));
        pos_x->setMinimum(-99.989999999999995);
        pos_y = new QDoubleSpinBox(Basic);
        pos_y->setObjectName(QString::fromUtf8("pos_y"));
        pos_y->setGeometry(QRect(90, 50, 101, 22));
        pos_y->setMinimum(-99.989999999999995);
        pos_z = new QDoubleSpinBox(Basic);
        pos_z->setObjectName(QString::fromUtf8("pos_z"));
        pos_z->setGeometry(QRect(90, 80, 101, 22));
        pos_z->setMinimum(-99.989999999999995);
        scale_x = new QDoubleSpinBox(Basic);
        scale_x->setObjectName(QString::fromUtf8("scale_x"));
        scale_x->setGeometry(QRect(90, 110, 101, 22));
        scale_x->setValue(1.000000000000000);
        scale_y = new QDoubleSpinBox(Basic);
        scale_y->setObjectName(QString::fromUtf8("scale_y"));
        scale_y->setGeometry(QRect(90, 140, 101, 22));
        scale_y->setValue(1.000000000000000);
        scale_z = new QDoubleSpinBox(Basic);
        scale_z->setObjectName(QString::fromUtf8("scale_z"));
        scale_z->setGeometry(QRect(90, 170, 101, 22));
        scale_z->setValue(1.000000000000000);
        angle_x = new QDoubleSpinBox(Basic);
        angle_x->setObjectName(QString::fromUtf8("angle_x"));
        angle_x->setGeometry(QRect(90, 200, 101, 22));
        angle_x->setMinimum(-99.989999999999995);
        angle_y = new QDoubleSpinBox(Basic);
        angle_y->setObjectName(QString::fromUtf8("angle_y"));
        angle_y->setGeometry(QRect(90, 230, 101, 22));
        angle_y->setMinimum(-99.989999999999995);
        angle_z = new QDoubleSpinBox(Basic);
        angle_z->setObjectName(QString::fromUtf8("angle_z"));
        angle_z->setGeometry(QRect(90, 260, 101, 22));
        angle_z->setMinimum(-99.989999999999995);
        colidable = new QCheckBox(Basic);
        colidable->setObjectName(QString::fromUtf8("colidable"));
        colidable->setGeometry(QRect(30, 310, 91, 20));
        freezed = new QCheckBox(Basic);
        freezed->setObjectName(QString::fromUtf8("freezed"));
        freezed->setGeometry(QRect(30, 340, 81, 20));
        freezed->setChecked(true);
        property_apply = new QPushButton(Basic);
        property_apply->setObjectName(QString::fromUtf8("property_apply"));
        property_apply->setGeometry(QRect(10, 390, 91, 32));
        property_reset = new QPushButton(Basic);
        property_reset->setObjectName(QString::fromUtf8("property_reset"));
        property_reset->setGeometry(QRect(100, 390, 91, 32));
        tabWidget->addTab(Basic, QString());
        Material = new QWidget();
        Material->setObjectName(QString::fromUtf8("Material"));
        label_23 = new QLabel(Material);
        label_23->setObjectName(QString::fromUtf8("label_23"));
        label_23->setGeometry(QRect(10, 20, 61, 16));
        ambient_y = new QDoubleSpinBox(Material);
        ambient_y->setObjectName(QString::fromUtf8("ambient_y"));
        ambient_y->setGeometry(QRect(80, 50, 91, 22));
        ambient_y->setDecimals(4);
        ambient_y->setValue(0.005000000000000);
        ambient_z = new QDoubleSpinBox(Material);
        ambient_z->setObjectName(QString::fromUtf8("ambient_z"));
        ambient_z->setGeometry(QRect(80, 80, 91, 22));
        ambient_z->setDecimals(4);
        ambient_z->setValue(0.005000000000000);
        label_24 = new QLabel(Material);
        label_24->setObjectName(QString::fromUtf8("label_24"));
        label_24->setGeometry(QRect(10, 120, 61, 16));
        diffuse_x = new QDoubleSpinBox(Material);
        diffuse_x->setObjectName(QString::fromUtf8("diffuse_x"));
        diffuse_x->setGeometry(QRect(80, 120, 91, 22));
        diffuse_x->setDecimals(4);
        diffuse_x->setValue(0.500000000000000);
        diffuse_y = new QDoubleSpinBox(Material);
        diffuse_y->setObjectName(QString::fromUtf8("diffuse_y"));
        diffuse_y->setGeometry(QRect(80, 150, 91, 22));
        diffuse_y->setDecimals(4);
        diffuse_y->setValue(0.500000000000000);
        diffuse_z = new QDoubleSpinBox(Material);
        diffuse_z->setObjectName(QString::fromUtf8("diffuse_z"));
        diffuse_z->setGeometry(QRect(80, 180, 91, 22));
        diffuse_z->setDecimals(4);
        diffuse_z->setValue(0.500000000000000);
        label_25 = new QLabel(Material);
        label_25->setObjectName(QString::fromUtf8("label_25"));
        label_25->setGeometry(QRect(10, 220, 61, 16));
        specular_x = new QDoubleSpinBox(Material);
        specular_x->setObjectName(QString::fromUtf8("specular_x"));
        specular_x->setGeometry(QRect(80, 220, 91, 22));
        specular_x->setDecimals(4);
        specular_x->setValue(0.796300000000000);
        specular_y = new QDoubleSpinBox(Material);
        specular_y->setObjectName(QString::fromUtf8("specular_y"));
        specular_y->setGeometry(QRect(80, 250, 91, 22));
        specular_y->setDecimals(4);
        specular_y->setValue(0.796300000000000);
        specular_z = new QDoubleSpinBox(Material);
        specular_z->setObjectName(QString::fromUtf8("specular_z"));
        specular_z->setGeometry(QRect(80, 280, 91, 22));
        specular_z->setDecimals(4);
        specular_z->setValue(0.796300000000000);
        material_apply = new QPushButton(Material);
        material_apply->setObjectName(QString::fromUtf8("material_apply"));
        material_apply->setGeometry(QRect(0, 450, 91, 32));
        material_apply->setCheckable(false);
        material_apply->setAutoDefault(false);
        material_apply->setFlat(false);
        material_reset = new QPushButton(Material);
        material_reset->setObjectName(QString::fromUtf8("material_reset"));
        material_reset->setGeometry(QRect(100, 450, 91, 32));
        verticalLayoutWidget = new QWidget(Material);
        verticalLayoutWidget->setObjectName(QString::fromUtf8("verticalLayoutWidget"));
        verticalLayoutWidget->setGeometry(QRect(10, 380, 181, 61));
        verticalLayout = new QVBoxLayout(verticalLayoutWidget);
        verticalLayout->setObjectName(QString::fromUtf8("verticalLayout"));
        verticalLayout->setContentsMargins(0, 0, 0, 0);
        axis_aligned_box = new QRadioButton(verticalLayoutWidget);
        axis_aligned_box->setObjectName(QString::fromUtf8("axis_aligned_box"));
        axis_aligned_box->setChecked(true);

        verticalLayout->addWidget(axis_aligned_box);

        sphere_box = new QRadioButton(verticalLayoutWidget);
        sphere_box->setObjectName(QString::fromUtf8("sphere_box"));

        verticalLayout->addWidget(sphere_box);

        gridLayoutWidget_2 = new QWidget(Material);
        gridLayoutWidget_2->setObjectName(QString::fromUtf8("gridLayoutWidget_2"));
        gridLayoutWidget_2->setGeometry(QRect(0, 310, 209, 61));
        gridLayout_2 = new QGridLayout(gridLayoutWidget_2);
        gridLayout_2->setObjectName(QString::fromUtf8("gridLayout_2"));
        gridLayout_2->setContentsMargins(0, 0, 0, 0);
        cloth = new QRadioButton(gridLayoutWidget_2);
        cloth->setObjectName(QString::fromUtf8("cloth"));

        gridLayout_2->addWidget(cloth, 0, 0, 1, 1);

        rigid_body = new QRadioButton(gridLayoutWidget_2);
        rigid_body->setObjectName(QString::fromUtf8("rigid_body"));
        rigid_body->setChecked(false);

        gridLayout_2->addWidget(rigid_body, 0, 1, 1, 1);

        elastic_body = new QRadioButton(gridLayoutWidget_2);
        elastic_body->setObjectName(QString::fromUtf8("elastic_body"));

        gridLayout_2->addWidget(elastic_body, 1, 0, 1, 1);

        fluid = new QRadioButton(gridLayoutWidget_2);
        fluid->setObjectName(QString::fromUtf8("fluid"));

        gridLayout_2->addWidget(fluid, 1, 1, 1, 1);

        ambient_x = new QDoubleSpinBox(Material);
        ambient_x->setObjectName(QString::fromUtf8("ambient_x"));
        ambient_x->setGeometry(QRect(80, 20, 91, 22));
        ambient_x->setDecimals(4);
        ambient_x->setValue(0.005000000000000);
        tabWidget->addTab(Material, QString());
        Simulation = new QWidget();
        Simulation->setObjectName(QString::fromUtf8("Simulation"));
        gravity_acc = new QDoubleSpinBox(Simulation);
        gravity_acc->setObjectName(QString::fromUtf8("gravity_acc"));
        gravity_acc->setGeometry(QRect(80, 150, 91, 22));
        gravity_acc->setValue(9.800000000000001);
        label_16 = new QLabel(Simulation);
        label_16->setObjectName(QString::fromUtf8("label_16"));
        label_16->setGeometry(QRect(10, 120, 60, 16));
        label_17 = new QLabel(Simulation);
        label_17->setObjectName(QString::fromUtf8("label_17"));
        label_17->setGeometry(QRect(30, 150, 31, 16));
        gravity_x = new QDoubleSpinBox(Simulation);
        gravity_x->setObjectName(QString::fromUtf8("gravity_x"));
        gravity_x->setGeometry(QRect(80, 190, 91, 22));
        gravity_y = new QDoubleSpinBox(Simulation);
        gravity_y->setObjectName(QString::fromUtf8("gravity_y"));
        gravity_y->setGeometry(QRect(80, 230, 91, 22));
        gravity_y->setMinimum(-99.989999999999995);
        gravity_y->setValue(-1.000000000000000);
        gravity_z = new QDoubleSpinBox(Simulation);
        gravity_z->setObjectName(QString::fromUtf8("gravity_z"));
        gravity_z->setGeometry(QRect(80, 270, 91, 22));
        label_18 = new QLabel(Simulation);
        label_18->setObjectName(QString::fromUtf8("label_18"));
        label_18->setGeometry(QRect(30, 190, 41, 16));
        label_19 = new QLabel(Simulation);
        label_19->setObjectName(QString::fromUtf8("label_19"));
        label_19->setGeometry(QRect(30, 230, 41, 16));
        label_20 = new QLabel(Simulation);
        label_20->setObjectName(QString::fromUtf8("label_20"));
        label_20->setGeometry(QRect(30, 270, 41, 16));
        label_21 = new QLabel(Simulation);
        label_21->setObjectName(QString::fromUtf8("label_21"));
        label_21->setGeometry(QRect(10, 20, 60, 16));
        fps = new QDoubleSpinBox(Simulation);
        fps->setObjectName(QString::fromUtf8("fps"));
        fps->setGeometry(QRect(80, 20, 81, 22));
        fps->setValue(30.000000000000000);
        label_22 = new QLabel(Simulation);
        label_22->setObjectName(QString::fromUtf8("label_22"));
        label_22->setGeometry(QRect(10, 60, 101, 16));
        sim_time = new QDoubleSpinBox(Simulation);
        sim_time->setObjectName(QString::fromUtf8("sim_time"));
        sim_time->setGeometry(QRect(80, 90, 81, 22));
        sim_start = new QPushButton(Simulation);
        sim_start->setObjectName(QString::fromUtf8("sim_start"));
        sim_start->setGeometry(QRect(10, 340, 91, 32));
        sim_start->setAutoDefault(false);
        sim_start->setFlat(false);
        sim_cancel = new QPushButton(Simulation);
        sim_cancel->setObjectName(QString::fromUtf8("sim_cancel"));
        sim_cancel->setGeometry(QRect(100, 340, 91, 32));
        sim_cancel->setFlat(false);
        sim_reset = new QPushButton(Simulation);
        sim_reset->setObjectName(QString::fromUtf8("sim_reset"));
        sim_reset->setGeometry(QRect(10, 370, 181, 32));
        tabWidget->addTab(Simulation, QString());

        horizontalLayout_3->addWidget(tabWidget);

        propertyWidget->setWidget(dockWidgetContents_10);
        MainWindow->addDockWidget(Qt::RightDockWidgetArea, propertyWidget);
        sceneNodeWidget = new QDockWidget(MainWindow);
        sceneNodeWidget->setObjectName(QString::fromUtf8("sceneNodeWidget"));
        dockWidgetContents = new QWidget();
        dockWidgetContents->setObjectName(QString::fromUtf8("dockWidgetContents"));
        horizontalLayout_5 = new QHBoxLayout(dockWidgetContents);
        horizontalLayout_5->setObjectName(QString::fromUtf8("horizontalLayout_5"));
        treeView = new QTreeView(dockWidgetContents);
        treeView->setObjectName(QString::fromUtf8("treeView"));
        treeView->setFocusPolicy(Qt::ClickFocus);

        horizontalLayout_5->addWidget(treeView);

        sceneNodeWidget->setWidget(dockWidgetContents);
        MainWindow->addDockWidget(Qt::LeftDockWidgetArea, sceneNodeWidget);
        assetWidget = new QDockWidget(MainWindow);
        assetWidget->setObjectName(QString::fromUtf8("assetWidget"));
        assetWidget->setAcceptDrops(false);
        assetWidget->setLayoutDirection(Qt::LeftToRight);
        assetWidget->setFloating(false);
        dockWidgetContents_2 = new QWidget();
        dockWidgetContents_2->setObjectName(QString::fromUtf8("dockWidgetContents_2"));
        horizontalLayout_4 = new QHBoxLayout(dockWidgetContents_2);
        horizontalLayout_4->setObjectName(QString::fromUtf8("horizontalLayout_4"));
        scrollArea = new QScrollArea(dockWidgetContents_2);
        scrollArea->setObjectName(QString::fromUtf8("scrollArea"));
        scrollArea->setFocusPolicy(Qt::ClickFocus);
        scrollArea->setWidgetResizable(true);
        scrollAreaWidgetContents = new QWidget();
        scrollAreaWidgetContents->setObjectName(QString::fromUtf8("scrollAreaWidgetContents"));
        scrollAreaWidgetContents->setGeometry(QRect(0, 0, 998, 72));
        scrollArea->setWidget(scrollAreaWidgetContents);

        horizontalLayout_4->addWidget(scrollArea);

        assetWidget->setWidget(dockWidgetContents_2);
        MainWindow->addDockWidget(Qt::BottomDockWidgetArea, assetWidget);

        menubar->addAction(menuFile->menuAction());
        menubar->addAction(menuMesh->menuAction());
        menubar->addAction(menuView->menuAction());
        menubar->addAction(menuRender->menuAction());
        menubar->addAction(menuMaterial->menuAction());
        menuFile->addAction(actionload_file_obj);
        menuFile->addAction(actionLoad_Points_Cloud);
        menuFile->addAction(actionLoad_GLTF);
        menuMesh->addAction(actionUV_map);
        menuView->addAction(actionPoints_Mode);
        menuView->addAction(actionEdges_Mode);
        menuView->addAction(actionFaces_Mode);
        menuRender->addAction(actionGlobal_Illumination);
        menuMaterial->addAction(actionCreate_Material);

        retranslateUi(MainWindow);

        tabWidget->setCurrentIndex(0);
        property_apply->setDefault(true);
        material_apply->setDefault(true);
        sim_start->setDefault(true);


        QMetaObject::connectSlotsByName(MainWindow);
    } // setupUi

    void retranslateUi(QMainWindow *MainWindow)
    {
        MainWindow->setWindowTitle(QCoreApplication::translate("MainWindow", "Vernon", nullptr));
        actionload_file_obj->setText(QCoreApplication::translate("MainWindow", "Load Object", nullptr));
        actionUV_map->setText(QCoreApplication::translate("MainWindow", "UV map", nullptr));
        actionLoad_Points_Cloud->setText(QCoreApplication::translate("MainWindow", "Load Points Cloud", nullptr));
        actionPoints_Mode->setText(QCoreApplication::translate("MainWindow", "Points Mode", nullptr));
        actionEdges_Mode->setText(QCoreApplication::translate("MainWindow", "Edges Mode", nullptr));
        actionFaces_Mode->setText(QCoreApplication::translate("MainWindow", "Faces Mode", nullptr));
        actionLoad_GLTF->setText(QCoreApplication::translate("MainWindow", "Load GLTF", nullptr));
        actionGlobal_Illumination->setText(QCoreApplication::translate("MainWindow", "Global Illumination", nullptr));
        actionCreate_Material->setText(QCoreApplication::translate("MainWindow", "Create Material", nullptr));
        viewStroke->setText(QCoreApplication::translate("MainWindow", "Choose", nullptr));
        moveStroke->setText(QCoreApplication::translate("MainWindow", "Move Stroke", nullptr));
        engraveStroke->setText(QCoreApplication::translate("MainWindow", "Engrave Stroke", nullptr));
        reliefStroke->setText(QCoreApplication::translate("MainWindow", "Relief Stroke", nullptr));
        extrusionStroke->setText(QCoreApplication::translate("MainWindow", "Extrusion Stroke", nullptr));
        creaveStroke->setText(QCoreApplication::translate("MainWindow", "Creave Stroke", nullptr));
        shadingStroke->setText(QCoreApplication::translate("MainWindow", "Shading Stroke", nullptr));
        menuFile->setTitle(QCoreApplication::translate("MainWindow", "File", nullptr));
        menuMesh->setTitle(QCoreApplication::translate("MainWindow", "Mesh", nullptr));
        menuView->setTitle(QCoreApplication::translate("MainWindow", "View", nullptr));
        menuRender->setTitle(QCoreApplication::translate("MainWindow", "Render", nullptr));
        menuMaterial->setTitle(QCoreApplication::translate("MainWindow", "Material", nullptr));
        createProject->setText(QCoreApplication::translate("MainWindow", "New", nullptr));
        openProject->setText(QCoreApplication::translate("MainWindow", "Open", nullptr));
        Curve->setText(QCoreApplication::translate("MainWindow", "Curve", nullptr));
        label_3->setText(QCoreApplication::translate("MainWindow", "Smooth Level", nullptr));
        label_6->setText(QCoreApplication::translate("MainWindow", "Simplify", nullptr));
        Cube->setText(QCoreApplication::translate("MainWindow", "Cube", nullptr));
        globalSmooth->setText(QCoreApplication::translate("MainWindow", "Global Smooth", nullptr));
        label_26->setText(QCoreApplication::translate("MainWindow", "Subdivision Level", nullptr));
        Plane->setText(QCoreApplication::translate("MainWindow", "Plane", nullptr));
        saveChange->setText(QCoreApplication::translate("MainWindow", "Save", nullptr));
        Sphere->setText(QCoreApplication::translate("MainWindow", "Sphere", nullptr));
        label_4->setText(QCoreApplication::translate("MainWindow", "Generate Points ", nullptr));
        Delaunay->setText(QCoreApplication::translate("MainWindow", "Delaunay", nullptr));
        Voronoi->setText(QCoreApplication::translate("MainWindow", "Voronoi", nullptr));
        label_7->setText(QCoreApplication::translate("MainWindow", "X", nullptr));
        label_8->setText(QCoreApplication::translate("MainWindow", "Y", nullptr));
        label_9->setText(QCoreApplication::translate("MainWindow", "Z", nullptr));
        label_10->setText(QCoreApplication::translate("MainWindow", "Scale X", nullptr));
        label_11->setText(QCoreApplication::translate("MainWindow", "Scale Y", nullptr));
        label_12->setText(QCoreApplication::translate("MainWindow", "Scale Z", nullptr));
        label_13->setText(QCoreApplication::translate("MainWindow", "Angle X", nullptr));
        label_14->setText(QCoreApplication::translate("MainWindow", "Angle Y", nullptr));
        label_15->setText(QCoreApplication::translate("MainWindow", "Angle Z", nullptr));
        colidable->setText(QCoreApplication::translate("MainWindow", " Colidable", nullptr));
        freezed->setText(QCoreApplication::translate("MainWindow", " Freezed", nullptr));
        property_apply->setText(QCoreApplication::translate("MainWindow", "Apply", nullptr));
        property_reset->setText(QCoreApplication::translate("MainWindow", "Reset", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(Basic), QCoreApplication::translate("MainWindow", "Tab 1", nullptr));
        label_23->setText(QCoreApplication::translate("MainWindow", "Ambient", nullptr));
        label_24->setText(QCoreApplication::translate("MainWindow", "Diffuse", nullptr));
        label_25->setText(QCoreApplication::translate("MainWindow", "Specular", nullptr));
        material_apply->setText(QCoreApplication::translate("MainWindow", "Apply", nullptr));
        material_reset->setText(QCoreApplication::translate("MainWindow", "Reset", nullptr));
        axis_aligned_box->setText(QCoreApplication::translate("MainWindow", "Axis Aligned BoundBox", nullptr));
        sphere_box->setText(QCoreApplication::translate("MainWindow", "Sphere BoundBox", nullptr));
        cloth->setText(QCoreApplication::translate("MainWindow", "Cloth", nullptr));
        rigid_body->setText(QCoreApplication::translate("MainWindow", "Rigid Body", nullptr));
        elastic_body->setText(QCoreApplication::translate("MainWindow", "Elastic Body", nullptr));
        fluid->setText(QCoreApplication::translate("MainWindow", "Fluid", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(Material), QCoreApplication::translate("MainWindow", "\351\241\265", nullptr));
        label_16->setText(QCoreApplication::translate("MainWindow", "Gravity:", nullptr));
        label_17->setText(QCoreApplication::translate("MainWindow", "g", nullptr));
        label_18->setText(QCoreApplication::translate("MainWindow", "X", nullptr));
        label_19->setText(QCoreApplication::translate("MainWindow", "Y", nullptr));
        label_20->setText(QCoreApplication::translate("MainWindow", "Z", nullptr));
        label_21->setText(QCoreApplication::translate("MainWindow", "Frame", nullptr));
        label_22->setText(QCoreApplication::translate("MainWindow", "Simulation Time:", nullptr));
        sim_start->setText(QCoreApplication::translate("MainWindow", "Start", nullptr));
        sim_cancel->setText(QCoreApplication::translate("MainWindow", "Cancel", nullptr));
        sim_reset->setText(QCoreApplication::translate("MainWindow", "Reset", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(Simulation), QCoreApplication::translate("MainWindow", "Tab 2", nullptr));
    } // retranslateUi

};

namespace Ui {
    class MainWindow: public Ui_MainWindow {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MAINWINDOW_H
