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
#include <QtWidgets/QDoubleSpinBox>
#include <QtWidgets/QFrame>
#include <QtWidgets/QLabel>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QSpinBox>
#include <QtWidgets/QStatusBar>
#include <QtWidgets/QTabWidget>
#include <QtWidgets/QToolButton>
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
    QWidget *centralwidget;
    QFrame *line_2;
    QTabWidget *tabWidget;
    QWidget *tab1;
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
    QWidget *tab2;
    QCheckBox *is_collidable;
    QCheckBox *is_fixed;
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
    QSpinBox *smoothLevel;
    QLabel *label_3;
    QCheckBox *globalSmooth;
    QLabel *label_2;
    QSpinBox *LOD;
    QFrame *line_4;
    QLabel *label_6;
    QLabel *label_5;
    QFrame *line_5;
    QToolButton *Sphere;
    QLabel *label_4;
    QFrame *line_3;
    QCheckBox *Voronoi;
    QToolButton *Plane;
    QFrame *line;
    QToolButton *Cube;
    QLabel *label;
    QSpinBox *pointsCount;
    QToolButton *Curve;
    QCheckBox *Delaunay;
    MyOpenGLWidget *openGLWidget;
    QMenuBar *menubar;
    QMenu *menuFile;
    QMenu *menuMesh;
    QMenu *menuView;
    QStatusBar *statusbar;

    void setupUi(QMainWindow *MainWindow)
    {
        if (MainWindow->objectName().isEmpty())
            MainWindow->setObjectName(QString::fromUtf8("MainWindow"));
        MainWindow->resize(1024, 680);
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
        centralwidget = new QWidget(MainWindow);
        centralwidget->setObjectName(QString::fromUtf8("centralwidget"));
        line_2 = new QFrame(centralwidget);
        line_2->setObjectName(QString::fromUtf8("line_2"));
        line_2->setGeometry(QRect(780, 110, 20, 521));
        line_2->setFrameShape(QFrame::VLine);
        line_2->setFrameShadow(QFrame::Sunken);
        tabWidget = new QTabWidget(centralwidget);
        tabWidget->setObjectName(QString::fromUtf8("tabWidget"));
        tabWidget->setGeometry(QRect(799, 109, 211, 511));
        tab1 = new QWidget();
        tab1->setObjectName(QString::fromUtf8("tab1"));
        label_7 = new QLabel(tab1);
        label_7->setObjectName(QString::fromUtf8("label_7"));
        label_7->setGeometry(QRect(30, 20, 21, 16));
        label_8 = new QLabel(tab1);
        label_8->setObjectName(QString::fromUtf8("label_8"));
        label_8->setGeometry(QRect(30, 50, 21, 16));
        label_9 = new QLabel(tab1);
        label_9->setObjectName(QString::fromUtf8("label_9"));
        label_9->setGeometry(QRect(30, 80, 21, 16));
        label_10 = new QLabel(tab1);
        label_10->setObjectName(QString::fromUtf8("label_10"));
        label_10->setGeometry(QRect(30, 110, 51, 20));
        label_11 = new QLabel(tab1);
        label_11->setObjectName(QString::fromUtf8("label_11"));
        label_11->setGeometry(QRect(30, 140, 51, 20));
        label_12 = new QLabel(tab1);
        label_12->setObjectName(QString::fromUtf8("label_12"));
        label_12->setGeometry(QRect(30, 170, 51, 20));
        label_13 = new QLabel(tab1);
        label_13->setObjectName(QString::fromUtf8("label_13"));
        label_13->setGeometry(QRect(30, 200, 51, 20));
        label_14 = new QLabel(tab1);
        label_14->setObjectName(QString::fromUtf8("label_14"));
        label_14->setGeometry(QRect(30, 230, 51, 20));
        label_15 = new QLabel(tab1);
        label_15->setObjectName(QString::fromUtf8("label_15"));
        label_15->setGeometry(QRect(30, 260, 51, 20));
        pos_x = new QDoubleSpinBox(tab1);
        pos_x->setObjectName(QString::fromUtf8("pos_x"));
        pos_x->setGeometry(QRect(90, 20, 101, 22));
        pos_x->setMinimum(-99.989999999999995);
        pos_y = new QDoubleSpinBox(tab1);
        pos_y->setObjectName(QString::fromUtf8("pos_y"));
        pos_y->setGeometry(QRect(90, 50, 101, 22));
        pos_y->setMinimum(-99.989999999999995);
        pos_z = new QDoubleSpinBox(tab1);
        pos_z->setObjectName(QString::fromUtf8("pos_z"));
        pos_z->setGeometry(QRect(90, 80, 101, 22));
        pos_z->setMinimum(-99.989999999999995);
        scale_x = new QDoubleSpinBox(tab1);
        scale_x->setObjectName(QString::fromUtf8("scale_x"));
        scale_x->setGeometry(QRect(90, 110, 101, 22));
        scale_x->setValue(1.000000000000000);
        scale_y = new QDoubleSpinBox(tab1);
        scale_y->setObjectName(QString::fromUtf8("scale_y"));
        scale_y->setGeometry(QRect(90, 140, 101, 22));
        scale_y->setValue(1.000000000000000);
        scale_z = new QDoubleSpinBox(tab1);
        scale_z->setObjectName(QString::fromUtf8("scale_z"));
        scale_z->setGeometry(QRect(90, 170, 101, 22));
        scale_z->setValue(1.000000000000000);
        angle_x = new QDoubleSpinBox(tab1);
        angle_x->setObjectName(QString::fromUtf8("angle_x"));
        angle_x->setGeometry(QRect(90, 200, 101, 22));
        angle_x->setMinimum(-99.989999999999995);
        angle_y = new QDoubleSpinBox(tab1);
        angle_y->setObjectName(QString::fromUtf8("angle_y"));
        angle_y->setGeometry(QRect(90, 230, 101, 22));
        angle_y->setMinimum(-99.989999999999995);
        angle_z = new QDoubleSpinBox(tab1);
        angle_z->setObjectName(QString::fromUtf8("angle_z"));
        angle_z->setGeometry(QRect(90, 260, 101, 22));
        angle_z->setMinimum(-99.989999999999995);
        tabWidget->addTab(tab1, QString());
        tab2 = new QWidget();
        tab2->setObjectName(QString::fromUtf8("tab2"));
        is_collidable = new QCheckBox(tab2);
        is_collidable->setObjectName(QString::fromUtf8("is_collidable"));
        is_collidable->setGeometry(QRect(30, 320, 131, 20));
        is_fixed = new QCheckBox(tab2);
        is_fixed->setObjectName(QString::fromUtf8("is_fixed"));
        is_fixed->setGeometry(QRect(30, 350, 131, 20));
        is_fixed->setChecked(true);
        is_fixed->setTristate(false);
        gravity_acc = new QDoubleSpinBox(tab2);
        gravity_acc->setObjectName(QString::fromUtf8("gravity_acc"));
        gravity_acc->setGeometry(QRect(80, 150, 91, 22));
        gravity_acc->setValue(9.800000000000001);
        label_16 = new QLabel(tab2);
        label_16->setObjectName(QString::fromUtf8("label_16"));
        label_16->setGeometry(QRect(10, 120, 60, 16));
        label_17 = new QLabel(tab2);
        label_17->setObjectName(QString::fromUtf8("label_17"));
        label_17->setGeometry(QRect(30, 150, 31, 16));
        gravity_x = new QDoubleSpinBox(tab2);
        gravity_x->setObjectName(QString::fromUtf8("gravity_x"));
        gravity_x->setGeometry(QRect(80, 190, 91, 22));
        gravity_y = new QDoubleSpinBox(tab2);
        gravity_y->setObjectName(QString::fromUtf8("gravity_y"));
        gravity_y->setGeometry(QRect(80, 230, 91, 22));
        gravity_y->setMinimum(-99.989999999999995);
        gravity_y->setValue(-1.000000000000000);
        gravity_z = new QDoubleSpinBox(tab2);
        gravity_z->setObjectName(QString::fromUtf8("gravity_z"));
        gravity_z->setGeometry(QRect(80, 270, 91, 22));
        label_18 = new QLabel(tab2);
        label_18->setObjectName(QString::fromUtf8("label_18"));
        label_18->setGeometry(QRect(30, 190, 41, 16));
        label_19 = new QLabel(tab2);
        label_19->setObjectName(QString::fromUtf8("label_19"));
        label_19->setGeometry(QRect(30, 230, 41, 16));
        label_20 = new QLabel(tab2);
        label_20->setObjectName(QString::fromUtf8("label_20"));
        label_20->setGeometry(QRect(30, 270, 41, 16));
        label_21 = new QLabel(tab2);
        label_21->setObjectName(QString::fromUtf8("label_21"));
        label_21->setGeometry(QRect(10, 20, 60, 16));
        fps = new QDoubleSpinBox(tab2);
        fps->setObjectName(QString::fromUtf8("fps"));
        fps->setGeometry(QRect(80, 20, 81, 22));
        fps->setValue(30.000000000000000);
        label_22 = new QLabel(tab2);
        label_22->setObjectName(QString::fromUtf8("label_22"));
        label_22->setGeometry(QRect(10, 60, 101, 16));
        sim_time = new QDoubleSpinBox(tab2);
        sim_time->setObjectName(QString::fromUtf8("sim_time"));
        sim_time->setGeometry(QRect(80, 90, 81, 22));
        sim_start = new QPushButton(tab2);
        sim_start->setObjectName(QString::fromUtf8("sim_start"));
        sim_start->setGeometry(QRect(10, 390, 91, 32));
        sim_start->setAutoDefault(false);
        sim_start->setFlat(false);
        sim_cancel = new QPushButton(tab2);
        sim_cancel->setObjectName(QString::fromUtf8("sim_cancel"));
        sim_cancel->setGeometry(QRect(100, 390, 91, 32));
        sim_cancel->setFlat(false);
        sim_reset = new QPushButton(tab2);
        sim_reset->setObjectName(QString::fromUtf8("sim_reset"));
        sim_reset->setGeometry(QRect(10, 430, 181, 32));
        tabWidget->addTab(tab2, QString());
        smoothLevel = new QSpinBox(centralwidget);
        smoothLevel->setObjectName(QString::fromUtf8("smoothLevel"));
        smoothLevel->setGeometry(QRect(139, 17, 36, 21));
        QSizePolicy sizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        sizePolicy.setHorizontalStretch(0);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(smoothLevel->sizePolicy().hasHeightForWidth());
        smoothLevel->setSizePolicy(sizePolicy);
        label_3 = new QLabel(centralwidget);
        label_3->setObjectName(QString::fromUtf8("label_3"));
        label_3->setGeometry(QRect(88, 15, 34, 16));
        label_3->setFont(font);
        label_3->setTextFormat(Qt::AutoText);
        globalSmooth = new QCheckBox(centralwidget);
        globalSmooth->setObjectName(QString::fromUtf8("globalSmooth"));
        globalSmooth->setGeometry(QRect(207, 18, 109, 19));
        globalSmooth->setFont(font);
        label_2 = new QLabel(centralwidget);
        label_2->setObjectName(QString::fromUtf8("label_2"));
        label_2->setGeometry(QRect(332, 15, 69, 16));
        QFont font1;
        font1.setPointSize(10);
        label_2->setFont(font1);
        LOD = new QSpinBox(centralwidget);
        LOD->setObjectName(QString::fromUtf8("LOD"));
        LOD->setGeometry(QRect(139, 54, 58, 21));
        sizePolicy.setHeightForWidth(LOD->sizePolicy().hasHeightForWidth());
        LOD->setSizePolicy(sizePolicy);
        LOD->setMaximum(10000);
        line_4 = new QFrame(centralwidget);
        line_4->setObjectName(QString::fromUtf8("line_4"));
        line_4->setGeometry(QRect(541, 15, 16, 25));
        line_4->setFrameShape(QFrame::VLine);
        line_4->setFrameShadow(QFrame::Sunken);
        label_6 = new QLabel(centralwidget);
        label_6->setObjectName(QString::fromUtf8("label_6"));
        label_6->setGeometry(QRect(88, 52, 43, 16));
        label_6->setFont(font);
        label_6->setTextFormat(Qt::AutoText);
        label_5 = new QLabel(centralwidget);
        label_5->setObjectName(QString::fromUtf8("label_5"));
        label_5->setGeometry(QRect(555, 15, 60, 16));
        label_5->setFont(font1);
        line_5 = new QFrame(centralwidget);
        line_5->setObjectName(QString::fromUtf8("line_5"));
        line_5->setGeometry(QRect(541, 52, 16, 25));
        line_5->setFrameShape(QFrame::VLine);
        line_5->setFrameShadow(QFrame::Sunken);
        Sphere = new QToolButton(centralwidget);
        Sphere->setObjectName(QString::fromUtf8("Sphere"));
        Sphere->setGeometry(QRect(733, 52, 57, 25));
        sizePolicy.setHeightForWidth(Sphere->sizePolicy().hasHeightForWidth());
        Sphere->setSizePolicy(sizePolicy);
        Sphere->setFont(font);
        label_4 = new QLabel(centralwidget);
        label_4->setObjectName(QString::fromUtf8("label_4"));
        label_4->setGeometry(QRect(332, 52, 64, 16));
        label_4->setFont(font);
        line_3 = new QFrame(centralwidget);
        line_3->setObjectName(QString::fromUtf8("line_3"));
        line_3->setGeometry(QRect(318, 52, 16, 25));
        line_3->setFrameShape(QFrame::VLine);
        line_3->setFrameShadow(QFrame::Sunken);
        Voronoi = new QCheckBox(centralwidget);
        Voronoi->setObjectName(QString::fromUtf8("Voronoi"));
        Voronoi->setGeometry(QRect(461, 55, 69, 19));
        sizePolicy.setHeightForWidth(Voronoi->sizePolicy().hasHeightForWidth());
        Voronoi->setSizePolicy(sizePolicy);
        Voronoi->setFont(font);
        Plane = new QToolButton(centralwidget);
        Plane->setObjectName(QString::fromUtf8("Plane"));
        Plane->setGeometry(QRect(625, 52, 48, 25));
        sizePolicy.setHeightForWidth(Plane->sizePolicy().hasHeightForWidth());
        Plane->setSizePolicy(sizePolicy);
        Plane->setFont(font);
        line = new QFrame(centralwidget);
        line->setObjectName(QString::fromUtf8("line"));
        line->setGeometry(QRect(318, 15, 16, 25));
        line->setFrameShape(QFrame::VLine);
        line->setFrameShadow(QFrame::Sunken);
        Cube = new QToolButton(centralwidget);
        Cube->setObjectName(QString::fromUtf8("Cube"));
        Cube->setGeometry(QRect(625, 15, 47, 25));
        sizePolicy.setHeightForWidth(Cube->sizePolicy().hasHeightForWidth());
        Cube->setSizePolicy(sizePolicy);
        Cube->setFont(font);
        label = new QLabel(centralwidget);
        label->setObjectName(QString::fromUtf8("label"));
        label->setGeometry(QRect(13, 15, 65, 16));
        QSizePolicy sizePolicy1(QSizePolicy::Fixed, QSizePolicy::Preferred);
        sizePolicy1.setHorizontalStretch(0);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(label->sizePolicy().hasHeightForWidth());
        label->setSizePolicy(sizePolicy1);
        label->setFont(font1);
        label->setTextFormat(Qt::AutoText);
        pointsCount = new QSpinBox(centralwidget);
        pointsCount->setObjectName(QString::fromUtf8("pointsCount"));
        pointsCount->setGeometry(QRect(409, 54, 44, 21));
        sizePolicy.setHeightForWidth(pointsCount->sizePolicy().hasHeightForWidth());
        pointsCount->setSizePolicy(sizePolicy);
        pointsCount->setMaximum(999);
        Curve = new QToolButton(centralwidget);
        Curve->setObjectName(QString::fromUtf8("Curve"));
        Curve->setGeometry(QRect(733, 15, 50, 25));
        sizePolicy.setHeightForWidth(Curve->sizePolicy().hasHeightForWidth());
        Curve->setSizePolicy(sizePolicy);
        Curve->setFont(font);
        Delaunay = new QCheckBox(centralwidget);
        Delaunay->setObjectName(QString::fromUtf8("Delaunay"));
        Delaunay->setGeometry(QRect(461, 18, 78, 19));
        sizePolicy.setHeightForWidth(Delaunay->sizePolicy().hasHeightForWidth());
        Delaunay->setSizePolicy(sizePolicy);
        Delaunay->setFont(font);
        openGLWidget = new MyOpenGLWidget(centralwidget);
        openGLWidget->setObjectName(QString::fromUtf8("openGLWidget"));
        openGLWidget->setGeometry(QRect(10, 108, 771, 521));
        MainWindow->setCentralWidget(centralwidget);
        menubar = new QMenuBar(MainWindow);
        menubar->setObjectName(QString::fromUtf8("menubar"));
        menubar->setGeometry(QRect(0, 0, 1024, 22));
        menuFile = new QMenu(menubar);
        menuFile->setObjectName(QString::fromUtf8("menuFile"));
        menuMesh = new QMenu(menubar);
        menuMesh->setObjectName(QString::fromUtf8("menuMesh"));
        menuView = new QMenu(menubar);
        menuView->setObjectName(QString::fromUtf8("menuView"));
        MainWindow->setMenuBar(menubar);
        statusbar = new QStatusBar(MainWindow);
        statusbar->setObjectName(QString::fromUtf8("statusbar"));
        MainWindow->setStatusBar(statusbar);

        menubar->addAction(menuFile->menuAction());
        menubar->addAction(menuMesh->menuAction());
        menubar->addAction(menuView->menuAction());
        menuFile->addAction(actionload_file_obj);
        menuFile->addAction(actionLoad_Points_Cloud);
        menuMesh->addAction(actionUV_map);
        menuView->addAction(actionPoints_Mode);
        menuView->addAction(actionEdges_Mode);
        menuView->addAction(actionFaces_Mode);

        retranslateUi(MainWindow);

        tabWidget->setCurrentIndex(1);
        sim_start->setDefault(true);


        QMetaObject::connectSlotsByName(MainWindow);
    } // setupUi

    void retranslateUi(QMainWindow *MainWindow)
    {
        MainWindow->setWindowTitle(QCoreApplication::translate("MainWindow", "Metaverse", nullptr));
        actionload_file_obj->setText(QCoreApplication::translate("MainWindow", "Load Object", nullptr));
        actionUV_map->setText(QCoreApplication::translate("MainWindow", "UV map", nullptr));
        actionLoad_Points_Cloud->setText(QCoreApplication::translate("MainWindow", "Load Points Cloud", nullptr));
        actionPoints_Mode->setText(QCoreApplication::translate("MainWindow", "Points Mode", nullptr));
        actionEdges_Mode->setText(QCoreApplication::translate("MainWindow", "Edges Mode", nullptr));
        actionFaces_Mode->setText(QCoreApplication::translate("MainWindow", "Faces Mode", nullptr));
        label_7->setText(QCoreApplication::translate("MainWindow", "X", nullptr));
        label_8->setText(QCoreApplication::translate("MainWindow", "Y", nullptr));
        label_9->setText(QCoreApplication::translate("MainWindow", "Z", nullptr));
        label_10->setText(QCoreApplication::translate("MainWindow", "Scale X", nullptr));
        label_11->setText(QCoreApplication::translate("MainWindow", "Scale Y", nullptr));
        label_12->setText(QCoreApplication::translate("MainWindow", "Scale Z", nullptr));
        label_13->setText(QCoreApplication::translate("MainWindow", "Angle X", nullptr));
        label_14->setText(QCoreApplication::translate("MainWindow", "Angle Y", nullptr));
        label_15->setText(QCoreApplication::translate("MainWindow", "Angle Z", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tab1), QCoreApplication::translate("MainWindow", "Tab 1", nullptr));
        is_collidable->setText(QCoreApplication::translate("MainWindow", "Is_collidable", nullptr));
        is_fixed->setText(QCoreApplication::translate("MainWindow", "Is_fixed", nullptr));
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
        tabWidget->setTabText(tabWidget->indexOf(tab2), QCoreApplication::translate("MainWindow", "Tab 2", nullptr));
        label_3->setText(QCoreApplication::translate("MainWindow", " Level", nullptr));
        globalSmooth->setText(QCoreApplication::translate("MainWindow", "Global Smooth", nullptr));
        label_2->setText(QCoreApplication::translate("MainWindow", "Mesh Improve", nullptr));
        label_6->setText(QCoreApplication::translate("MainWindow", "Reduce", nullptr));
        label_5->setText(QCoreApplication::translate("MainWindow", "Basic Shape", nullptr));
        Sphere->setText(QCoreApplication::translate("MainWindow", "Sphere", nullptr));
        label_4->setText(QCoreApplication::translate("MainWindow", "       Points ", nullptr));
        Voronoi->setText(QCoreApplication::translate("MainWindow", "Voronoi", nullptr));
        Plane->setText(QCoreApplication::translate("MainWindow", "Plane", nullptr));
        Cube->setText(QCoreApplication::translate("MainWindow", "Cube", nullptr));
        label->setText(QCoreApplication::translate("MainWindow", "Mesh Modify ", nullptr));
        Curve->setText(QCoreApplication::translate("MainWindow", "Curve", nullptr));
        Delaunay->setText(QCoreApplication::translate("MainWindow", "Delaunay", nullptr));
        menuFile->setTitle(QCoreApplication::translate("MainWindow", "File", nullptr));
        menuMesh->setTitle(QCoreApplication::translate("MainWindow", "Mesh", nullptr));
        menuView->setTitle(QCoreApplication::translate("MainWindow", "View", nullptr));
    } // retranslateUi

};

namespace Ui {
    class MainWindow: public Ui_MainWindow {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MAINWINDOW_H
