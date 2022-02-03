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
#include <QtWidgets/QFrame>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QLabel>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QSpacerItem>
#include <QtWidgets/QSpinBox>
#include <QtWidgets/QStatusBar>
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
    QGridLayout *gridLayout_2;
    QFrame *line_2;
    MyOpenGLWidget *openGLWidget;
    QGridLayout *gridLayout;
    QSpacerItem *horizontalSpacer_4;
    QLabel *label_4;
    QSpinBox *pointsCount;
    QToolButton *Sphere;
    QToolButton *Plane;
    QFrame *line_5;
    QLabel *label_5;
    QLabel *label;
    QCheckBox *Delaunay;
    QCheckBox *Voronoi;
    QToolButton *Cube;
    QSpacerItem *horizontalSpacer;
    QFrame *line_3;
    QToolButton *Curve;
    QFrame *line;
    QFrame *line_4;
    QLabel *label_2;
    QSpacerItem *horizontalSpacer_2;
    QLabel *label_3;
    QSpinBox *smoothLevel;
    QLabel *label_6;
    QSpinBox *LOD;
    QCheckBox *globalSmooth;
    QMenuBar *menubar;
    QMenu *menuFile;
    QMenu *menuMesh;
    QMenu *menuView;
    QStatusBar *statusbar;

    void setupUi(QMainWindow *MainWindow)
    {
        if (MainWindow->objectName().isEmpty())
            MainWindow->setObjectName(QString::fromUtf8("MainWindow"));
        MainWindow->resize(796, 600);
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
        gridLayout_2 = new QGridLayout(centralwidget);
        gridLayout_2->setObjectName(QString::fromUtf8("gridLayout_2"));
        line_2 = new QFrame(centralwidget);
        line_2->setObjectName(QString::fromUtf8("line_2"));
        line_2->setFrameShape(QFrame::VLine);
        line_2->setFrameShadow(QFrame::Sunken);

        gridLayout_2->addWidget(line_2, 1, 1, 1, 1);

        openGLWidget = new MyOpenGLWidget(centralwidget);
        openGLWidget->setObjectName(QString::fromUtf8("openGLWidget"));

        gridLayout_2->addWidget(openGLWidget, 1, 0, 1, 1);

        gridLayout = new QGridLayout();
        gridLayout->setObjectName(QString::fromUtf8("gridLayout"));
        gridLayout->setSizeConstraint(QLayout::SetDefaultConstraint);
        horizontalSpacer_4 = new QSpacerItem(40, 20, QSizePolicy::Fixed, QSizePolicy::Minimum);

        gridLayout->addItem(horizontalSpacer_4, 1, 9, 1, 1);

        label_4 = new QLabel(centralwidget);
        label_4->setObjectName(QString::fromUtf8("label_4"));
        label_4->setFont(font);

        gridLayout->addWidget(label_4, 1, 5, 1, 1);

        pointsCount = new QSpinBox(centralwidget);
        pointsCount->setObjectName(QString::fromUtf8("pointsCount"));
        QSizePolicy sizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        sizePolicy.setHorizontalStretch(0);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(pointsCount->sizePolicy().hasHeightForWidth());
        pointsCount->setSizePolicy(sizePolicy);
        pointsCount->setMaximum(999);

        gridLayout->addWidget(pointsCount, 1, 6, 1, 1);

        Sphere = new QToolButton(centralwidget);
        Sphere->setObjectName(QString::fromUtf8("Sphere"));
        sizePolicy.setHeightForWidth(Sphere->sizePolicy().hasHeightForWidth());
        Sphere->setSizePolicy(sizePolicy);
        Sphere->setFont(font);

        gridLayout->addWidget(Sphere, 1, 12, 1, 1);

        Plane = new QToolButton(centralwidget);
        Plane->setObjectName(QString::fromUtf8("Plane"));
        sizePolicy.setHeightForWidth(Plane->sizePolicy().hasHeightForWidth());
        Plane->setSizePolicy(sizePolicy);
        Plane->setFont(font);

        gridLayout->addWidget(Plane, 1, 10, 1, 1);

        line_5 = new QFrame(centralwidget);
        line_5->setObjectName(QString::fromUtf8("line_5"));
        line_5->setFrameShape(QFrame::VLine);
        line_5->setFrameShadow(QFrame::Sunken);

        gridLayout->addWidget(line_5, 1, 8, 1, 1);

        label_5 = new QLabel(centralwidget);
        label_5->setObjectName(QString::fromUtf8("label_5"));
        QFont font1;
        font1.setPointSize(10);
        label_5->setFont(font1);

        gridLayout->addWidget(label_5, 0, 9, 1, 1);

        label = new QLabel(centralwidget);
        label->setObjectName(QString::fromUtf8("label"));
        QSizePolicy sizePolicy1(QSizePolicy::Fixed, QSizePolicy::Preferred);
        sizePolicy1.setHorizontalStretch(0);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(label->sizePolicy().hasHeightForWidth());
        label->setSizePolicy(sizePolicy1);
        label->setFont(font1);
        label->setTextFormat(Qt::AutoText);

        gridLayout->addWidget(label, 0, 0, 1, 1);

        Delaunay = new QCheckBox(centralwidget);
        Delaunay->setObjectName(QString::fromUtf8("Delaunay"));
        sizePolicy.setHeightForWidth(Delaunay->sizePolicy().hasHeightForWidth());
        Delaunay->setSizePolicy(sizePolicy);
        Delaunay->setFont(font);

        gridLayout->addWidget(Delaunay, 0, 7, 1, 1);

        Voronoi = new QCheckBox(centralwidget);
        Voronoi->setObjectName(QString::fromUtf8("Voronoi"));
        sizePolicy.setHeightForWidth(Voronoi->sizePolicy().hasHeightForWidth());
        Voronoi->setSizePolicy(sizePolicy);
        Voronoi->setFont(font);

        gridLayout->addWidget(Voronoi, 1, 7, 1, 1);

        Cube = new QToolButton(centralwidget);
        Cube->setObjectName(QString::fromUtf8("Cube"));
        sizePolicy.setHeightForWidth(Cube->sizePolicy().hasHeightForWidth());
        Cube->setSizePolicy(sizePolicy);
        Cube->setFont(font);

        gridLayout->addWidget(Cube, 0, 10, 1, 1);

        horizontalSpacer = new QSpacerItem(40, 20, QSizePolicy::Fixed, QSizePolicy::Minimum);

        gridLayout->addItem(horizontalSpacer, 0, 11, 1, 1);

        line_3 = new QFrame(centralwidget);
        line_3->setObjectName(QString::fromUtf8("line_3"));
        line_3->setFrameShape(QFrame::VLine);
        line_3->setFrameShadow(QFrame::Sunken);

        gridLayout->addWidget(line_3, 1, 4, 1, 1);

        Curve = new QToolButton(centralwidget);
        Curve->setObjectName(QString::fromUtf8("Curve"));
        sizePolicy.setHeightForWidth(Curve->sizePolicy().hasHeightForWidth());
        Curve->setSizePolicy(sizePolicy);
        Curve->setFont(font);

        gridLayout->addWidget(Curve, 0, 12, 1, 1);

        line = new QFrame(centralwidget);
        line->setObjectName(QString::fromUtf8("line"));
        line->setFrameShape(QFrame::VLine);
        line->setFrameShadow(QFrame::Sunken);

        gridLayout->addWidget(line, 0, 4, 1, 1);

        line_4 = new QFrame(centralwidget);
        line_4->setObjectName(QString::fromUtf8("line_4"));
        line_4->setFrameShape(QFrame::VLine);
        line_4->setFrameShadow(QFrame::Sunken);

        gridLayout->addWidget(line_4, 0, 8, 1, 1);

        label_2 = new QLabel(centralwidget);
        label_2->setObjectName(QString::fromUtf8("label_2"));
        label_2->setFont(font1);

        gridLayout->addWidget(label_2, 0, 5, 1, 1);

        horizontalSpacer_2 = new QSpacerItem(40, 20, QSizePolicy::Fixed, QSizePolicy::Minimum);

        gridLayout->addItem(horizontalSpacer_2, 1, 11, 1, 1);

        label_3 = new QLabel(centralwidget);
        label_3->setObjectName(QString::fromUtf8("label_3"));
        label_3->setFont(font);
        label_3->setTextFormat(Qt::AutoText);

        gridLayout->addWidget(label_3, 0, 1, 1, 1);

        smoothLevel = new QSpinBox(centralwidget);
        smoothLevel->setObjectName(QString::fromUtf8("smoothLevel"));
        sizePolicy.setHeightForWidth(smoothLevel->sizePolicy().hasHeightForWidth());
        smoothLevel->setSizePolicy(sizePolicy);

        gridLayout->addWidget(smoothLevel, 0, 2, 1, 1);

        label_6 = new QLabel(centralwidget);
        label_6->setObjectName(QString::fromUtf8("label_6"));
        label_6->setFont(font);
        label_6->setTextFormat(Qt::AutoText);

        gridLayout->addWidget(label_6, 1, 1, 1, 1);

        LOD = new QSpinBox(centralwidget);
        LOD->setObjectName(QString::fromUtf8("LOD"));
        sizePolicy.setHeightForWidth(LOD->sizePolicy().hasHeightForWidth());
        LOD->setSizePolicy(sizePolicy);
        LOD->setMaximum(10000);

        gridLayout->addWidget(LOD, 1, 2, 1, 1);

        globalSmooth = new QCheckBox(centralwidget);
        globalSmooth->setObjectName(QString::fromUtf8("globalSmooth"));
        globalSmooth->setFont(font);

        gridLayout->addWidget(globalSmooth, 0, 3, 1, 1);


        gridLayout_2->addLayout(gridLayout, 0, 0, 1, 1);

        MainWindow->setCentralWidget(centralwidget);
        menubar = new QMenuBar(MainWindow);
        menubar->setObjectName(QString::fromUtf8("menubar"));
        menubar->setGeometry(QRect(0, 0, 796, 24));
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
        label_4->setText(QCoreApplication::translate("MainWindow", "       Points ", nullptr));
        Sphere->setText(QCoreApplication::translate("MainWindow", "Sphere", nullptr));
        Plane->setText(QCoreApplication::translate("MainWindow", "Plane", nullptr));
        label_5->setText(QCoreApplication::translate("MainWindow", "Basic Shape", nullptr));
        label->setText(QCoreApplication::translate("MainWindow", "Mesh Modify ", nullptr));
        Delaunay->setText(QCoreApplication::translate("MainWindow", "Delaunay", nullptr));
        Voronoi->setText(QCoreApplication::translate("MainWindow", "Voronoi", nullptr));
        Cube->setText(QCoreApplication::translate("MainWindow", "Cube", nullptr));
        Curve->setText(QCoreApplication::translate("MainWindow", "Curve", nullptr));
        label_2->setText(QCoreApplication::translate("MainWindow", "Mesh Improve", nullptr));
        label_3->setText(QCoreApplication::translate("MainWindow", " Level", nullptr));
        label_6->setText(QCoreApplication::translate("MainWindow", "Reduce", nullptr));
        globalSmooth->setText(QCoreApplication::translate("MainWindow", "Global Smooth", nullptr));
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
