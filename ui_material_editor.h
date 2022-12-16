/********************************************************************************
** Form generated from reading UI file 'material_editor.ui'
**
** Created by: Qt User Interface Compiler version 6.2.0
**
** WARNING! All changes made in this file will be lost when recompiling UI file!
********************************************************************************/

#ifndef UI_MATERIAL_EDITOR_H
#define UI_MATERIAL_EDITOR_H

#include <QtCore/QVariant>
#include <QtGui/QAction>
#include <QtOpenGLWidgets/QOpenGLWidget>
#include <QtWidgets/QApplication>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QStatusBar>
#include <QtWidgets/QTabWidget>
#include <QtWidgets/QToolBar>
#include <QtWidgets/QWidget>

QT_BEGIN_NAMESPACE

class Ui_MaterialEditor
{
public:
    QAction *actionsave;
    QAction *actionpreview;
    QAction *actionOpen;
    QWidget *centralwidget;
    QWidget *gridLayoutWidget;
    QGridLayout *gridLayout;
    QOpenGLWidget *openGLWidget;
    QWidget *widget;
    QTabWidget *tabWidget_2;
    QWidget *tab_7;
    QWidget *tab_8;
    QTabWidget *tabWidget;
    QWidget *tab_5;
    QWidget *tab_6;
    QMenuBar *menubar;
    QMenu *menuFile;
    QStatusBar *statusbar;
    QToolBar *toolBar;

    void setupUi(QMainWindow *MaterialEditor)
    {
        if (MaterialEditor->objectName().isEmpty())
            MaterialEditor->setObjectName(QString::fromUtf8("MaterialEditor"));
        MaterialEditor->resize(899, 600);
        actionsave = new QAction(MaterialEditor);
        actionsave->setObjectName(QString::fromUtf8("actionsave"));
        actionpreview = new QAction(MaterialEditor);
        actionpreview->setObjectName(QString::fromUtf8("actionpreview"));
        actionOpen = new QAction(MaterialEditor);
        actionOpen->setObjectName(QString::fromUtf8("actionOpen"));
        centralwidget = new QWidget(MaterialEditor);
        centralwidget->setObjectName(QString::fromUtf8("centralwidget"));
        gridLayoutWidget = new QWidget(centralwidget);
        gridLayoutWidget->setObjectName(QString::fromUtf8("gridLayoutWidget"));
        gridLayoutWidget->setGeometry(QRect(10, 0, 881, 521));
        gridLayout = new QGridLayout(gridLayoutWidget);
        gridLayout->setObjectName(QString::fromUtf8("gridLayout"));
        gridLayout->setSizeConstraint(QLayout::SetFixedSize);
        gridLayout->setContentsMargins(0, 0, 0, 0);
        openGLWidget = new QOpenGLWidget(gridLayoutWidget);
        openGLWidget->setObjectName(QString::fromUtf8("openGLWidget"));
        QSizePolicy sizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy.setHorizontalStretch(0);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(openGLWidget->sizePolicy().hasHeightForWidth());
        openGLWidget->setSizePolicy(sizePolicy);

        gridLayout->addWidget(openGLWidget, 0, 0, 1, 1);

        widget = new QWidget(gridLayoutWidget);
        widget->setObjectName(QString::fromUtf8("widget"));
        QSizePolicy sizePolicy1(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy1.setHorizontalStretch(1);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(widget->sizePolicy().hasHeightForWidth());
        widget->setSizePolicy(sizePolicy1);
        widget->setSizeIncrement(QSize(0, 0));

        gridLayout->addWidget(widget, 0, 1, 2, 1);

        tabWidget_2 = new QTabWidget(gridLayoutWidget);
        tabWidget_2->setObjectName(QString::fromUtf8("tabWidget_2"));
        sizePolicy.setHeightForWidth(tabWidget_2->sizePolicy().hasHeightForWidth());
        tabWidget_2->setSizePolicy(sizePolicy);
        tab_7 = new QWidget();
        tab_7->setObjectName(QString::fromUtf8("tab_7"));
        tabWidget_2->addTab(tab_7, QString());
        tab_8 = new QWidget();
        tab_8->setObjectName(QString::fromUtf8("tab_8"));
        tabWidget_2->addTab(tab_8, QString());

        gridLayout->addWidget(tabWidget_2, 1, 0, 1, 1);

        tabWidget = new QTabWidget(gridLayoutWidget);
        tabWidget->setObjectName(QString::fromUtf8("tabWidget"));
        sizePolicy.setHeightForWidth(tabWidget->sizePolicy().hasHeightForWidth());
        tabWidget->setSizePolicy(sizePolicy);
        tab_5 = new QWidget();
        tab_5->setObjectName(QString::fromUtf8("tab_5"));
        tabWidget->addTab(tab_5, QString());
        tab_6 = new QWidget();
        tab_6->setObjectName(QString::fromUtf8("tab_6"));
        tabWidget->addTab(tab_6, QString());

        gridLayout->addWidget(tabWidget, 0, 2, 2, 1);

        MaterialEditor->setCentralWidget(centralwidget);
        menubar = new QMenuBar(MaterialEditor);
        menubar->setObjectName(QString::fromUtf8("menubar"));
        menubar->setGeometry(QRect(0, 0, 899, 24));
        menuFile = new QMenu(menubar);
        menuFile->setObjectName(QString::fromUtf8("menuFile"));
        MaterialEditor->setMenuBar(menubar);
        statusbar = new QStatusBar(MaterialEditor);
        statusbar->setObjectName(QString::fromUtf8("statusbar"));
        MaterialEditor->setStatusBar(statusbar);
        toolBar = new QToolBar(MaterialEditor);
        toolBar->setObjectName(QString::fromUtf8("toolBar"));
        MaterialEditor->addToolBar(Qt::TopToolBarArea, toolBar);

        menubar->addAction(menuFile->menuAction());
        menuFile->addAction(actionOpen);
        toolBar->addAction(actionsave);
        toolBar->addAction(actionpreview);

        retranslateUi(MaterialEditor);

        QMetaObject::connectSlotsByName(MaterialEditor);
    } // setupUi

    void retranslateUi(QMainWindow *MaterialEditor)
    {
        MaterialEditor->setWindowTitle(QCoreApplication::translate("MaterialEditor", "MainWindow", nullptr));
        actionsave->setText(QCoreApplication::translate("MaterialEditor", "save", nullptr));
        actionpreview->setText(QCoreApplication::translate("MaterialEditor", "preview", nullptr));
        actionOpen->setText(QCoreApplication::translate("MaterialEditor", "Open", nullptr));
        tabWidget_2->setTabText(tabWidget_2->indexOf(tab_7), QCoreApplication::translate("MaterialEditor", "Tab 1", nullptr));
        tabWidget_2->setTabText(tabWidget_2->indexOf(tab_8), QCoreApplication::translate("MaterialEditor", "Tab 2", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tab_5), QCoreApplication::translate("MaterialEditor", "Tab 1", nullptr));
        tabWidget->setTabText(tabWidget->indexOf(tab_6), QCoreApplication::translate("MaterialEditor", "Tab 2", nullptr));
        menuFile->setTitle(QCoreApplication::translate("MaterialEditor", "File", nullptr));
        toolBar->setWindowTitle(QCoreApplication::translate("MaterialEditor", "toolBar", nullptr));
    } // retranslateUi

};

namespace Ui {
    class MaterialEditor: public Ui_MaterialEditor {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MATERIAL_EDITOR_H
