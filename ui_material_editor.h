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
#include <QtWidgets/QApplication>
#include <QtWidgets/QGridLayout>
#include <QtWidgets/QMainWindow>
#include <QtWidgets/QMenu>
#include <QtWidgets/QMenuBar>
#include <QtWidgets/QStatusBar>
#include <QtWidgets/QTabWidget>
#include <QtWidgets/QToolBar>
#include <QtWidgets/QWidget>
#include "editor_widget.h"
#include "material_widget.h"

QT_BEGIN_NAMESPACE

class Ui_MaterialEditor
{
public:
    QAction *actionsave;
    QAction *actionpreview;
    QAction *actionOpen;
    QAction *actioncompile;
    QWidget *centralwidget;
    QGridLayout *gridLayout_2;
    QGridLayout *gridLayout;
    MaterialWidget *dispaly_panel;
    QTabWidget *property_panel;
    QWidget *tab_1;
    QWidget *tab_2;
    EditorWidget *edit_panel;
    QTabWidget *control_panel;
    QWidget *tab_3;
    QWidget *tab_4;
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
        actioncompile = new QAction(MaterialEditor);
        actioncompile->setObjectName(QString::fromUtf8("actioncompile"));
        centralwidget = new QWidget(MaterialEditor);
        centralwidget->setObjectName(QString::fromUtf8("centralwidget"));
        gridLayout_2 = new QGridLayout(centralwidget);
        gridLayout_2->setObjectName(QString::fromUtf8("gridLayout_2"));
        gridLayout = new QGridLayout();
        gridLayout->setObjectName(QString::fromUtf8("gridLayout"));
        dispaly_panel = new MaterialWidget(centralwidget);
        dispaly_panel->setObjectName(QString::fromUtf8("dispaly_panel"));
        QSizePolicy sizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy.setHorizontalStretch(1);
        sizePolicy.setVerticalStretch(0);
        sizePolicy.setHeightForWidth(dispaly_panel->sizePolicy().hasHeightForWidth());
        dispaly_panel->setSizePolicy(sizePolicy);

        gridLayout->addWidget(dispaly_panel, 0, 0, 1, 1);

        property_panel = new QTabWidget(centralwidget);
        property_panel->setObjectName(QString::fromUtf8("property_panel"));
        sizePolicy.setHeightForWidth(property_panel->sizePolicy().hasHeightForWidth());
        property_panel->setSizePolicy(sizePolicy);
        tab_1 = new QWidget();
        tab_1->setObjectName(QString::fromUtf8("tab_1"));
        property_panel->addTab(tab_1, QString());
        tab_2 = new QWidget();
        tab_2->setObjectName(QString::fromUtf8("tab_2"));
        property_panel->addTab(tab_2, QString());

        gridLayout->addWidget(property_panel, 1, 0, 1, 1);

        edit_panel = new EditorWidget(centralwidget);
        edit_panel->setObjectName(QString::fromUtf8("edit_panel"));
        QSizePolicy sizePolicy1(QSizePolicy::Preferred, QSizePolicy::Preferred);
        sizePolicy1.setHorizontalStretch(4);
        sizePolicy1.setVerticalStretch(0);
        sizePolicy1.setHeightForWidth(edit_panel->sizePolicy().hasHeightForWidth());
        edit_panel->setSizePolicy(sizePolicy1);

        gridLayout->addWidget(edit_panel, 0, 1, 2, 1);

        control_panel = new QTabWidget(centralwidget);
        control_panel->setObjectName(QString::fromUtf8("control_panel"));
        sizePolicy.setHeightForWidth(control_panel->sizePolicy().hasHeightForWidth());
        control_panel->setSizePolicy(sizePolicy);
        tab_3 = new QWidget();
        tab_3->setObjectName(QString::fromUtf8("tab_3"));
        control_panel->addTab(tab_3, QString());
        tab_4 = new QWidget();
        tab_4->setObjectName(QString::fromUtf8("tab_4"));
        control_panel->addTab(tab_4, QString());

        gridLayout->addWidget(control_panel, 0, 2, 2, 1);


        gridLayout_2->addLayout(gridLayout, 0, 0, 1, 1);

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
        toolBar->addAction(actioncompile);

        retranslateUi(MaterialEditor);

        QMetaObject::connectSlotsByName(MaterialEditor);
    } // setupUi

    void retranslateUi(QMainWindow *MaterialEditor)
    {
        MaterialEditor->setWindowTitle(QCoreApplication::translate("MaterialEditor", "Material Editor", nullptr));
        actionsave->setText(QCoreApplication::translate("MaterialEditor", "save", nullptr));
        actionpreview->setText(QCoreApplication::translate("MaterialEditor", "preview", nullptr));
        actionOpen->setText(QCoreApplication::translate("MaterialEditor", "Open", nullptr));
        actioncompile->setText(QCoreApplication::translate("MaterialEditor", "compile", nullptr));
        property_panel->setTabText(property_panel->indexOf(tab_1), QCoreApplication::translate("MaterialEditor", "Tab 1", nullptr));
        property_panel->setTabText(property_panel->indexOf(tab_2), QCoreApplication::translate("MaterialEditor", "Tab 2", nullptr));
        control_panel->setTabText(control_panel->indexOf(tab_3), QCoreApplication::translate("MaterialEditor", "Tab 1", nullptr));
        control_panel->setTabText(control_panel->indexOf(tab_4), QCoreApplication::translate("MaterialEditor", "Tab 2", nullptr));
        menuFile->setTitle(QCoreApplication::translate("MaterialEditor", "File", nullptr));
        toolBar->setWindowTitle(QCoreApplication::translate("MaterialEditor", "toolBar", nullptr));
    } // retranslateUi

};

namespace Ui {
    class MaterialEditor: public Ui_MaterialEditor {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MATERIAL_EDITOR_H
