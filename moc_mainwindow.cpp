/****************************************************************************
** Meta object code from reading C++ file 'mainwindow.h'
**
** Created by: The Qt Meta Object Compiler version 68 (Qt 6.2.0)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include <memory>
#include "mainwindow.h"
#include <QtCore/qbytearray.h>
#include <QtCore/qmetatype.h>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'mainwindow.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 68
#error "This file was generated using the moc from 6.2.0. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

QT_BEGIN_MOC_NAMESPACE
QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
struct qt_meta_stringdata_MainWindow_t {
    const uint offsetsAndSize[44];
    char stringdata0[315];
};
#define QT_MOC_LITERAL(ofs, len) \
    uint(offsetof(qt_meta_stringdata_MainWindow_t, stringdata0) + ofs), len 
static const qt_meta_stringdata_MainWindow_t qt_meta_stringdata_MainWindow = {
    {
QT_MOC_LITERAL(0, 10), // "MainWindow"
QT_MOC_LITERAL(11, 8), // "set_mesh"
QT_MOC_LITERAL(20, 0), // ""
QT_MOC_LITERAL(21, 16), // "reconstruct_mesh"
QT_MOC_LITERAL(38, 9), // "get_uvmap"
QT_MOC_LITERAL(48, 12), // "set_delaunay"
QT_MOC_LITERAL(61, 11), // "set_voronoi"
QT_MOC_LITERAL(73, 16), // "set_points_count"
QT_MOC_LITERAL(90, 16), // "set_smooth_level"
QT_MOC_LITERAL(107, 19), // "set_level_of_detail"
QT_MOC_LITERAL(127, 15), // "generate_sphere"
QT_MOC_LITERAL(143, 13), // "generate_cube"
QT_MOC_LITERAL(157, 14), // "generate_curve"
QT_MOC_LITERAL(172, 14), // "generate_plane"
QT_MOC_LITERAL(187, 16), // "set_display_mode"
QT_MOC_LITERAL(204, 13), // "status_update"
QT_MOC_LITERAL(218, 16), // "simulation_start"
QT_MOC_LITERAL(235, 16), // "simulation_reset"
QT_MOC_LITERAL(252, 14), // "material_apply"
QT_MOC_LITERAL(267, 14), // "material_reset"
QT_MOC_LITERAL(282, 26), // "on_tabWidget_tabBarClicked"
QT_MOC_LITERAL(309, 5) // "index"

    },
    "MainWindow\0set_mesh\0\0reconstruct_mesh\0"
    "get_uvmap\0set_delaunay\0set_voronoi\0"
    "set_points_count\0set_smooth_level\0"
    "set_level_of_detail\0generate_sphere\0"
    "generate_cube\0generate_curve\0"
    "generate_plane\0set_display_mode\0"
    "status_update\0simulation_start\0"
    "simulation_reset\0material_apply\0"
    "material_reset\0on_tabWidget_tabBarClicked\0"
    "index"
};
#undef QT_MOC_LITERAL

static const uint qt_meta_data_MainWindow[] = {

 // content:
      10,       // revision
       0,       // classname
       0,    0, // classinfo
      19,   14, // methods
       0,    0, // properties
       0,    0, // enums/sets
       0,    0, // constructors
       0,       // flags
       0,       // signalCount

 // slots: name, argc, parameters, tag, flags, initial metatype offsets
       1,    0,  128,    2, 0x0a,    1 /* Public */,
       3,    0,  129,    2, 0x0a,    2 /* Public */,
       4,    0,  130,    2, 0x0a,    3 /* Public */,
       5,    0,  131,    2, 0x0a,    4 /* Public */,
       6,    0,  132,    2, 0x0a,    5 /* Public */,
       7,    0,  133,    2, 0x0a,    6 /* Public */,
       8,    0,  134,    2, 0x0a,    7 /* Public */,
       9,    0,  135,    2, 0x0a,    8 /* Public */,
      10,    0,  136,    2, 0x0a,    9 /* Public */,
      11,    0,  137,    2, 0x0a,   10 /* Public */,
      12,    0,  138,    2, 0x0a,   11 /* Public */,
      13,    0,  139,    2, 0x0a,   12 /* Public */,
      14,    0,  140,    2, 0x0a,   13 /* Public */,
      15,    0,  141,    2, 0x0a,   14 /* Public */,
      16,    0,  142,    2, 0x0a,   15 /* Public */,
      17,    0,  143,    2, 0x0a,   16 /* Public */,
      18,    0,  144,    2, 0x0a,   17 /* Public */,
      19,    0,  145,    2, 0x0a,   18 /* Public */,
      20,    1,  146,    2, 0x08,   19 /* Private */,

 // slots: parameters
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void,
    QMetaType::Void, QMetaType::Int,   21,

       0        // eod
};

void MainWindow::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a)
{
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<MainWindow *>(_o);
        (void)_t;
        switch (_id) {
        case 0: _t->set_mesh(); break;
        case 1: _t->reconstruct_mesh(); break;
        case 2: _t->get_uvmap(); break;
        case 3: _t->set_delaunay(); break;
        case 4: _t->set_voronoi(); break;
        case 5: _t->set_points_count(); break;
        case 6: _t->set_smooth_level(); break;
        case 7: _t->set_level_of_detail(); break;
        case 8: _t->generate_sphere(); break;
        case 9: _t->generate_cube(); break;
        case 10: _t->generate_curve(); break;
        case 11: _t->generate_plane(); break;
        case 12: _t->set_display_mode(); break;
        case 13: _t->status_update(); break;
        case 14: _t->simulation_start(); break;
        case 15: _t->simulation_reset(); break;
        case 16: _t->material_apply(); break;
        case 17: _t->material_reset(); break;
        case 18: _t->on_tabWidget_tabBarClicked((*reinterpret_cast< int(*)>(_a[1]))); break;
        default: ;
        }
    }
}

const QMetaObject MainWindow::staticMetaObject = { {
    QMetaObject::SuperData::link<QMainWindow::staticMetaObject>(),
    qt_meta_stringdata_MainWindow.offsetsAndSize,
    qt_meta_data_MainWindow,
    qt_static_metacall,
    nullptr,
qt_incomplete_metaTypeArray<qt_meta_stringdata_MainWindow_t
, QtPrivate::TypeAndForceComplete<MainWindow, std::true_type>
, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<void, std::false_type>, QtPrivate::TypeAndForceComplete<int, std::false_type>


>,
    nullptr
} };


const QMetaObject *MainWindow::metaObject() const
{
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *MainWindow::qt_metacast(const char *_clname)
{
    if (!_clname) return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_MainWindow.stringdata0))
        return static_cast<void*>(this);
    return QMainWindow::qt_metacast(_clname);
}

int MainWindow::qt_metacall(QMetaObject::Call _c, int _id, void **_a)
{
    _id = QMainWindow::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 19)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 19;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 19)
            *reinterpret_cast<QMetaType *>(_a[0]) = QMetaType();
        _id -= 19;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
