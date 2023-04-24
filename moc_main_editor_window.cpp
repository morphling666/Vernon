/****************************************************************************
** Meta object code from reading C++ file 'main_editor_window.h'
**
** Created by: The Qt Meta Object Compiler version 68 (Qt 6.4.2)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "editor/main_editor_window.h"
#include <QtCore/qmetatype.h>
#include <QtGui/qtextcursor.h>
#include <memory>
#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'main_editor_window.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 68
#error "This file was generated using the moc from 6.4.2. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

#ifndef Q_CONSTINIT
#define Q_CONSTINIT
#endif

QT_BEGIN_MOC_NAMESPACE
QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
namespace {
struct qt_meta_stringdata_MainEditorWindow_t {
    uint offsetsAndSizes[72];
    char stringdata0[17];
    char stringdata1[11];
    char stringdata2[1];
    char stringdata3[17];
    char stringdata4[9];
    char stringdata5[10];
    char stringdata6[13];
    char stringdata7[12];
    char stringdata8[17];
    char stringdata9[17];
    char stringdata10[22];
    char stringdata11[20];
    char stringdata12[13];
    char stringdata13[11];
    char stringdata14[12];
    char stringdata15[12];
    char stringdata16[14];
    char stringdata17[13];
    char stringdata18[7];
    char stringdata19[17];
    char stringdata20[14];
    char stringdata21[17];
    char stringdata22[17];
    char stringdata23[15];
    char stringdata24[15];
    char stringdata25[15];
    char stringdata26[15];
    char stringdata27[18];
    char stringdata28[16];
    char stringdata29[19];
    char stringdata30[22];
    char stringdata31[21];
    char stringdata32[21];
    char stringdata33[22];
    char stringdata34[24];
    char stringdata35[19];
};
#define QT_MOC_LITERAL(ofs, len) uint(sizeof(qt_meta_stringdata_MainEditorWindow_t::offsetsAndSizes) + ofs), len
Q_CONSTINIT static const qt_meta_stringdata_MainEditorWindow_t qt_meta_stringdata_MainEditorWindow = {
    {
        QT_MOC_LITERAL(0, 16),   // "MainEditorWindow"
        QT_MOC_LITERAL(17, 10),  // "loadObject"
        QT_MOC_LITERAL(28, 0),   // ""
        QT_MOC_LITERAL(29, 16),  // "reconstruct_mesh"
        QT_MOC_LITERAL(46, 8),   // "loadGLTF"
        QT_MOC_LITERAL(55, 9),   // "get_uvmap"
        QT_MOC_LITERAL(65, 12),  // "set_delaunay"
        QT_MOC_LITERAL(78, 11),  // "set_voronoi"
        QT_MOC_LITERAL(90, 16),  // "set_points_count"
        QT_MOC_LITERAL(107, 16), // "set_smooth_level"
        QT_MOC_LITERAL(124, 21), // "set_subdivision_level"
        QT_MOC_LITERAL(146, 19), // "set_level_of_detail"
        QT_MOC_LITERAL(166, 12), // "createSphere"
        QT_MOC_LITERAL(179, 10), // "createCube"
        QT_MOC_LITERAL(190, 11), // "createCurve"
        QT_MOC_LITERAL(202, 11), // "createPlane"
        QT_MOC_LITERAL(214, 13), // "startMultiCut"
        QT_MOC_LITERAL(228, 12), // "startMeshCut"
        QT_MOC_LITERAL(241, 6),  // "mirror"
        QT_MOC_LITERAL(248, 16), // "set_display_mode"
        QT_MOC_LITERAL(265, 13), // "status_update"
        QT_MOC_LITERAL(279, 16), // "simulation_start"
        QT_MOC_LITERAL(296, 16), // "simulation_reset"
        QT_MOC_LITERAL(313, 14), // "material_apply"
        QT_MOC_LITERAL(328, 14), // "material_reset"
        QT_MOC_LITERAL(343, 14), // "property_apply"
        QT_MOC_LITERAL(358, 14), // "property_reset"
        QT_MOC_LITERAL(373, 17), // "set_render_option"
        QT_MOC_LITERAL(391, 15), // "create_material"
        QT_MOC_LITERAL(407, 18), // "active_view_stroke"
        QT_MOC_LITERAL(426, 21), // "active_engrave_stroke"
        QT_MOC_LITERAL(448, 20), // "active_relief_stroke"
        QT_MOC_LITERAL(469, 20), // "active_creave_stroke"
        QT_MOC_LITERAL(490, 21), // "active_shading_stroke"
        QT_MOC_LITERAL(512, 23), // "active_extrusion_stroke"
        QT_MOC_LITERAL(536, 18)  // "active_move_stroke"
    },
    "MainEditorWindow",
    "loadObject",
    "",
    "reconstruct_mesh",
    "loadGLTF",
    "get_uvmap",
    "set_delaunay",
    "set_voronoi",
    "set_points_count",
    "set_smooth_level",
    "set_subdivision_level",
    "set_level_of_detail",
    "createSphere",
    "createCube",
    "createCurve",
    "createPlane",
    "startMultiCut",
    "startMeshCut",
    "mirror",
    "set_display_mode",
    "status_update",
    "simulation_start",
    "simulation_reset",
    "material_apply",
    "material_reset",
    "property_apply",
    "property_reset",
    "set_render_option",
    "create_material",
    "active_view_stroke",
    "active_engrave_stroke",
    "active_relief_stroke",
    "active_creave_stroke",
    "active_shading_stroke",
    "active_extrusion_stroke",
    "active_move_stroke"};
#undef QT_MOC_LITERAL
} // unnamed namespace

Q_CONSTINIT static const uint qt_meta_data_MainEditorWindow[] = {

    // content:
    10,     // revision
    0,      // classname
    0, 0,   // classinfo
    34, 14, // methods
    0, 0,   // properties
    0, 0,   // enums/sets
    0, 0,   // constructors
    0,      // flags
    0,      // signalCount

    // slots: name, argc, parameters, tag, flags, initial metatype offsets
    1, 0, 218, 2, 0x0a, 1 /* Public */, 3, 0, 219, 2, 0x0a, 2 /* Public */, 4, 0, 220, 2, 0x0a, 3 /* Public */, 5, 0,
    221, 2, 0x0a, 4 /* Public */, 6, 0, 222, 2, 0x0a, 5 /* Public */, 7, 0, 223, 2, 0x0a, 6 /* Public */, 8, 0, 224, 2,
    0x0a, 7 /* Public */, 9, 0, 225, 2, 0x0a, 8 /* Public */, 10, 0, 226, 2, 0x0a, 9 /* Public */, 11, 0, 227, 2, 0x0a,
    10 /* Public */, 12, 0, 228, 2, 0x0a, 11 /* Public */, 13, 0, 229, 2, 0x0a, 12 /* Public */, 14, 0, 230, 2, 0x0a,
    13 /* Public */, 15, 0, 231, 2, 0x0a, 14 /* Public */, 16, 0, 232, 2, 0x0a, 15 /* Public */, 17, 0, 233, 2, 0x0a,
    16 /* Public */, 18, 0, 234, 2, 0x0a, 17 /* Public */, 19, 0, 235, 2, 0x0a, 18 /* Public */, 20, 0, 236, 2, 0x0a,
    19 /* Public */, 21, 0, 237, 2, 0x0a, 20 /* Public */, 22, 0, 238, 2, 0x0a, 21 /* Public */, 23, 0, 239, 2, 0x0a,
    22 /* Public */, 24, 0, 240, 2, 0x0a, 23 /* Public */, 25, 0, 241, 2, 0x0a, 24 /* Public */, 26, 0, 242, 2, 0x0a,
    25 /* Public */, 27, 0, 243, 2, 0x0a, 26 /* Public */, 28, 0, 244, 2, 0x0a, 27 /* Public */, 29, 0, 245, 2, 0x0a,
    28 /* Public */, 30, 0, 246, 2, 0x0a, 29 /* Public */, 31, 0, 247, 2, 0x0a, 30 /* Public */, 32, 0, 248, 2, 0x0a,
    31 /* Public */, 33, 0, 249, 2, 0x0a, 32 /* Public */, 34, 0, 250, 2, 0x0a, 33 /* Public */, 35, 0, 251, 2, 0x0a,
    34 /* Public */,

    // slots: parameters
    QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void,
    QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void,
    QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void,
    QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void,
    QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void,
    QMetaType::Void, QMetaType::Void, QMetaType::Void, QMetaType::Void,

    0 // eod
};

Q_CONSTINIT const QMetaObject MainEditorWindow::staticMetaObject = {
    {QMetaObject::SuperData::link<QMainWindow::staticMetaObject>(), qt_meta_stringdata_MainEditorWindow.offsetsAndSizes,
     qt_meta_data_MainEditorWindow, qt_static_metacall, nullptr,
     qt_incomplete_metaTypeArray<qt_meta_stringdata_MainEditorWindow_t,
                                 // Q_OBJECT / Q_GADGET
                                 QtPrivate::TypeAndForceComplete<MainEditorWindow, std::true_type>,
                                 // method 'loadObject'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'reconstruct_mesh'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'loadGLTF'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'get_uvmap'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_delaunay'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_voronoi'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_points_count'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_smooth_level'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_subdivision_level'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_level_of_detail'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'createSphere'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'createCube'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'createCurve'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'createPlane'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'startMultiCut'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'startMeshCut'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'mirror'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_display_mode'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'status_update'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'simulation_start'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'simulation_reset'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'material_apply'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'material_reset'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'property_apply'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'property_reset'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'set_render_option'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'create_material'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_view_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_engrave_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_relief_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_creave_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_shading_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_extrusion_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'active_move_stroke'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>>,
     nullptr}};

void MainEditorWindow::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a) {
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<MainEditorWindow *>(_o);
        (void)_t;
        switch (_id) {
        case 0:
            _t->loadObject();
            break;
        case 1:
            _t->reconstruct_mesh();
            break;
        case 2:
            _t->loadGLTF();
            break;
        case 3:
            _t->get_uvmap();
            break;
        case 4:
            _t->set_delaunay();
            break;
        case 5:
            _t->set_voronoi();
            break;
        case 6:
            _t->set_points_count();
            break;
        case 7:
            _t->set_smooth_level();
            break;
        case 8:
            _t->set_subdivision_level();
            break;
        case 9:
            _t->set_level_of_detail();
            break;
        case 10:
            _t->createSphere();
            break;
        case 11:
            _t->createCube();
            break;
        case 12:
            _t->createCurve();
            break;
        case 13:
            _t->createPlane();
            break;
        case 14:
            _t->startMultiCut();
            break;
        case 15:
            _t->startMeshCut();
            break;
        case 16:
            _t->mirror();
            break;
        case 17:
            _t->set_display_mode();
            break;
        case 18:
            _t->status_update();
            break;
        case 19:
            _t->simulation_start();
            break;
        case 20:
            _t->simulation_reset();
            break;
        case 21:
            _t->material_apply();
            break;
        case 22:
            _t->material_reset();
            break;
        case 23:
            _t->property_apply();
            break;
        case 24:
            _t->property_reset();
            break;
        case 25:
            _t->set_render_option();
            break;
        case 26:
            _t->create_material();
            break;
        case 27:
            _t->active_view_stroke();
            break;
        case 28:
            _t->active_engrave_stroke();
            break;
        case 29:
            _t->active_relief_stroke();
            break;
        case 30:
            _t->active_creave_stroke();
            break;
        case 31:
            _t->active_shading_stroke();
            break;
        case 32:
            _t->active_extrusion_stroke();
            break;
        case 33:
            _t->active_move_stroke();
            break;
        default:;
        }
    }
    (void)_a;
}

const QMetaObject *MainEditorWindow::metaObject() const {
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *MainEditorWindow::qt_metacast(const char *_clname) {
    if (!_clname)
        return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_MainEditorWindow.stringdata0))
        return static_cast<void *>(this);
    return QMainWindow::qt_metacast(_clname);
}

int MainEditorWindow::qt_metacall(QMetaObject::Call _c, int _id, void **_a) {
    _id = QMainWindow::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 34)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 34;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 34)
            *reinterpret_cast<QMetaType *>(_a[0]) = QMetaType();
        _id -= 34;
    }
    return _id;
}
QT_WARNING_POP
QT_END_MOC_NAMESPACE
