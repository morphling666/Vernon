/****************************************************************************
** Meta object code from reading C++ file 'material_editor.h'
**
** Created by: The Qt Meta Object Compiler version 68 (Qt 6.5.2)
**
** WARNING! All changes made in this file will be lost!
*****************************************************************************/

#include "editor/material_editor/material_editor.h"
#include <QtCore/qmetatype.h>

#if __has_include(<QtCore/qtmochelpers.h>)
#include <QtCore/qtmochelpers.h>
#else
QT_BEGIN_MOC_NAMESPACE
#endif

#include <memory>

#if !defined(Q_MOC_OUTPUT_REVISION)
#error "The header file 'material_editor.h' doesn't include <QObject>."
#elif Q_MOC_OUTPUT_REVISION != 68
#error "This file was generated using the moc from 6.5.2. It"
#error "cannot be used with the include files from this version of Qt."
#error "(The moc has changed too much.)"
#endif

#ifndef Q_CONSTINIT
#define Q_CONSTINIT
#endif

QT_WARNING_PUSH
QT_WARNING_DISABLE_DEPRECATED
QT_WARNING_DISABLE_GCC("-Wuseless-cast")
namespace {

#ifdef QT_MOC_HAS_STRINGDATA
struct qt_meta_stringdata_CLASSMaterialEditorENDCLASS_t {};
static constexpr auto qt_meta_stringdata_CLASSMaterialEditorENDCLASS = QtMocHelpers::stringData(
    "MaterialEditor", "compileMaterial", "", "propertyPanelDisplay", "MaterialNodeWidget*", "wn_widget");
#else // !QT_MOC_HAS_STRING_DATA
struct qt_meta_stringdata_CLASSMaterialEditorENDCLASS_t {
    uint offsetsAndSizes[12];
    char stringdata0[15];
    char stringdata1[16];
    char stringdata2[1];
    char stringdata3[21];
    char stringdata4[20];
    char stringdata5[10];
};
#define QT_MOC_LITERAL(ofs, len)                                                                                       \
    uint(sizeof(qt_meta_stringdata_CLASSMaterialEditorENDCLASS_t::offsetsAndSizes) + ofs), len
Q_CONSTINIT static const qt_meta_stringdata_CLASSMaterialEditorENDCLASS_t
    qt_meta_stringdata_CLASSMaterialEditorENDCLASS = {{
                                                          QT_MOC_LITERAL(0, 14),  // "MaterialEditor"
                                                          QT_MOC_LITERAL(15, 15), // "compileMaterial"
                                                          QT_MOC_LITERAL(31, 0),  // ""
                                                          QT_MOC_LITERAL(32, 20), // "propertyPanelDisplay"
                                                          QT_MOC_LITERAL(53, 19), // "MaterialNodeWidget*"
                                                          QT_MOC_LITERAL(73, 9)   // "wn_widget"
                                                      },
                                                      "MaterialEditor",
                                                      "compileMaterial",
                                                      "",
                                                      "propertyPanelDisplay",
                                                      "MaterialNodeWidget*",
                                                      "wn_widget"};
#undef QT_MOC_LITERAL
#endif // !QT_MOC_HAS_STRING_DATA
} // unnamed namespace

Q_CONSTINIT static const uint qt_meta_data_CLASSMaterialEditorENDCLASS[] = {

    // content:
    11,    // revision
    0,     // classname
    0, 0,  // classinfo
    2, 14, // methods
    0, 0,  // properties
    0, 0,  // enums/sets
    0, 0,  // constructors
    0,     // flags
    0,     // signalCount

    // slots: name, argc, parameters, tag, flags, initial metatype offsets
    1, 0, 26, 2, 0x0a, 1 /* Public */, 3, 1, 27, 2, 0x0a, 2 /* Public */,

    // slots: parameters
    QMetaType::Void, QMetaType::Void, 0x80000000 | 4, 5,

    0 // eod
};

Q_CONSTINIT const QMetaObject MaterialEditor::staticMetaObject = {
    {QMetaObject::SuperData::link<QMainWindow::staticMetaObject>(),
     qt_meta_stringdata_CLASSMaterialEditorENDCLASS.offsetsAndSizes, qt_meta_data_CLASSMaterialEditorENDCLASS,
     qt_static_metacall, nullptr,
     qt_incomplete_metaTypeArray<qt_meta_stringdata_CLASSMaterialEditorENDCLASS_t,
                                 // Q_OBJECT / Q_GADGET
                                 QtPrivate::TypeAndForceComplete<MaterialEditor, std::true_type>,
                                 // method 'compileMaterial'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 // method 'propertyPanelDisplay'
                                 QtPrivate::TypeAndForceComplete<void, std::false_type>,
                                 QtPrivate::TypeAndForceComplete<MaterialNodeWidget *, std::false_type>>,
     nullptr}};

void MaterialEditor::qt_static_metacall(QObject *_o, QMetaObject::Call _c, int _id, void **_a) {
    if (_c == QMetaObject::InvokeMetaMethod) {
        auto *_t = static_cast<MaterialEditor *>(_o);
        (void)_t;
        switch (_id) {
        case 0:
            _t->compileMaterial();
            break;
        case 1:
            _t->propertyPanelDisplay((*reinterpret_cast<std::add_pointer_t<MaterialNodeWidget *>>(_a[1])));
            break;
        default:;
        }
    }
}

const QMetaObject *MaterialEditor::metaObject() const {
    return QObject::d_ptr->metaObject ? QObject::d_ptr->dynamicMetaObject() : &staticMetaObject;
}

void *MaterialEditor::qt_metacast(const char *_clname) {
    if (!_clname)
        return nullptr;
    if (!strcmp(_clname, qt_meta_stringdata_CLASSMaterialEditorENDCLASS.stringdata0))
        return static_cast<void *>(this);
    return QMainWindow::qt_metacast(_clname);
}

int MaterialEditor::qt_metacall(QMetaObject::Call _c, int _id, void **_a) {
    _id = QMainWindow::qt_metacall(_c, _id, _a);
    if (_id < 0)
        return _id;
    if (_c == QMetaObject::InvokeMetaMethod) {
        if (_id < 2)
            qt_static_metacall(this, _c, _id, _a);
        _id -= 2;
    } else if (_c == QMetaObject::RegisterMethodArgumentMetaType) {
        if (_id < 2)
            *reinterpret_cast<QMetaType *>(_a[0]) = QMetaType();
        _id -= 2;
    }
    return _id;
}
QT_WARNING_POP
