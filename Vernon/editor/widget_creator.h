#ifndef WIDGET_CREATOR
#define WIDGET_CREATOR

#include "component/basic_component.h"
#include "geometry/mesh/polygon_mesh.h"

#include <QComboBox>
#include <QGridLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QWidget>
#include <any>
#include <stack>

namespace vernon {

template <typename ReflectableType>
void createWidget(ReflectableType &&obj, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr) {
    createWidget(std::forward<ReflectableType>(obj), widget, layout, row, locker);
}

// void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
void createWidget(geometry::Primitive &primitive, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(geometry::Object &object, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(geometry::HalfEdgeVertex &vertex, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(geometry::MeshEdge &edge, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(geometry::HalfEdgeFace &face, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(geometry::PolygonMesh &mesh, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

} // namespace vernon

#endif
