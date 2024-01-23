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

namespace Vernon {

template <typename ReflectableType>
void createWidget(ReflectableType &&obj, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr) {
    createWidget(std::forward<ReflectableType>(obj), widget, layout, row, locker);
}

// void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
void createWidget(Geometry::Primitive &primitive, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(Geometry::Object &object, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(Geometry::HalfEdgeVertex &vertex, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(Geometry::MeshEdge &edge, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(Geometry::HalfEdgeFace &face, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

void createWidget(Geometry::PolygonMesh &mesh, QWidget *widget, QGridLayout *layout, int &row,
                  VernonLocker *locker = nullptr);

} // namespace Vernon

#endif
