#include "geometry/common/view_field.h"
#include <gtest/gtest.h>
#include <iostream>
using namespace Eigen;
using namespace Vernon::Geometry;

TEST(ViewFieldTest, CollisionCheck) {
    ViewField region;
    region.near_plane = {Vector3f(0.0, 0.0, 0.0), Vector3f(0.0, 0.0, 1.0)};
    region.far_plane = {Vector3f(0.0, 0.0, -10.0), Vector3f(0.0, 0.0, -1.0)};
    region.left_plane = {Vector3f(-10.0, 0.0, 0.0), Vector3f(-1.0, 0.0, 0.0)};
    region.right_plane = {Vector3f(10.0, 0.0, 0.0), Vector3f(1.0, 0.0, 0.0)};
    region.top_plane = {Vector3f(0.0, 10.0, 0.0), Vector3f(0.0, 1.0, 0.0)};
    region.bottom_plane = {Vector3f(0.0, -10.0, 0.0), Vector3f(0.0, -1.0, 0.0)};

    std::cout << region.near_plane << std::endl;
    std::cout << "=============" << std::endl;
    std::cout << region.far_plane << std::endl;
    std::cout << "=============" << std::endl;
    std::cout << region.left_plane << std::endl;
    std::cout << "=============" << std::endl;
    std::cout << region.right_plane << std::endl;
    std::cout << "=============" << std::endl;
    std::cout << region.top_plane << std::endl;
    std::cout << "=============" << std::endl;
    std::cout << region.bottom_plane << std::endl;
    std::cout << "=============" << std::endl;

    BoundBox3f box1(Vector3f(-5.0, 0.0, -5.0), Vector3f(5.0, 5.0, -3.0));
    std::cout << "type1=" << region.checkCollision(box1) << std::endl;
    BoundBox3f box2(Vector3f(-5.0, 0.0, -5.0), Vector3f(5.0, 5.0, 3.0));
    std::cout << "type2=" << region.checkCollision(box2) << std::endl;
    BoundBox3f box3(Vector3f(0.0, 0.0, 1.0), Vector3f(5.0, 5.0, 3.0));
    std::cout << "type3=" << region.checkCollision(box3) << std::endl;
    Vector3f pos1(0.0, 0.0, 0.0);
    std::cout << "pos1 type1=" << region.checkCollision(pos1) << std::endl;
    Vector3f pos2(0.0, 0.0, -5.0);
    std::cout << "pos2 type3=" << region.checkCollision(pos2) << std::endl;
    Vector3f pos3(0.0, 0.0, 1.0);
    std::cout << "pos3 type3=" << region.checkCollision(pos3) << std::endl;
}
