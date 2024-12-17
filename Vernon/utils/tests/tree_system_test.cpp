#include "utils/tree_system.hpp"
#include <gtest/gtest.h>
#include <queue>
#include <string>

using namespace Vernon;

class TNode : public Utils::MultiwayTree<TNode> {
public:
    TNode(int v = 0) : _v(v) {}
    TNode(const TNode &node) : _v(node._v) {}
    TNode &operator=(const TNode &node) {
        _v = node._v;
        return *this;
    }
    int value() const { return _v; }

private:
    int _v;
};

TEST(TreeSystemTest, BuildTreeNode) {
    TNode parent(2);
    // test add and remove child
    std::vector<TNode> children{TNode(3), TNode(4), TNode(5), TNode(6)};
    for (auto &child : children) {
        parent.addChild(&child);
    }
    parent.removeChild(&children[2]);

    std::vector<int> result{3, 4, 6};
    int i = 0;
    for (auto &child : parent.children()) {
        EXPECT_EQ(child->value(), result[i++]);
    }
    // test set parent
    children[3].setParent(&children[2]);
    children[2].setParent(&children[1]);

    std::vector<int> result1{3, 4};
    i = 0;
    for (auto &child : parent.children()) {
        EXPECT_EQ(child->value(), result1[i++]);
    }
    i = 0;
    std::vector<int> result2{5};
    for (auto &child : children[1].children()) {
        EXPECT_EQ(child->value(), result2[i++]);
    }
    i = 0;
    std::vector<int> result3{6};
    for (auto &child : children[2].children()) {
        EXPECT_EQ(child->value(), result3[i++]);
    }
}
