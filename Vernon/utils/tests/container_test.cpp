#include "utils/container.h"
#include "utils/resource.h"
#include <functional>
#include <gtest/gtest.h>
#include <iostream>
#include <unordered_map>
using namespace std;
using namespace Vernon;

class A {
public:
    A(int a = -1) : _a(a) {}
    int val() const { return _a; }

private:
    int _a;
};

class ContainerTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    ContainerTest() {}
    Utils::Container<std::shared_ptr<A>> container;
};

TEST_F(ContainerTest, AddDeleteObject) {
    std::vector<size_t> ids;
    for (int i = 0; i < 100; ++i) {
        size_t id = container.addItem(std::make_shared<A>(i));
        ids.emplace_back(id);
        EXPECT_EQ(id, i);
    }
    container.deleteItem(ids[0]);
    container.deleteItem(ids[1]);
    int new_id = container.addItem(std::make_shared<A>(-10));
    std::shared_ptr<A> item = container.getItem(new_id);
    EXPECT_EQ(item->val(), -10);
    std::cout << "new id=" << new_id << std::endl;
    Utils::DynmaicResource resource;
    resource.addResource<A *>("A*", item.get());
    resource.addResource("shared_ptr<A>", item);
    A *obj1 = resource.getResource<A *>("A*");
    EXPECT_EQ(obj1->val(), -10);
    std::cout << "val1=" << obj1->val() << std::endl;
    std::shared_ptr<A> obj2 = resource.getResource<std::shared_ptr<A>>("shared_ptr<A>");
    EXPECT_EQ(obj2->val(), -10);
    std::cout << "val2=" << obj2->val() << std::endl;
}
