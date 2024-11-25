#include "utils/copy_on_write.hpp"
#include <gtest/gtest.h>
using namespace Vernon::Utils;

class AA {
public:
    AA(int a) : _v(a) {}
    int &value() { return _v; }
    int value() const { return _v; }
    virtual ~AA() { std::cout << "A dtor" << std::endl; }

private:
    int _v;
};

class BB : public AA {
public:
    BB(int v1, int v2) : AA(v1), _v2(v2) {}
    int &v2() { return _v2; }
    int v2() const { return _v2; }
    ~BB() { std::cout << "B dtor" << std::endl; }

private:
    int _v2;
};

TEST(CopyOnWriteTest, PolymorphismVersion) {
    CopyOnWrite<AA> a1 = makeCopyOnWrite<BB>(3, 4);
    CopyOnWrite<AA> a2 = a1;
    CopyOnWrite<AA> a3 = a1;
    // test writer
    a1.write()->value() = 4;
    // copy on write
    EXPECT_EQ(a1.dynamicCast<BB>().read()->value(), 4);
    EXPECT_EQ(a2.dynamicCast<BB>().read()->value(), 3);
    EXPECT_EQ(a3.dynamicCast<BB>().read()->value(), 3);
    // test change to type A
    a1 = makeCopyOnWrite<AA>(10);
    EXPECT_EQ(a1.dynamicCast<BB>(), nullptr);
    EXPECT_EQ(a1.read()->value(), 10);

    // test shared write
    auto a2_cast = a2.dynamicCast<BB>();
    a2_cast.sharedWrite()->value() = 6;
    a2_cast.sharedWrite()->v2() = 10;

    EXPECT_EQ(a2_cast.read()->value(), 6);
    EXPECT_EQ(a2_cast.read()->v2(), 10);

    EXPECT_EQ(a3.dynamicCast<BB>().read()->value(), 6);
    EXPECT_EQ(a3.dynamicCast<BB>().read()->v2(), 10);

    // test vector
    std::vector<CopyOnWrite<AA>> vv;
    for (int i = 0; i < 100; ++i) {
        vv.emplace_back(makeCopyOnWrite<BB>(i, i + 1));
    }
    for (int i = 0; i < 100; ++i) {
        EXPECT_EQ(vv[i].dynamicCast<BB>().read()->value(), i);
        EXPECT_EQ(vv[i].dynamicCast<BB>().read()->v2(), i + 1);
    }
}

TEST(CopyOnWriteTest, VariantVersion) {
    CopyOnWriteVariant<AA, BB> a1(std::in_place_type<BB>, 3, 4);
    CopyOnWriteVariant<AA, BB> a2 = a1;
    CopyOnWriteVariant<AA, BB> a3 = a1;
    a1.write<BB>()->value() = 4;

    EXPECT_EQ(a1.read<BB>()->value(), 4);
    // remain origin value
    EXPECT_EQ(a2.read<BB>()->value(), 3);
    EXPECT_EQ(a3.read<BB>()->value(), 3);
    // test change to type A
    a1 = CopyOnWriteVariant<AA, BB>(std::in_place_type<AA>, 10);

    EXPECT_EQ(a1.read<BB>(), nullptr);
    EXPECT_EQ(a1.read<AA>()->value(), 10);

    // test shared write
    a2.sharedWrite<BB>()->value() = 6;
    a2.sharedWrite<BB>()->v2() = 10;

    EXPECT_EQ(a2.read<BB>()->value(), 6);
    EXPECT_EQ(a2.read<BB>()->v2(), 10);

    EXPECT_EQ(a3.read<BB>()->value(), 6);
    EXPECT_EQ(a3.read<BB>()->v2(), 10);
}
