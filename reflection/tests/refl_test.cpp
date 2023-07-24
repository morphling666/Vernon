#include "reflection/reflection.h"
#include <iostream>
#include <map>
#include <string>
#include <vector>
//#include "types/types.h"
using namespace std;
using namespace Vernon::reflection;

class Point {
public:
    ENABLE_ALL_REFLECTION(Point)
    Point(int a, int b) : x(a), y(b) {}
    static int addToValue(int sum) {
        cout << "sum=" << sum << endl;
        return sum;
    }

private:
    void printPoint() { cout << "x=" << x << ",y=" << y << endl; }
    int x;
    int y;
};

class NewPoint : public Point {
public:
    NewPoint(int a, int b, int c) : Point(a, b), z(c) {}
    int z;
};

struct A {
    float a;
};
struct B : virtual A {
    float b;
};
struct C : virtual A {
    float c;
};
struct D : B, C {
    float d;
};

// VERNON_REGISTER(A)
// BODY_BEGIN(A)
//	FIELD(a, A)
// BODY_END

// VERNON_REGISTER(B) INHERIT(VIRTUAL_BASE(A))
// BODY_BEGIN(B)
//	FIELD(b, B)
// BODY_END

// VERNON_REGISTER(C) INHERIT(VIRTUAL_BASE(A))
// BODY_BEGIN(C)
//	FIELD(c, C)
// BODY_END

// VERNON_REGISTER(D) INHERIT(BASE_CLASS(B), BASE_CLASS(C))
// BODY_BEGIN(D)
//    FIELD(d, D, PROPERTY("serializable", true))
// BODY_END

#define SERIABLE 10
#define SLIDABLE 11
#define MEMBER_FUNC 12
#define STATIC_FUNC 13

CLASS_REFLECTION(Point)
FIELD_BEGIN(Point, "Point")
FIELD(x, Point, PROPERTY("Hint", "rouphness"))
FIELD(y, Point, PROPERTY("Hint", "metallic"))
FIELD(printPoint, Point, PROPERTY("Hint", "base color factor"))
FIELD(addToValue, Point, PROPERTY("Hint", "emissive factor"))
FIELD_END
CLASS_REFLECTION_END

CLASS_REFLECTION(NewPoint)
INHERIT(BASE_CLASS(Point)) FIELD_BEGIN(NewPoint, "NewPoint")
    FIELD(z, NewPoint, PROPERTY("Hint", "rouphness")) FIELD_END CLASS_REFLECTION_END

    int main() {
    /*Point p{10,20};
    TypeInfo<Point>::fields.forEach([&p](auto field) {
        cout << "variable: "<<field.name<< ",is_static: "<<field.is_static<< endl;
                if constexpr(field.is_static) {
            cout<<"static func:"<<field.name<<endl;
                        (*(field.value))(7);
                } else if constexpr(field.is_member_func) {
            cout<<"mem func:"<<field.name<<endl;
                        (p.*(field.value))();
        } else {
            cout<<"mem val="<<p.*(field.value)<<endl;
        }
    });*/
    NewPoint new_p{10, 20, 30};
    Point &p_ref = new_p;
    TypeInfo<NewPoint>::forEachVar(new_p, [](auto field, auto &&var) {
        if constexpr (field.is_member_var)
            cout << "name=" << field.name << ",var=" << var << endl;
    });
    /*cout << "[Virtual Bases]" << endl;
        constexpr auto vbs = TypeInfo<D>::getVirtualBases();
        vbs.forEach([](auto info) {
                cout << info.name << endl;
        });

        cout << "[Tree]" << endl;
        TypeInfo<D>::DFSForEach([](auto t, std::size_t depth) {
                for (std::size_t i = 0; i < depth; i++)
                        cout << "  ";
                cout << t.name << endl;
        });

        cout << "[field]" << endl;
        TypeInfo<D>::DFSForEach([](auto t, std::size_t) {
                t.fields.forEach([](auto field) {
            cout << field.name << endl;
            field.property_list.forEach([](auto property) {
                cout << "  property name: " << property.name << ", value="<<property.value<<endl;
                });
                        });
    });

        cout << "[var]" << endl;
        D d;
        d.a = 1;
        d.b = 2;
        d.c = 3;
        d.d = 4;
        cout << "[var : left]" << endl;
        TypeInfo<D>::forEachVar(std::move(d), [](auto field, auto&& var) {
                static_assert(std::is_rvalue_reference_v<decltype(var)>);
                cout << var << endl;
        });
        cout << "[var : right]" << endl;
        TypeInfo<D>::forEachVar(d, [](auto field, auto&& var) {
                static_assert(std::is_lvalue_reference_v<decltype(var)>);
                cout << field.name << " : " << var << endl;
        });
    Vernon::Serializer::serialize(d, "test.json");*/
    /*Eigen::Vector3f pf{0.1,0.2,0.3};
    TypeInfo<Eigen::Vector3f>::fields.forEach([&pf](auto field) {
        cout << "variable: "<<field.name<< ", func: "<<field.is_static<< endl;
        if constexpr(field.is_member_func) {
            cout << (pf.*(field.value))() << endl;;
        }
    });
    Eigen::Vector3d pd{0.1,0.2,0.3};
    TypeInfo<Eigen::Vector3d>::fields.forEach([&pd](auto field) {
        cout << "variable: "<<field.name<< ", func: "<<field.is_static<< endl;
        if constexpr(field.is_member_func) {
            cout << (pd.*(field.value))() << endl;;
        }
    });*/
    return 0;
}
