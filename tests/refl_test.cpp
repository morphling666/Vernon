#include "reflection/serialization.h"
#include <iostream>
using namespace std;
using namespace Vernon::reflection;

class Point {
public:
	Point(int a, int b): x(a), y(b) {}
	void printPoint() {
		cout<< "x="<<x<<",y="<<y<<endl;
	}
	static int addToValue(int sum) {
		cout<<"sum="<<sum<<endl;
		return sum;
	}
	int x;
	int y;
};
struct A { float a; };
struct B : virtual A { float b; };
struct C : virtual A { float c; };
struct D : B, C { float d; };


template<>
struct TypeInfo<A> : TypeInfoBase<A>
{
	static constexpr std::string_view name = "A";
    static constexpr PropertyList attrs = {};
    static constexpr FieldList fields = {
        Field {"a", &A::a, attrs},
    };
};

template<>
struct TypeInfo<B> : TypeInfoBase<B, Base<A, true>>
{
	static constexpr std::string_view name = "B";
    static constexpr PropertyList attrs = {};
    static constexpr FieldList fields = {
        Field {"b", &B::b, attrs},
    };
};

template<>
struct TypeInfo<C> : TypeInfoBase<C, Base<A, true>>
{
	static constexpr std::string_view name = "C";
    static constexpr PropertyList attrs = {};
    static constexpr FieldList fields = {
        Field {"c", &C::c, attrs},
    };
};

template<>
struct TypeInfo<D> : TypeInfoBase<D, Base<B>, Base<C>>
{
	static constexpr std::string_view name = "D";
    static constexpr PropertyList attrs = {};
    static constexpr FieldList fields = {
        Field {"d", &D::d, attrs},
    };
};

#define SERIABLE 10
#define SLIDABLE 11
#define MEMBER_FUNC 12
#define STATIC_FUNC 13

template<>
struct TypeInfo<Point> : TypeInfoBase<Point> {
	static constexpr std::string_view name = "Point";
	static constexpr FieldList fields = {
		Field{"x", &Point::x, PropertyList{Property{"serilizable", SERIABLE}}},
		Field{"y", &Point::y, PropertyList{Property{"slidable", SLIDABLE}}},
		Field{"printPoint", &Point::printPoint, PropertyList{Property{"mem", MEMBER_FUNC}}},
		Field{"addToValue", &Point::addToValue, PropertyList{Property{"static",STATIC_FUNC}}}
	};
};


int main() {
	/*Point p(10,20);
	Vernon::Serializer::serialize(p, "test.json");
	Point *de = Vernon::Deserializer::deserialize<Point>("test.json");
	de->printPoint();
	TypeInfo<Point>::fields.forEach([&p](auto field) {
		cout << "variable: "<<field.name<< "func: "<<field.is_static<< endl;
		if constexpr(field.is_static) {
			cout<<"memm func:"<<field.name<<endl;
			(*(field.value))(7);
		} else if constexpr(field.is_member_func) {
			(p.*(field.value))();
		}
	});*/
	cout << "[Virtual Bases]" << endl;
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
	Vernon::Serializer::serialize(d, "test.json");
	return 0;
}


