#include <unordered_map>
#include <cxxabi.h>
#include <iostream>


template<typename...Args>
class RenderPassFactory {
public:
    static RenderPassFactory &instance() {
        static RenderPassFactory factory;
        return factory;
    }
    void *getObject(const std::string &cls_name, Args&&... args) {
        if (construct_func_map.find(cls_name) == construct_func_map.end())
            return nullptr;
        return construct_func_map[cls_name](std::forward<Args>(args)...);
    }
    void registerClass(const std::string &cls_name, std::function<void *(Args&&...)> func) {
        std::cout<<"cls_name="<<cls_name<<std::endl;
        construct_func_map[cls_name] = func;
    }
private:
    RenderPassFactory() {}
    std::unordered_map<std::string, std::function<void *(Args&&...)>> construct_func_map;
};

template<typename T, typename...Args>
class RenderPassCreator {
public:
    struct Register {
        Register() {
            char* szDemangleName = nullptr;
            std::string strTypeName;
#ifdef __GNUC__
            szDemangleName = abi::__cxa_demangle(typeid(T).name(), nullptr, nullptr, nullptr);
#else
            szDemangleName = abi::__cxa_demangle(typeid(T).name(), nullptr, nullptr, nullptr);
#endif
            if (nullptr != szDemangleName)
            {
                strTypeName = szDemangleName;
                free(szDemangleName);
            }
            RenderPassFactory<Args...>::instance().registerClass(strTypeName, constructObject);
        }
        inline void do_nothing() {}
    };
    static T *constructObject(Args&&... args) {
        return new T(std::forward<Args>(args)...);
    }
    Register cls_register;
};

#define _ARG3(_0, _1, _2, ...) _0##_1
#define CON_ARGS(...) _ARG3(__VA_ARGS__, 1, 0)

#define REGISTER_RENDERPASS(pass, ...) RenderPassCreator<pass, ##__VA_ARGS__> CON_ARGS(__VA_ARGS__)_##pass;

struct TestClassA {
    TestClassA() {
        a = -1;
    }
    TestClassA(int i) {
        a = i;
    }
    void print() {
        std::cout<<"a="<<a<<std::endl;
    }
    int a;
};

struct TestClassB {
    TestClassB(int i, int j) {
        a = i;
        b = j;
    }
    void print() {
        std::cout<<"a="<<a<<std::endl;
        std::cout<<"b="<<b<<std::endl;
    }
    int a;
    int b;
};

//RenderPassCreator<TestClassA> p1;
//RenderPassCreator<TestClassA, int> p2;
//RenderPassCreator<TestClassB, int, int> p3;
REGISTER_RENDERPASS(TestClassA)
REGISTER_RENDERPASS(TestClassA, int)
REGISTER_RENDERPASS(TestClassB, int, int)

int main() {
    TestClassA *cls_a = (TestClassA *)RenderPassFactory<int>::instance().getObject("TestClassA", 22);
    cls_a->print();
    delete cls_a;
    TestClassA *cls_aa = (TestClassA *)RenderPassFactory<>::instance().getObject("TestClassA");
    cls_aa->print();
    delete cls_aa;
    TestClassB *cls_b = (TestClassB *)RenderPassFactory<int, int>::instance().getObject("TestClassB", 22, 33);
    cls_b->print();
    delete cls_b;
	return 0;
}
