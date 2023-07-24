#include "utils/boundbox_new.h"
#include "utils/utils.h"
#include <iostream>
using namespace Vernon;
using namespace std;

template <typename... Args> class FuncMap {
public:
    static FuncMap &instance() {
        static FuncMap func;
        return func;
    }
    void insertTransition(int val, std::function<bool(Args... args)> guard) {
        func_map.insert(std::make_pair(val, guard));
    }
    std::unordered_map<int, std::function<bool(Args...)>> func_map;
};

// template<typename... Args>
// void addTransition(int val,std::function<bool(Args...)> guard) {
//    FuncMap<Args...>::instance().insertTransition(val, guard);
//}
template <typename... Args, typename T> void addTransition(int val, T &&guard) {
    FuncMap<Args...>::instance().insertTransition(val, std::forward<T>(guard));
}
template <typename... Args> void callFunc(int val, Args... args) {
    FuncMap<Args...>::instance().func_map[val](args...);
}

int main() {
    // vector test
    //    std::vector<Eigen::Vector3f> vertices(3, Eigen::Vector3f::Zero());
    //    vertices[0] = Eigen::Vector3f::Zero();
    //    vertices[1] = Eigen::Vector3f(4.6,1.0, 3.2);
    //    vertices[2] = Eigen::Vector3f(2, 3.5, 0);
    //    BoundBox3f aabb(vertices.begin(), vertices.end());
    //    std::cout << "aabb minvertex=" << aabb.minVertex << std::endl;
    //    std::cout << "aabb maxvertex=" << aabb.maxVertex << std::endl;
    //    SphereBoundBox3f sbb(vertices.begin(), vertices.end());
    //    std::cout << "sbb radius=" << sbb.radius() << std::endl;
    //    // map test
    //    std::unordered_map<int, Eigen::Vector3f> vertice_map;
    //    vertice_map[1] = Eigen::Vector3f::Zero();
    //    vertice_map[3] = Eigen::Vector3f(4.6,1.0, 3.2);
    //    vertice_map[5] = Eigen::Vector3f(2, 3.5, 0);
    //    BoundBox3f aabb_for_map(vertice_map.begin(), vertice_map.end(), [](auto it) {
    //        return it->second;
    //    });
    //    std::cout << "aabb minvertex=" << aabb_for_map.minVertex << std::endl;
    //    std::cout << "aabb maxvertex=" << aabb_for_map.maxVertex << std::endl;
    //    SphereBoundBox3f sbb_for_map(vertice_map.begin(), vertice_map.end(), [](auto it) {
    //        return it->second;
    //    });
    //    std::cout << "sbb radius=" << sbb_for_map.radius() << std::endl;
    //    std::vector<int> numbers{23, 56, 290, 21, 93, 38, 178, 312, 112};
    //    radixSort(numbers, 10, 2);
    //    for (auto &num : numbers)
    //        std::cout<<num<<" ";
    //    std::cout<<std::endl;
    //    FuncMap<const int>::instance().insertTransition(1, [](const int val) -> bool {
    //        printf("val=%d\n", val);
    //        return val > 6;
    //    });
    //    FuncMap<const int, const int>::instance().insertTransition(2, [](const int val1, const int val2) -> bool {
    //        printf("val=%d\n", val1 + val2);
    //        return val1 + val2 > 6;
    //    });
    //    FuncMap<const int>::instance().func_map[1](7);
    //    FuncMap<const int, const int>::instance().func_map[2](1, 2);
    //    std::function<bool(const int)> f1 =  [](const int val) -> bool {
    //        printf("val=%d\n", val);
    //        return val > 6;
    //    };
    //    addTransition<const int>(1, f1);
    addTransition<const int>(1, [](const int val) -> bool {
        printf("val=%d\n", val);
        return val > 6;
    });
    std::function<bool(const int, const int)> f2 = [](const int val1, const int val2) -> bool {
        printf("val=%d\n", val1 + val2);
        return val1 + val2 > 6;
    };
    addTransition<const int, const int>(2, f2);
    //    FuncMap<const int>::instance().func_map[1](7);
    //    FuncMap<const int, const int>::instance().func_map[2](1, 2);
    callFunc<const int>(1, 7);
    callFunc<const int, const int>(2, 1, 2);
    return 0;
}
