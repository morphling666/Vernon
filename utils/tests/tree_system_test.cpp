#include "utils/tree_system.h"
#include <queue>
#include <string>

using namespace Vernon;

class A {
public:
    A() : _val(0) {}
    A(const std::string &name) : _name(name), _val(0) {}
    A(const std::string &name, int val) : _name(name), _val(val) {}
    std::string &name() { return _name; }
    int &val() { return _val; }
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        o << "name=" << a._name << ",val=" << a._val << std::endl;
        return o;
    }

private:
    std::string _name;
    int _val;
};

template <typename Adaptor, typename Container> Container &getContainer(Adaptor &adaptor) {
    struct AdaptorAccesor : Adaptor // to access protected Adaptor::Container c;
    {
        Container &get() { return this->c; }
    };

    return static_cast<AdaptorAccesor &>(adaptor).get();
}

int main() {
    Utils::TreeSystem<A> base_tree;
    std::shared_ptr<A> obj1 = std::make_shared<A>("obj1", 1);
    std::shared_ptr<A> obj2 = std::make_shared<A>("obj2", 2);
    std::shared_ptr<A> obj3 = std::make_shared<A>("obj3", 3);
    std::shared_ptr<A> obj4 = std::make_shared<A>("obj4", 4);
    int node_1 = base_tree.buildNode(obj1.get());
    int node_2 = base_tree.buildNode(obj2.get(), node_1);
    int node_3 = base_tree.buildNode(obj3.get(), node_2);
    int node_4 = base_tree.buildNode(obj4.get(), node_2);
    std::cout << "init:" << std::endl;
    std::cout << base_tree << std::endl;
    // std::cout << "delete node:" << std::endl;
    // base_tree.deleteNode(node_2);
    // std::cout << base_tree << std::endl;
    std::cout << "delete subtree:" << std::endl;
    base_tree.deleteSubTree(node_2);
    std::cout << base_tree << std::endl;
    // Utils::TreeSystem<A, std::string> tree;
    // int n1 = tree.buildNode(obj1.get(), -1, obj1->name());
    // int n2 = tree.buildNode(obj2.get(), n1, obj2->name());
    // int n3 = tree.buildNode(obj3.get(), n2, obj3->name());
    // std::cout<<"1="<<n1<<",2="<<n2<<",3="<<n3<<std::endl;
    // std::cout << tree << std::endl;
    return 0;
}