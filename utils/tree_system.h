#ifndef Tree_SYSTEM_H
#define Tree_SYSTEM_H

#include "identifier_manager.h"

#include <iostream>
#include <unordered_map>
#include <unordered_set>

namespace Vernon {
namespace Utils {

template <typename DataType, typename AttrType = int> class TreeSystem {
public:
    TreeSystem() {}
    // node -1 is the fake node for root node
    int buildNode(DataType *node, int parent_id = -1, const AttrType &attr = AttrType{}) {
        int node_id = manager.allocateID();
        node_to_id[node] = node_id;
        id_to_node[node_id] = node;
        id_to_attr[node_id] = attr;
        _children[parent_id].insert(node_id);
        _parent[node_id] = parent_id;
        return node_id;
    }
    /* delete node only, reconnect from parent to subtree nodes
    example:
       -1                          -1
        | \      deleteNode(1)     / | \
        0  1     ------------->   0  2  3
           | \
           2  3
    */
    void deleteNode(int node_id) {
        if (id_to_node.count(node_id)) {
            node_to_id.erase(id_to_node[node_id]);
            id_to_node.erase(node_id);
            int parent_id = _parent[node_id];
            _children[parent_id].erase(node_id);
            _parent.erase(node_id);
            manager.deallocateID(node_id);
            for (auto &child : _children[node_id]) {
                _children[parent_id].insert(child);
                _parent[child] = parent_id;
            }
        }
    }
    /* delete subtree, recursive delete node from node_id
    example:
       -1                              -1
        | \      deleteSubTree(1)     / |
        0  1     ---------------->   0  1
           | \
           2  3
    */
    void deleteSubTree(int node_id) {
        node_to_id.erase(id_to_node[node_id]);
        id_to_node.erase(node_id);
        if (!_children.count(node_id)) {
            _parent.erase(node_id);
            return;
        }
        for (auto &child : _children[node_id]) {
            deleteSubTree(child);
        }
        _children[node_id].clear();
    }
    const std::unordered_set<int> &children(int node_id) const { return _children.at(node_id); }
    int parent(int node_id) const { return _parent.at(node_id); }
    DataType *node(int node_id) { return id_to_node[node_id]; }
    int nodeId(DataType *data) { return node_to_id[data]; }
    AttrType &attribute(int node_id) { return id_to_attr[node_id]; }
    friend std::ostream &operator<<(std::ostream &o, const TreeSystem &tree) {
        for (auto &node : tree.id_to_node) {
            o << "node id:" << node.first << ", " << *tree.id_to_node.at(node.first) << std::endl;
            o << "attribute=" << tree.id_to_attr.at(node.first) << std::endl;
            o << "parent node=" << tree._parent.at(node.first) << std::endl;
            if (tree._children.count(node.first)) {
                for (auto &child : tree._children.at(node.first)) {
                    o << "child node:" << child << std::endl;
                }
            }
        }
        return o;
    }

protected:
    std::unordered_map<int, DataType *> id_to_node;
    std::unordered_map<DataType *, int> node_to_id;
    std::unordered_map<int, AttrType> id_to_attr;
    std::unordered_map<int, std::unordered_set<int>> _children;
    std::unordered_map<int, int> _parent;
    IdentifierManager manager;
};

} // namespace Utils
} // namespace Vernon

#endif