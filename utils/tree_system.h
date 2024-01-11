#ifndef Tree_SYSTEM_H
#define Tree_SYSTEM_H

#include <unordered_map>
#include <unordered_set>

#include "identifier_manager.h"

namespace Vernon {
namespace Utils {

template <typename DataType>
class TreeSystem {
public:
    TreeSystem() {}
    // node -1 is the fake node for root node
    int buildNode(DataType *node, int parent_id = -1) {
        int node_id = manager.allocateID();
        node_to_id[node] = node_id;
        id_to_node[node_id] = node;
        children[parent_id].insert(node_id);
        parent[node_id] = parent_id;
        return node_id;
    }
    void deleteNode(int node_id) {
        if (id_to_node.count(node_id)) {
            node_to_id.erase(id_to_node[node_id]);
            id_to_node.erase(node_id);
            int parent_id = parent[node_id];
            children[parent_id].erase(node_id);
            parent.erase(node_id);
            manager.deallocateID(node_id);
        }
    }
protected:
    std::unordered_map<int, DataType *> id_to_node;
    std::unordered_map<DataType *, int> node_to_id;
    std::unordered_map<int, std::unordered_set<int>> children;
    std::unordered_map<int, int> parent;
    IdentifierManager manager;
};

}
}

#endif