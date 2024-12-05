#ifndef VERNON_Tree_SYSTEM_H
#define VERNON_Tree_SYSTEM_H

#include "macro.h"
#include <unordered_map>
#include <unordered_set>

namespace Vernon {
namespace Utils {

/// \brief multiway tree, use-define class and inherit it
/// example: class TNode: public MultiwayTree {};
/// TNode parent;
/// TNode child;
/// parent.addChild(&child);
template <typename DataType> class MultiwayTree {
public:
    MultiwayTree() : _parent(nullptr) {}
    // tree node are pointers which have unknow lifetime, should not copy and move
    DELETE_ALL(MultiwayTree)

    DataType *parent() const { return _parent; }
    const std::vector<DataType *> &children() const { return _children; }
    static void addChild(DataType *parent, DataType *child) { parent->addChild(child); }
    void addChild(DataType *child) {
        if (!offset_map.count(child)) {
            child->setParent(dynamic_cast<DataType *>(this));
            offset_map[child] = _children.size();
            _children.emplace_back(child);
        }
    }
    void removeChild(DataType *child) {
        if (offset_map.count(child)) {
            child->setParent(nullptr);
            size_t pos = offset_map[child];
            size_t size = _children.size();
            if (pos != size - 1) {
                DataType *last_elem = _children[size - 1];
                offset_map[last_elem] = pos;
                std::swap(_children[pos], _children[size - 1]);
            }
            _children.pop_back();
            offset_map.erase(child);
        }
    }
    virtual ~MultiwayTree() = default;

protected:
    void setParent(DataType *parent) { _parent = parent; }
    DataType *_parent;
    std::vector<DataType *> _children;
    std::unordered_map<DataType *, size_t> offset_map;
};

} // namespace Utils
} // namespace Vernon

#endif