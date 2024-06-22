#ifndef IDENTIFIER_MANAGER_H
#define IDENTIFIER_MANAGER_H

#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace Vernon {
namespace Utils {

class IDManager {
public:
    IDManager() : max_id(0) {}
    size_t allocateID() {
        if (usable_ids.size()) {
            int id = *usable_ids.begin();
            usable_ids.erase(id);
            return id;
        }
        return max_id++;
    }
    void deallocateID(size_t id) { usable_ids.insert(id); }
    void clear() {
        usable_ids.clear();
        max_id = 0;
    }

protected:
    std::unordered_set<size_t> usable_ids;
    size_t max_id;
};

/// \brief generic object management
template <typename T> class Container {
public:
    using PosIdx = size_t;
    using ItemId = size_t;
    using ItemIterator = typename std::vector<T>::iterator;
    using ItemConstIterator = typename std::vector<T>::const_iterator;
    ItemId addItem(const T &item) {
        ItemId size = _items.size();
        ItemId id = manager.allocateID();
        id_to_pos[id] = size;
        pos_to_id[size] = id;
        _items.emplace_back(item);
        return id;
    }
    void deleteItem(ItemId id) {
        if (id_to_pos.count(id)) {
            PosIdx pos = id_to_pos[id];
            manager.deallocateID(id);
            ItemId size = _items.size();
            ItemId last_id = pos_to_id[size - 1];
            if (last_id != id) {
                id_to_pos[last_id] = pos;
                std::swap(_items[id], _items[size - 1]);
            }
            _items.pop_back();
            id_to_pos.erase(id);
            pos_to_id.erase(size - 1);
        }
    }
    ItemId itemId(PosIdx pos) const { return pos_to_id.at(pos); }
    T &getItem(ItemId id) { return _items[id_to_pos[id]]; }
    const T &getItem(ItemId id) const { return _items.at(id_to_pos.at(id)); }
    bool hasItem(ItemId id) const { return id_to_pos.count(id); }
    std::vector<T> &items() { return _items; }
    const std::vector<T> &items() const { return _items; }
    // Begin iterator
    ItemIterator begin() { return _items.begin(); }
    // End iterator
    ItemIterator end() { return _items.end(); }
    // Begin iterator
    ItemConstIterator begin() const { return _items.begin(); }
    // End iterator
    ItemConstIterator end() const { return _items.end(); }

    size_t size() const { return _items.size(); }
    void clear() {
        id_to_pos.clear();
        pos_to_id.clear();
        _items.clear();
        manager.clear();
    }

protected:
    std::unordered_map<ItemId, PosIdx> id_to_pos;
    std::unordered_map<PosIdx, ItemId> pos_to_id;
    std::vector<T> _items;
    IDManager manager;
};

} // namespace Utils
} // namespace Vernon
#endif