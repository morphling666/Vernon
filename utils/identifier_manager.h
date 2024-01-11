#ifndef IDENTIFIER_MANAGER_H
#define IDENTIFIER_MANAGER_H

#include <vector>

namespace Vernon {
namespace Utils {

class IdentifierManager {
public:
    IdentifierManager() : max_id(0) {}
    int allocateID() {
        if (usable_ids.size()) {
            int id = usable_ids.back();
            usable_ids.pop_back();
            return id;
        }
        return max_id++;
    }
    void deallocateID(int id) { usable_ids.emplace_back(id); }

protected:
    std::vector<int> usable_ids;
    int max_id;
};

} // namespace Utils
} // namespace Vernon
#endif