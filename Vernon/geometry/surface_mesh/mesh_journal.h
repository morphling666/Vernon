#ifndef VERNON_GEOMETRY_MESH_JOURNAL_H
#define VERNON_GEOMETRY_MESH_JOURNAL_H

#include "geometry/surface_mesh/mesh_attributes.h"

#include <variant>

namespace vernon::geometry::detail {

// Every entry holds the other side of a swap: applying it exchanges the stored state with the current one, so one
// apply serves undo (entries last to first) and redo (first to last).

/// \brief elements `indices` of a source column
struct ElementsEntry {
    std::string name;
    std::vector<u32> indices;
    std::unique_ptr<ColumnValues> values;
};

/// \brief a domain's other element count, and the source columns' elements beyond the smaller count
struct SizeEntry {
    AttributeDomain domain;
    usize size;
    std::vector<std::pair<std::string, std::unique_ptr<ColumnValues>>> tails;
};

/// \brief the other state of a named column, absent when the column did not exist
struct ColumnEntry {
    std::string name;
    Option<AttributeColumn> column;
};

/// \brief a domain's other element count and its other source columns
struct DomainEntry {
    AttributeDomain domain;
    usize size;
    std::map<std::string, AttributeColumn> columns;
};

struct JournalEntry {
    std::variant<ElementsEntry, SizeEntry, ColumnEntry, DomainEntry> value;
};

} // namespace vernon::geometry::detail

#endif
