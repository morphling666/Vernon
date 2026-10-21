#ifndef VERNON_GEOMETRY_MESH_ELEMENTS_H
#define VERNON_GEOMETRY_MESH_ELEMENTS_H

#include "utils/types.h"

#include <limits>
#include <utility>
#include <vector>

namespace vernon::geometry {

template <typename Tag> struct ElementIndex {
    static constexpr u32 invalid_value = std::numeric_limits<u32>::max();

    constexpr ElementIndex() = default;
    constexpr explicit ElementIndex(u32 index) : value(index) {}

    constexpr bool valid() const { return value != invalid_value; }
    constexpr bool operator==(ElementIndex other) const { return value == other.value; }
    constexpr bool operator!=(ElementIndex other) const { return value != other.value; }
    constexpr bool operator<(ElementIndex other) const { return value < other.value; }

    u32 value{invalid_value};
};

struct PointTag {};
struct EdgeTag {};
struct CornerTag {};
struct FaceTag {};

using PointIndex = ElementIndex<PointTag>;
using EdgeIndex = ElementIndex<EdgeTag>;
using CornerIndex = ElementIndex<CornerTag>;
using FaceIndex = ElementIndex<FaceTag>;

/// \brief The elements an attribute column is indexed by; Mesh has exactly one element.
enum class AttributeDomain : u8 { Point, Edge, Corner, Face, Mesh };
inline constexpr usize attribute_domain_count = 5;

/// \brief Where the elements of each domain went in a bulk renumbering: `points[old]` is the new index, invalid for a
/// removed element. Surviving elements keep their relative order.
struct ElementRemap {
    std::vector<PointIndex> points;
    std::vector<EdgeIndex> edges;
    std::vector<CornerIndex> corners;
    std::vector<FaceIndex> faces;
};

/// \brief One removal from a dense domain: element `removed` is gone and the domain's last element, `moved_from`,
/// took its slot. Equal indices mean the last element itself was removed and nothing moved.
template <typename Index> struct SlotMove {
    Index removed;
    Index moved_from;
};

/// \brief The removals of a local edit per domain, in the order they happened. Indices held outside the mesh follow
/// an edit by applying every move in order (`follow`); elements the edit added are returned by the edit itself.
struct ElementMoves {
    std::vector<SlotMove<PointIndex>> points;
    std::vector<SlotMove<EdgeIndex>> edges;
    std::vector<SlotMove<CornerIndex>> corners;
    std::vector<SlotMove<FaceIndex>> faces;

    /// \brief the index the element has after the edit, invalid when the edit removed it
    PointIndex follow(PointIndex point) const { return followMoves(points, point); }
    EdgeIndex follow(EdgeIndex edge) const { return followMoves(edges, edge); }
    CornerIndex follow(CornerIndex corner) const { return followMoves(corners, corner); }
    FaceIndex follow(FaceIndex face) const { return followMoves(faces, face); }

private:
    template <typename Index> static Index followMoves(const std::vector<SlotMove<Index>> &moves, Index index) {
        for (const SlotMove<Index> &move : moves) {
            if (index == move.removed) {
                index = Index{};
            } else if (index == move.moved_from) {
                index = move.removed;
            }
        }
        return index;
    }
};

/// \brief keeps `values`, one per element of a domain, in step with the domain's removals
template <typename T, typename Index>
void applyMoves(std::vector<T> &values, const std::vector<SlotMove<Index>> &moves) {
    for (const SlotMove<Index> &move : moves) {
        if (move.removed != move.moved_from) {
            values[move.removed.value] = std::move(values[move.moved_from.value]);
        }
        values.pop_back();
    }
}

/// \brief The indices [first, last).
template <typename Index> class IndexSpan {
public:
    class Iterator {
    public:
        explicit Iterator(u32 value) : value_(value) {}
        Index operator*() const { return Index(value_); }
        Iterator &operator++() {
            ++value_;
            return *this;
        }
        bool operator!=(const Iterator &other) const { return value_ != other.value_; }
        bool operator==(const Iterator &other) const { return value_ == other.value_; }

    private:
        u32 value_;
    };

    IndexSpan(u32 first, u32 last) : first_(first), last_(last) {}

    Iterator begin() const { return Iterator(first_); }
    Iterator end() const { return Iterator(last_); }
    usize size() const { return last_ - first_; }
    bool empty() const { return first_ == last_; }
    Index operator[](usize index) const { return Index(first_ + static_cast<u32>(index)); }

private:
    u32 first_;
    u32 last_;
};

/// \brief The elements of a cycle from `start` (a face's corners, a point's edges, an edge's corners), each step
/// given by `step`; empty when `start` is invalid. The cycle must not change while it is walked.
template <typename Index, typename Step> class CycleRange {
public:
    class Iterator {
    public:
        Iterator(Index current, Index start, const Step *step) : current_(current), start_(start), step_(step) {}
        Index operator*() const { return current_; }
        Iterator &operator++() {
            current_ = (*step_)(current_);
            if (current_ == start_) {
                current_ = Index{};
            }
            return *this;
        }
        bool operator!=(const Iterator &other) const { return current_ != other.current_; }
        bool operator==(const Iterator &other) const { return current_ == other.current_; }

    private:
        Index current_;
        Index start_;
        const Step *step_;
    };

    CycleRange(Index start, Step step) : start_(start), step_(std::move(step)) {}

    Iterator begin() const { return Iterator(start_, start_, &step_); }
    Iterator end() const { return Iterator(Index{}, start_, &step_); }
    bool empty() const { return !start_.valid(); }

    std::vector<Index> collect() const {
        std::vector<Index> result;
        for (const Index index : *this) {
            result.push_back(index);
        }
        return result;
    }

private:
    Index start_;
    Step step_;
};

} // namespace vernon::geometry

#endif
