#ifndef VERNON_GEOMETRY_MESH_ATTRIBUTES_H
#define VERNON_GEOMETRY_MESH_ATTRIBUTES_H

#include "geometry/surface_mesh/mesh_elements.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon::geometry {

using StringList = std::vector<std::string>;

namespace detail {

template <typename T, typename = void> struct HasZero : std::false_type {};
template <typename T> struct HasZero<T, std::void_t<decltype(T::Zero())>> : std::true_type {};

template <typename T> const void *attributeTypeId() {
    static const char id = 0;
    return &id;
}

} // namespace detail

/// \brief the value new elements of a column hold unless the column was added with another fill
template <typename T> T attributeZero() {
    if constexpr (std::is_arithmetic_v<T>) {
        return T{0};
    } else if constexpr (detail::HasZero<T>::value) {
        return T::Zero();
    } else {
        return T{};
    }
}

struct AttributeKey {
    std::string name;
    AttributeDomain domain{AttributeDomain::Point};

    bool operator<(const AttributeKey &other) const;
    bool operator==(const AttributeKey &other) const { return name == other.name && domain == other.domain; }
};

/// \brief e.g. "corner attribute 'normal'"
std::string describe(const AttributeKey &key);

/// \brief A column's name, domain and element type.
template <typename T> struct Attribute {
    const char *name;
    AttributeDomain domain;

    AttributeKey key() const { return {name, domain}; }
};

namespace attributes {
/// \brief always present
inline constexpr Attribute<Eigen::Vector3f> position{"position", AttributeDomain::Point};
/// \brief unit length
inline constexpr Attribute<Eigen::Vector3f> normal{"normal", AttributeDomain::Corner};
/// \brief xyz: unit direction of increasing u orthogonal to the normal; w: +1 or -1 so that cross(normal, xyz) * w
/// points toward increasing v
inline constexpr Attribute<Eigen::Vector4f> tangent{"tangent", AttributeDomain::Corner};
inline constexpr Attribute<Eigen::Vector2f> uv0{"uv0", AttributeDomain::Corner};
/// \brief linear RGBA that multiplies the material's base color and alpha, as glTF's COLOR_0 does; a mesh without it
/// draws as if it were white
inline constexpr Attribute<Eigen::Vector4f> color0{"color0", AttributeDomain::Corner};
/// \brief the section a face draws in, and so its material
inline constexpr Attribute<u32> material_slot{"material_slot", AttributeDomain::Face};
/// \brief the name of each material slot, by the value `material_slot` holds; slots past the end and empty names are
/// unnamed
inline constexpr Attribute<StringList> material_slot_names{"material_slot_names", AttributeDomain::Mesh};
/// \brief four joint indices, present together with `joint_weights`
inline constexpr Attribute<Eigen::Vector4i> joint_indices{"joint_indices", AttributeDomain::Point};
/// \brief the weights of the joints in `joint_indices`
inline constexpr Attribute<Eigen::Vector4f> joint_weights{"joint_weights", AttributeDomain::Point};
} // namespace attributes

/// \brief The values of one column behind a type-erased interface, so the journal and bulk edits move elements of
/// any element type.
class ColumnValues {
public:
    virtual ~ColumnValues() = default;

    virtual const void *type() const = 0;
    virtual usize size() const = 0;
    virtual usize bytes() const = 0;
    virtual std::unique_ptr<ColumnValues> clone() const = 0;
    /// \brief element i of the result is element `sources[i]`
    virtual std::unique_ptr<ColumnValues> gather(const std::vector<u32> &sources) const = 0;
    /// \brief moves the elements from `first` on into the result
    virtual std::unique_ptr<ColumnValues> splitTail(usize first) = 0;
    /// \brief `other` holds the same element type
    virtual void append(const ColumnValues &other) = 0;
    /// \brief appends `count` copies of the single element of `fill`
    virtual void appendFill(const ColumnValues &fill, usize count) = 0;
    virtual void truncate(usize size) = 0;
    virtual void copyElement(u32 from, u32 to) = 0;
    /// \brief element `indices[i]` takes element i of `values`
    virtual void assign(const std::vector<u32> &indices, const ColumnValues &values) = 0;
    /// \brief element `indices[i]` and element i of `values` trade places
    virtual void exchange(const std::vector<u32> &indices, ColumnValues &values) = 0;
    virtual bool elementsEqual(u32 a, u32 b) const = 0;
    virtual bool equals(const ColumnValues &other) const = 0;
};

template <typename T> class TypedColumnValues final : public ColumnValues {
public:
    TypedColumnValues() = default;
    explicit TypedColumnValues(std::vector<T> elements) : values(std::move(elements)) {}

    const void *type() const override { return detail::attributeTypeId<T>(); }
    usize size() const override { return values.size(); }
    usize bytes() const override { return values.size() * sizeof(T); }
    std::unique_ptr<ColumnValues> clone() const override { return std::make_unique<TypedColumnValues>(values); }
    std::unique_ptr<ColumnValues> gather(const std::vector<u32> &sources) const override {
        auto result = std::make_unique<TypedColumnValues>();
        result->values.reserve(sources.size());
        for (const u32 source : sources) {
            result->values.push_back(values[source]);
        }
        return result;
    }
    std::unique_ptr<ColumnValues> splitTail(usize first) override {
        auto result = std::make_unique<TypedColumnValues>(
            std::vector<T>(std::make_move_iterator(values.begin() + static_cast<std::ptrdiff_t>(first)),
                           std::make_move_iterator(values.end())));
        values.resize(first);
        return result;
    }
    void append(const ColumnValues &other) override {
        const auto &tail = static_cast<const TypedColumnValues &>(other).values;
        values.insert(values.end(), tail.begin(), tail.end());
    }
    void appendFill(const ColumnValues &fill, usize count) override {
        values.resize(values.size() + count, static_cast<const TypedColumnValues &>(fill).values.front());
    }
    void truncate(usize size) override { values.resize(size); }
    void copyElement(u32 from, u32 to) override { values[to] = values[from]; }
    void assign(const std::vector<u32> &indices, const ColumnValues &other) override {
        const auto &source = static_cast<const TypedColumnValues &>(other).values;
        for (usize i = 0; i < indices.size(); ++i) {
            values[indices[i]] = source[i];
        }
    }
    void exchange(const std::vector<u32> &indices, ColumnValues &other) override {
        auto &stored = static_cast<TypedColumnValues &>(other).values;
        for (usize i = 0; i < indices.size(); ++i) {
            std::swap(values[indices[i]], stored[i]);
        }
    }
    bool elementsEqual(u32 a, u32 b) const override { return values[a] == values[b]; }
    bool equals(const ColumnValues &other) const override {
        return other.type() == type() && static_cast<const TypedColumnValues &>(other).values == values;
    }

    std::vector<T> values;
};

/// \brief The elements [first, last) of a column.
struct ChangedRange {
    u32 first;
    u32 last;

    bool operator==(const ChangedRange &other) const { return first == other.first && last == other.last; }
};

namespace detail {

/// \brief Everything the store keeps per column; journal entries hold whole columns as these.
struct AttributeColumn {
    struct LoggedRange {
        u64 revision;
        ChangedRange range;
    };
    struct Input {
        std::string name;
        u64 revision;
    };

    AttributeDomain domain{AttributeDomain::Point};
    std::shared_ptr<ColumnValues> values;
    // single element of the column's type, the value of every appended element
    std::shared_ptr<const ColumnValues> fill;
    u64 revision{0};
    // ranges written after `log_floor`; a revision before the floor gets "everything"
    std::vector<LoggedRange> log;
    u64 log_floor{0};
    // present while the column is a mesh operator's output: the revisions of the columns it was computed from
    Option<std::vector<Input>> derived;
};

struct JournalEntry;

} // namespace detail

class MeshChange;
class SurfaceMesh;

/// \brief Typed columns per domain, one value per element, plus the reserved columns the owning `SurfaceMesh` keeps
/// its topology and adjacency in. Only the mesh changes element counts, so every column matches its domain. Copies
/// share their columns until either side writes one: a write copies that column only, so a reference from `writable`
/// is invalidated by copying the attributes.
///
/// Columns are sources or derived. A column is derived while it holds what a mesh operator produced (`produce`); it
/// remembers the revisions of the columns it was computed from, is fresh while they are unchanged, and is never
/// journaled. Any other write makes it a source.
class MeshAttributes {
public:
    /// \brief Covers the outputs of a mesh operator while it runs; see `produce`.
    class Production {
    public:
        Production(Production &&other) noexcept;
        Production &operator=(Production &&) = delete;
        Production(const Production &) = delete;
        Production &operator=(const Production &) = delete;
        /// \brief committed outputs become derived; uncommitted ones hold partial results and are removed
        ~Production();

        void commit() { committed_ = true; }

    private:
        friend class MeshAttributes;
        Production(MeshAttributes &attributes, std::vector<detail::AttributeColumn::Input> inputs);

        MeshAttributes *attributes_;
        std::vector<detail::AttributeColumn::Input> inputs_;
        bool committed_{false};
    };

    MeshAttributes();
    MeshAttributes(const MeshAttributes &other);
    MeshAttributes &operator=(const MeshAttributes &other);
    MeshAttributes(MeshAttributes &&other) noexcept;
    MeshAttributes &operator=(MeshAttributes &&other) noexcept;
    ~MeshAttributes();

    usize size(AttributeDomain domain) const { return sizes_[static_cast<usize>(domain)]; }

    template <typename T>
    Result<Unit, std::string> add(const std::string &name, AttributeDomain domain, const T &fill = attributeZero<T>());
    template <typename T>
    Result<Unit, std::string> add(const Attribute<T> &attribute, const T &fill = attributeZero<T>()) {
        return add<T>(attribute.name, attribute.domain, fill);
    }
    /// \brief positions cannot be removed
    Result<Unit, std::string> remove(const std::string &name);
    bool has(const std::string &name) const { return find(name) != nullptr; }
    Option<AttributeDomain> domain(const std::string &name) const;
    std::vector<AttributeKey> keys() const;

    /// \brief none when the column does not exist or holds another element type
    template <typename T> ConstOptionRef<std::vector<T>> get(const std::string &name) const;
    /// \brief none also when the column lives on another domain
    template <typename T> ConstOptionRef<std::vector<T>> get(const Attribute<T> &attribute) const;

    /// \brief writes element `index`; journals that element when recording
    template <typename T> Result<Unit, std::string> set(const Attribute<T> &attribute, u32 index, const T &value) {
        return set<T>(attribute, std::vector<u32>{index}, std::vector<T>{value});
    }
    /// \brief element `indices[i]` takes `values[i]`; indices must be distinct
    template <typename T>
    Result<Unit, std::string> set(const Attribute<T> &attribute, const std::vector<u32> &indices,
                                  const std::vector<T> &values);
    /// \brief elements [first, first + values.size()) take `values`
    template <typename T>
    Result<Unit, std::string> setRange(const Attribute<T> &attribute, u32 first, const std::vector<T> &values);
    /// \brief the whole column of `key` for bulk writes, added when missing; errors when the name exists on another
    /// domain or with another element type. When recording, the column's previous values are journaled whole.
    template <typename T> Result<std::reference_wrapper<std::vector<T>>, std::string> writable(const AttributeKey &key);
    template <typename T>
    Result<std::reference_wrapper<std::vector<T>>, std::string> writable(const Attribute<T> &attribute) {
        return writable<T>(attribute.key());
    }

    const std::vector<Eigen::Vector3f> &positions() const;

    /// \brief every column of `domain` other than `except` holds equal values at elements `a` and `b`
    bool elementsEqual(AttributeDomain domain, u32 a, u32 b, const std::string &except = "") const;

    /// \brief The outputs of a mesh operator about to run: until the returned scope ends, the named columns are
    /// written without journaling, and when a committed scope ends each present output becomes derived from
    /// `inputs` (whose current revisions, and the topology's, it remembers). An output that is a source is journaled
    /// once before it turns derived.
    Production produce(const std::vector<AttributeKey> &outputs, const std::vector<AttributeKey> &inputs);
    bool isDerived(const std::string &name) const;
    /// \brief a source, or a derived column whose inputs and topology are unchanged since it was produced and whose
    /// derived inputs are fresh
    bool isFresh(const std::string &name) const;

    /// \brief advances on every write of the column
    u64 revision(const std::string &name) const;
    /// \brief the element ranges written after `revision`, merged; none when the whole column may have changed (a
    /// whole-column write, a revision older than the log, or one this column never held, such as a diverged copy's).
    /// Undo and redo are writes too, of the elements they restore.
    Option<std::vector<ChangedRange>> changedSince(const std::string &name, u64 revision) const;
    /// \brief the bytes of every column, and of the reserved adjacency columns alone
    usize bytes() const;
    usize adjacencyBytes() const;

    Result<Unit, std::string> validate() const;

private:
    friend class MeshChange;
    friend class SurfaceMesh;
    using Column = detail::AttributeColumn;

    enum class Reserved : u8 {
        CornerPoint,
        CornerEdge,
        CornerNext,
        FaceFirst,
        FaceSize,
        EdgePoints,
        PointEdge,
        EdgeDiskNext,
        EdgeDiskPrev,
        EdgeCorner,
        CornerRadialNext,
        CornerRadialPrev,
        CornerFace,
        CornerPrev,
    };
    static constexpr usize reserved_count = 14;
    static constexpr usize topology_reserved_count = 6;
    static const char *reservedName(Reserved reserved);
    static AttributeDomain reservedDomain(Reserved reserved);
    static bool isReservedName(const std::string &name) { return !name.empty() && name.front() == '.'; }

    /// \brief the user column `name`; reserved columns are not found
    const Column *find(const std::string &name) const;
    Result<Column *, std::string> userColumn(const std::string &name, AttributeDomain domain, const void *type);
    template <typename T> Result<Column *, std::string> userColumn(const Attribute<T> &attribute) {
        return userColumn(attribute.name, attribute.domain, detail::attributeTypeId<T>());
    }
    Result<Unit, std::string> addColumn(const std::string &name, AttributeDomain domain,
                                        std::unique_ptr<ColumnValues> values, std::unique_ptr<ColumnValues> fill);

    /// \brief writes of `name` are journaled and advance the state: the column is a source (or reserved) and no
    /// production covers it
    bool tracked(const std::string &name, const Column &column) const;
    /// \brief before a user write: a derived column outside a production turns into a source
    void promote(const std::string &name, Column &column);
    void writeElements(const std::string &name, Column &column, const std::vector<u32> &indices,
                       const ColumnValues &values);
    /// \brief the column's values for a whole-column write
    ColumnValues &replaceValues(const std::string &name, Column &column);
    void touch(Column &column, Option<ChangedRange> range);
    void advance();

    // Reserved columns: written by the mesh only, always journaled.
    bool hasReserved(Reserved reserved) const { return reserved_[static_cast<usize>(reserved)] != nullptr; }
    template <typename T> const std::vector<T> &reserved(Reserved reserved) const {
        return static_cast<const TypedColumnValues<T> &>(*reserved_[static_cast<usize>(reserved)]->values).values;
    }
    template <typename T> void setReserved(Reserved reserved, u32 index, const T &value) {
        writeElements(reservedName(reserved), *reserved_[static_cast<usize>(reserved)], {index},
                      TypedColumnValues<T>(std::vector<T>{value}));
    }
    template <typename T> void addReserved(Reserved reserved, std::vector<T> values) {
        addReservedValues(reserved, std::make_unique<TypedColumnValues<T>>(std::move(values)),
                          std::make_unique<TypedColumnValues<T>>(std::vector<T>{T{}}));
    }
    void addReservedValues(Reserved reserved, std::unique_ptr<ColumnValues> values, std::unique_ptr<ColumnValues> fill);
    void removeReserved(Reserved reserved);
    void refreshReserved();

    // Structural edits by the mesh; each is journaled when recording.
    /// \brief appends elements holding each column's fill, or removes the last elements
    void resize(AttributeDomain domain, usize size);
    /// \brief element `to` of every column of `domain` takes element `from`; with `data_only`, reserved columns are
    /// left alone
    void copyElement(AttributeDomain domain, u32 from, u32 to, bool data_only);
    /// \brief the domain becomes `sources.size()` elements, element i of each data column a copy of old element
    /// `sources[i]`; its reserved columns become `topology` (which must cover every reserved topology column of the
    /// domain, and the adjacency must be released)
    void replaceDomain(AttributeDomain domain, const std::vector<u32> &sources,
                       std::vector<std::pair<Reserved, std::unique_ptr<ColumnValues>>> topology);

    void record(detail::JournalEntry entry);
    void apply(detail::JournalEntry &entry);

    std::map<std::string, Column> columns_;
    std::array<usize, attribute_domain_count> sizes_{0, 0, 0, 0, 1};
    std::array<Column *, reserved_count> reserved_{};
    // identifies the journaled state: advances on every journaled write, and a change applies only to the state
    // it was recorded against
    u64 state_;
    MeshChange *recording_{nullptr};
    // outputs of the production in progress
    std::vector<std::string> producing_;
};

/// \brief the Mesh-domain `material_slot_names`, empty when absent
const StringList &materialSlotNames(const MeshAttributes &attributes);
Result<Unit, std::string> setMaterialSlotNames(MeshAttributes &attributes, StringList names);

template <typename T>
Result<Unit, std::string> MeshAttributes::add(const std::string &name, AttributeDomain domain, const T &fill) {
    return addColumn(name, domain, std::make_unique<TypedColumnValues<T>>(std::vector<T>(size(domain), fill)),
                     std::make_unique<TypedColumnValues<T>>(std::vector<T>{fill}));
}

template <typename T> ConstOptionRef<std::vector<T>> MeshAttributes::get(const std::string &name) const {
    const Column *column = find(name);
    if (column == nullptr || column->values->type() != detail::attributeTypeId<T>()) {
        return none;
    }
    return std::cref(static_cast<const TypedColumnValues<T> &>(*column->values).values);
}

template <typename T> ConstOptionRef<std::vector<T>> MeshAttributes::get(const Attribute<T> &attribute) const {
    const Column *column = find(attribute.name);
    if (column == nullptr || column->domain != attribute.domain) {
        return none;
    }
    return get<T>(attribute.name);
}

template <typename T>
Result<Unit, std::string> MeshAttributes::set(const Attribute<T> &attribute, const std::vector<u32> &indices,
                                              const std::vector<T> &values) {
    auto column = userColumn(attribute);
    if (!column) {
        return Err(std::move(column).unwrap_err());
    }
    if (indices.size() != values.size()) {
        return Err("setting " + describe(attribute.key()) + " needs one value per index");
    }
    std::vector<u32> sorted = indices;
    std::sort(sorted.begin(), sorted.end());
    if (std::adjacent_find(sorted.begin(), sorted.end()) != sorted.end()) {
        return Err("setting " + describe(attribute.key()) + " repeats an index");
    }
    if (!sorted.empty() && sorted.back() >= size(attribute.domain)) {
        return Err("setting " + describe(attribute.key()) + " names an element outside the mesh");
    }
    promote(attribute.name, *column.unwrap());
    writeElements(attribute.name, *column.unwrap(), indices, TypedColumnValues<T>(values));
    return Ok(unit);
}

template <typename T>
Result<Unit, std::string> MeshAttributes::setRange(const Attribute<T> &attribute, u32 first,
                                                   const std::vector<T> &values) {
    std::vector<u32> indices(values.size());
    for (u32 i = 0; i < indices.size(); ++i) {
        indices[i] = first + i;
    }
    return set<T>(attribute, indices, values);
}

template <typename T>
Result<std::reference_wrapper<std::vector<T>>, std::string> MeshAttributes::writable(const AttributeKey &key) {
    if (!has(key.name)) {
        auto added = add<T>(key.name, key.domain);
        if (!added) {
            return Err(std::move(added).unwrap_err());
        }
    }
    auto column = userColumn(key.name, key.domain, detail::attributeTypeId<T>());
    if (!column) {
        return Err(std::move(column).unwrap_err());
    }
    promote(key.name, *column.unwrap());
    return Ok(std::ref(static_cast<TypedColumnValues<T> &>(replaceValues(key.name, *column.unwrap())).values));
}

} // namespace vernon::geometry

#endif
