#include "mesh_attributes.h"

#include "mesh_change.h"
#include "mesh_journal.h"

#include <atomic>

namespace vernon::geometry {

namespace {

// Revisions and state ids come from one process-wide counter, so they are unique across copies of a mesh and a
// device mirror can key uploads by revision alone.
u64 nextRevision() {
    static std::atomic<u64> counter{1};
    return counter.fetch_add(1, std::memory_order_relaxed);
}

constexpr usize max_logged_ranges = 32;

const char *domainName(AttributeDomain domain) {
    switch (domain) {
    case AttributeDomain::Point:
        return "point";
    case AttributeDomain::Edge:
        return "edge";
    case AttributeDomain::Corner:
        return "corner";
    case AttributeDomain::Face:
        return "face";
    case AttributeDomain::Mesh:
        return "mesh";
    }
    return "unknown";
}

void detach(detail::AttributeColumn &column) {
    if (column.values.use_count() > 1) {
        column.values = column.values->clone();
    }
}

std::vector<ChangedRange> runs(std::vector<u32> indices) {
    std::sort(indices.begin(), indices.end());
    std::vector<ChangedRange> result;
    for (const u32 index : indices) {
        if (!result.empty() && result.back().last >= index) {
            result.back().last = std::max(result.back().last, index + 1);
        } else {
            result.push_back({index, index + 1});
        }
    }
    return result;
}

} // namespace

bool AttributeKey::operator<(const AttributeKey &other) const {
    if (name != other.name) {
        return name < other.name;
    }
    return domain < other.domain;
}

std::string describe(const AttributeKey &key) {
    return std::string(domainName(key.domain)) + " attribute '" + key.name + "'";
}

MeshAttributes::Production::Production(MeshAttributes &attributes, std::vector<detail::AttributeColumn::Input> inputs)
    : attributes_(&attributes), inputs_(std::move(inputs)) {}

MeshAttributes::Production::Production(Production &&other) noexcept
    : attributes_(other.attributes_), inputs_(std::move(other.inputs_)), committed_(other.committed_) {
    other.attributes_ = nullptr;
}

MeshAttributes::Production::~Production() {
    if (attributes_ == nullptr) {
        return;
    }
    for (const std::string &name : attributes_->producing_) {
        auto column = attributes_->columns_.find(name);
        if (column == attributes_->columns_.end()) {
            continue;
        }
        if (committed_) {
            column->second.derived = inputs_;
        } else {
            attributes_->columns_.erase(column);
        }
    }
    attributes_->producing_.clear();
}

MeshAttributes::MeshAttributes() : state_(nextRevision()) {
    const u64 revision = nextRevision();
    Column column;
    column.domain = attributes::position.domain;
    column.values = std::make_shared<TypedColumnValues<Eigen::Vector3f>>();
    column.fill =
        std::make_shared<TypedColumnValues<Eigen::Vector3f>>(std::vector<Eigen::Vector3f>{Eigen::Vector3f::Zero()});
    column.revision = revision;
    column.log_floor = revision;
    columns_.emplace(attributes::position.name, std::move(column));
}

MeshAttributes::MeshAttributes(const MeshAttributes &other)
    : columns_(other.columns_), sizes_(other.sizes_), state_(other.state_) {
    refreshReserved();
}

MeshAttributes &MeshAttributes::operator=(const MeshAttributes &other) {
    if (this != &other) {
        columns_ = other.columns_;
        sizes_ = other.sizes_;
        state_ = other.state_;
        recording_ = nullptr;
        producing_.clear();
        refreshReserved();
    }
    return *this;
}

MeshAttributes::MeshAttributes(MeshAttributes &&other) noexcept
    : columns_(std::move(other.columns_)), sizes_(other.sizes_), state_(other.state_) {
    refreshReserved();
    other.refreshReserved();
}

MeshAttributes &MeshAttributes::operator=(MeshAttributes &&other) noexcept {
    if (this != &other) {
        columns_ = std::move(other.columns_);
        sizes_ = other.sizes_;
        state_ = other.state_;
        recording_ = nullptr;
        producing_.clear();
        refreshReserved();
        other.refreshReserved();
    }
    return *this;
}

MeshAttributes::~MeshAttributes() = default;

const char *MeshAttributes::reservedName(Reserved reserved) {
    switch (reserved) {
    case Reserved::CornerPoint:
        return ".corner_point";
    case Reserved::CornerEdge:
        return ".corner_edge";
    case Reserved::CornerNext:
        return ".corner_next";
    case Reserved::FaceFirst:
        return ".face_first";
    case Reserved::FaceSize:
        return ".face_size";
    case Reserved::EdgePoints:
        return ".edge_points";
    case Reserved::PointEdge:
        return ".point_edge";
    case Reserved::EdgeDiskNext:
        return ".edge_disk_next";
    case Reserved::EdgeDiskPrev:
        return ".edge_disk_prev";
    case Reserved::EdgeCorner:
        return ".edge_corner";
    case Reserved::CornerRadialNext:
        return ".corner_radial_next";
    case Reserved::CornerRadialPrev:
        return ".corner_radial_prev";
    case Reserved::CornerFace:
        return ".corner_face";
    case Reserved::CornerPrev:
        return ".corner_prev";
    }
    return "";
}

AttributeDomain MeshAttributes::reservedDomain(Reserved reserved) {
    switch (reserved) {
    case Reserved::PointEdge:
        return AttributeDomain::Point;
    case Reserved::EdgePoints:
    case Reserved::EdgeDiskNext:
    case Reserved::EdgeDiskPrev:
    case Reserved::EdgeCorner:
        return AttributeDomain::Edge;
    case Reserved::FaceFirst:
    case Reserved::FaceSize:
        return AttributeDomain::Face;
    case Reserved::CornerPoint:
    case Reserved::CornerEdge:
    case Reserved::CornerNext:
    case Reserved::CornerRadialNext:
    case Reserved::CornerRadialPrev:
    case Reserved::CornerFace:
    case Reserved::CornerPrev:
        return AttributeDomain::Corner;
    }
    return AttributeDomain::Point;
}

const MeshAttributes::Column *MeshAttributes::find(const std::string &name) const {
    if (isReservedName(name)) {
        return nullptr;
    }
    auto column = columns_.find(name);
    return column == columns_.end() ? nullptr : &column->second;
}

Result<MeshAttributes::Column *, std::string> MeshAttributes::userColumn(const std::string &name,
                                                                         AttributeDomain domain, const void *type) {
    const AttributeKey key{name, domain};
    auto column = isReservedName(name) ? columns_.end() : columns_.find(name);
    if (column == columns_.end()) {
        return Err("the mesh has no " + describe(key));
    }
    if (column->second.domain != domain) {
        return Err("the mesh holds '" + name + "' on another domain than the " + describe(key));
    }
    if (column->second.values->type() != type) {
        return Err("the mesh holds " + describe(key) + " with another element type");
    }
    return Ok(&column->second);
}

Result<Unit, std::string> MeshAttributes::addColumn(const std::string &name, AttributeDomain domain,
                                                    std::unique_ptr<ColumnValues> values,
                                                    std::unique_ptr<ColumnValues> fill) {
    if (name.empty() || isReservedName(name)) {
        return Err("attribute names must not be empty or start with '.', got '" + name + "'");
    }
    if (columns_.count(name) != 0) {
        return Err("attribute '" + name + "' already exists");
    }
    const bool produced = std::find(producing_.begin(), producing_.end(), name) != producing_.end();
    if (!produced && recording_ != nullptr) {
        record({detail::ColumnEntry{name, none}});
    }
    Column column;
    column.domain = domain;
    column.values = std::move(values);
    column.fill = std::move(fill);
    if (produced) {
        column.derived = std::vector<Column::Input>{};
    }
    touch(column, none);
    columns_.emplace(name, std::move(column));
    if (!produced) {
        advance();
    }
    return Ok(unit);
}

Result<Unit, std::string> MeshAttributes::remove(const std::string &name) {
    if (name == attributes::position.name) {
        return Err(std::string("positions cannot be removed"));
    }
    auto column = isReservedName(name) ? columns_.end() : columns_.find(name);
    if (column == columns_.end()) {
        return Err("attribute '" + name + "' does not exist");
    }
    if (tracked(name, column->second)) {
        if (recording_ != nullptr) {
            record({detail::ColumnEntry{name, std::move(column->second)}});
        }
        advance();
    }
    columns_.erase(column);
    return Ok(unit);
}

Option<AttributeDomain> MeshAttributes::domain(const std::string &name) const {
    const Column *column = find(name);
    if (column == nullptr) {
        return none;
    }
    return column->domain;
}

std::vector<AttributeKey> MeshAttributes::keys() const {
    std::vector<AttributeKey> result;
    for (const auto &[name, column] : columns_) {
        if (!isReservedName(name)) {
            result.push_back({name, column.domain});
        }
    }
    return result;
}

const std::vector<Eigen::Vector3f> &MeshAttributes::positions() const {
    return static_cast<const TypedColumnValues<Eigen::Vector3f> &>(*columns_.at(attributes::position.name).values)
        .values;
}

bool MeshAttributes::elementsEqual(AttributeDomain domain, u32 a, u32 b, const std::string &except) const {
    for (const auto &[name, column] : columns_) {
        if (column.domain == domain && name != except && !isReservedName(name) && !column.values->elementsEqual(a, b)) {
            return false;
        }
    }
    return true;
}

bool MeshAttributes::tracked(const std::string &name, const Column &column) const {
    return !column.derived && std::find(producing_.begin(), producing_.end(), name) == producing_.end();
}

void MeshAttributes::promote(const std::string &name, Column &column) {
    if (!column.derived || std::find(producing_.begin(), producing_.end(), name) != producing_.end()) {
        return;
    }
    if (recording_ != nullptr) {
        record({detail::ColumnEntry{name, column}});
    }
    column.derived = none;
    advance();
}

void MeshAttributes::writeElements(const std::string &name, Column &column, const std::vector<u32> &indices,
                                   const ColumnValues &values) {
    const bool journaled = tracked(name, column);
    if (journaled && recording_ != nullptr) {
        record({detail::ElementsEntry{name, indices, column.values->gather(indices)}});
    }
    detach(column);
    column.values->assign(indices, values);
    for (const ChangedRange &range : runs(indices)) {
        touch(column, range);
    }
    if (journaled) {
        advance();
    }
}

ColumnValues &MeshAttributes::replaceValues(const std::string &name, Column &column) {
    const bool journaled = tracked(name, column);
    if (journaled && recording_ != nullptr) {
        record({detail::ColumnEntry{name, column}});
    }
    detach(column);
    touch(column, none);
    if (journaled) {
        advance();
    }
    return *column.values;
}

void MeshAttributes::touch(Column &column, Option<ChangedRange> range) {
    // Every revision the column takes stays in the log until trimmed, so `changedSince` can tell a revision of this
    // column's history from one of a diverged copy's; merging entries would erase that.
    column.revision = nextRevision();
    if (!range) {
        column.log.clear();
        column.log_floor = column.revision;
        return;
    }
    column.log.push_back({column.revision, range.unwrap()});
    if (column.log.size() > max_logged_ranges) {
        column.log_floor = column.log.front().revision;
        column.log.erase(column.log.begin());
    }
}

void MeshAttributes::advance() { state_ = nextRevision(); }

MeshAttributes::Production MeshAttributes::produce(const std::vector<AttributeKey> &outputs,
                                                   const std::vector<AttributeKey> &inputs) {
    for (const AttributeKey &output : outputs) {
        auto column = columns_.find(output.name);
        if (column != columns_.end() && !column->second.derived) {
            if (recording_ != nullptr) {
                record({detail::ColumnEntry{output.name, column->second}});
            }
            advance();
        }
        producing_.push_back(output.name);
    }
    std::vector<Column::Input> captured;
    for (const AttributeKey &input : inputs) {
        captured.push_back({input.name, revision(input.name)});
    }
    for (usize reserved = 0; reserved < topology_reserved_count; ++reserved) {
        captured.push_back({reservedName(static_cast<Reserved>(reserved)), reserved_[reserved]->revision});
    }
    return Production(*this, std::move(captured));
}

bool MeshAttributes::isDerived(const std::string &name) const {
    const Column *column = find(name);
    return column != nullptr && column->derived.has_value();
}

bool MeshAttributes::isFresh(const std::string &name) const {
    const Column *column = find(name);
    if (column == nullptr) {
        return false;
    }
    // A derived input that is stale will be recomputed and change, so freshness is transitive. Columns produced
    // from each other (only possible through direct `produce` calls) can never be shown fresh.
    std::vector<const Column *> visiting;
    std::function<bool(const Column &)> fresh = [&](const Column &derived) {
        if (!derived.derived) {
            return true;
        }
        if (std::find(visiting.begin(), visiting.end(), &derived) != visiting.end()) {
            return false;
        }
        visiting.push_back(&derived);
        for (const Column::Input &input : derived.derived.unwrap()) {
            auto source = columns_.find(input.name);
            if (source == columns_.end() || source->second.revision != input.revision || !fresh(source->second)) {
                return false;
            }
        }
        visiting.pop_back();
        return true;
    };
    return fresh(*column);
}

u64 MeshAttributes::revision(const std::string &name) const {
    const Column *column = find(name);
    return column == nullptr ? 0 : column->revision;
}

Option<std::vector<ChangedRange>> MeshAttributes::changedSince(const std::string &name, u64 revision) const {
    const Column *column = find(name);
    if (column == nullptr || (revision != column->log_floor && std::none_of(column->log.begin(), column->log.end(),
                                                                            [&](const Column::LoggedRange &logged) {
                                                                                return logged.revision == revision;
                                                                            }))) {
        return none;
    }
    std::vector<ChangedRange> ranges;
    for (const Column::LoggedRange &logged : column->log) {
        if (logged.revision > revision) {
            ranges.push_back(logged.range);
        }
    }
    std::sort(ranges.begin(), ranges.end(),
              [](const ChangedRange &a, const ChangedRange &b) { return a.first < b.first; });
    std::vector<ChangedRange> merged;
    for (const ChangedRange &range : ranges) {
        if (!merged.empty() && range.first <= merged.back().last) {
            merged.back().last = std::max(merged.back().last, range.last);
        } else {
            merged.push_back(range);
        }
    }
    return merged;
}

usize MeshAttributes::bytes() const {
    usize total = 0;
    for (const auto &[name, column] : columns_) {
        total += column.values->bytes();
    }
    return total;
}

usize MeshAttributes::adjacencyBytes() const {
    usize total = 0;
    for (usize reserved = topology_reserved_count; reserved < reserved_count; ++reserved) {
        if (reserved_[reserved] != nullptr) {
            total += reserved_[reserved]->values->bytes();
        }
    }
    return total;
}

Result<Unit, std::string> MeshAttributes::validate() const {
    if (size(AttributeDomain::Mesh) != 1) {
        return Err(std::string("the mesh domain must hold exactly one element"));
    }
    const Column *positions = find(attributes::position.name);
    if (positions == nullptr || positions->domain != AttributeDomain::Point ||
        positions->values->type() != detail::attributeTypeId<Eigen::Vector3f>()) {
        return Err(std::string("positions must be a point column of Vector3f"));
    }
    for (const auto &[name, column] : columns_) {
        if (column.values->size() != size(column.domain)) {
            return Err("attribute '" + name + "' holds " + std::to_string(column.values->size()) +
                       " elements, its domain " + std::to_string(size(column.domain)));
        }
        if (column.fill == nullptr || column.fill->size() != 1 || column.fill->type() != column.values->type()) {
            return Err("attribute '" + name + "' needs a fill of one element of its type");
        }
        if (isReservedName(name) && column.derived) {
            return Err("reserved column '" + name + "' cannot be derived");
        }
    }
    for (usize reserved = 0; reserved < reserved_count; ++reserved) {
        auto column = columns_.find(reservedName(static_cast<Reserved>(reserved)));
        const Column *expected = column == columns_.end() ? nullptr : &column->second;
        if (reserved_[reserved] != expected) {
            return Err(std::string("the reserved column cache disagrees with the columns"));
        }
        if (expected != nullptr && expected->domain != reservedDomain(static_cast<Reserved>(reserved))) {
            return Err("reserved column '" + std::string(reservedName(static_cast<Reserved>(reserved))) +
                       "' lives on the wrong domain");
        }
    }
    return Ok(unit);
}

void MeshAttributes::addReservedValues(Reserved reserved, std::unique_ptr<ColumnValues> values,
                                       std::unique_ptr<ColumnValues> fill) {
    const std::string name = reservedName(reserved);
    if (recording_ != nullptr) {
        record({detail::ColumnEntry{name, none}});
    }
    Column column;
    column.domain = reservedDomain(reserved);
    column.values = std::move(values);
    column.fill = std::move(fill);
    touch(column, none);
    columns_.emplace(name, std::move(column));
    advance();
    refreshReserved();
}

void MeshAttributes::removeReserved(Reserved reserved) {
    auto column = columns_.find(reservedName(reserved));
    if (recording_ != nullptr) {
        record({detail::ColumnEntry{column->first, std::move(column->second)}});
    }
    columns_.erase(column);
    advance();
    refreshReserved();
}

void MeshAttributes::refreshReserved() {
    for (usize reserved = 0; reserved < reserved_count; ++reserved) {
        auto column = columns_.find(reservedName(static_cast<Reserved>(reserved)));
        reserved_[reserved] = column == columns_.end() ? nullptr : &column->second;
    }
}

void MeshAttributes::resize(AttributeDomain domain, usize size) {
    const usize current = this->size(domain);
    if (size == current) {
        return;
    }
    detail::SizeEntry entry{domain, current, {}};
    for (auto &[name, column] : columns_) {
        if (column.domain != domain) {
            continue;
        }
        detach(column);
        if (size < current) {
            if (tracked(name, column) && recording_ != nullptr) {
                entry.tails.emplace_back(name, column.values->splitTail(size));
            } else {
                column.values->truncate(size);
            }
            touch(column, ChangedRange{static_cast<u32>(size), static_cast<u32>(size)});
        } else {
            column.values->appendFill(*column.fill, size - current);
            touch(column, ChangedRange{static_cast<u32>(current), static_cast<u32>(size)});
        }
    }
    sizes_[static_cast<usize>(domain)] = size;
    if (recording_ != nullptr) {
        record({std::move(entry)});
    }
    advance();
}

void MeshAttributes::copyElement(AttributeDomain domain, u32 from, u32 to, bool data_only) {
    for (auto &[name, column] : columns_) {
        if (column.domain == domain && !(data_only && isReservedName(name))) {
            writeElements(name, column, {to}, *column.values->gather({from}));
        }
    }
}

void MeshAttributes::replaceDomain(AttributeDomain domain, const std::vector<u32> &sources,
                                   std::vector<std::pair<Reserved, std::unique_ptr<ColumnValues>>> topology) {
    detail::DomainEntry entry{domain, size(domain), {}};
    std::map<std::string, std::shared_ptr<const ColumnValues>> reserved_fills;
    for (auto column = columns_.begin(); column != columns_.end();) {
        if (column->second.domain != domain) {
            ++column;
            continue;
        }
        if (isReservedName(column->first)) {
            reserved_fills.emplace(column->first, column->second.fill);
            if (recording_ != nullptr) {
                entry.columns.emplace(column->first, std::move(column->second));
            }
            column = columns_.erase(column);
            continue;
        }
        std::shared_ptr<ColumnValues> gathered = column->second.values->gather(sources);
        if (tracked(column->first, column->second) && recording_ != nullptr) {
            entry.columns.emplace(column->first, column->second);
        }
        column->second.values = std::move(gathered);
        touch(column->second, none);
        ++column;
    }
    for (auto &[reserved, values] : topology) {
        Column column;
        column.domain = domain;
        column.values = std::move(values);
        column.fill = reserved_fills.at(reservedName(reserved));
        touch(column, none);
        columns_.emplace(reservedName(reserved), std::move(column));
    }
    sizes_[static_cast<usize>(domain)] = sources.size();
    if (recording_ != nullptr) {
        record({std::move(entry)});
    }
    refreshReserved();
    advance();
}

void MeshAttributes::record(detail::JournalEntry entry) { recording_->entries_.push_back(std::move(entry)); }

void MeshAttributes::apply(detail::JournalEntry &journal) {
    std::visit(
        [this](auto &entry) {
            using Entry = std::decay_t<decltype(entry)>;
            if constexpr (std::is_same_v<Entry, detail::ElementsEntry>) {
                auto column = columns_.find(entry.name);
                if (column == columns_.end()) {
                    return;
                }
                detach(column->second);
                column->second.values->exchange(entry.indices, *entry.values);
                for (const ChangedRange &range : runs(entry.indices)) {
                    touch(column->second, range);
                }
            } else if constexpr (std::is_same_v<Entry, detail::SizeEntry>) {
                const usize current = size(entry.domain);
                std::vector<std::pair<std::string, std::unique_ptr<ColumnValues>>> tails;
                for (auto &[name, column] : columns_) {
                    if (column.domain != entry.domain) {
                        continue;
                    }
                    detach(column);
                    if (entry.size < current) {
                        if (column.derived) {
                            column.values->truncate(entry.size);
                        } else {
                            tails.emplace_back(name, column.values->splitTail(entry.size));
                        }
                        touch(column, ChangedRange{static_cast<u32>(entry.size), static_cast<u32>(entry.size)});
                        continue;
                    }
                    auto tail = std::find_if(entry.tails.begin(), entry.tails.end(),
                                             [&name = name](const auto &stored) { return stored.first == name; });
                    if (tail != entry.tails.end()) {
                        column.values->append(*tail->second);
                    } else {
                        column.values->appendFill(*column.fill, entry.size - current);
                    }
                    touch(column, ChangedRange{static_cast<u32>(current), static_cast<u32>(entry.size)});
                }
                sizes_[static_cast<usize>(entry.domain)] = entry.size;
                entry.size = current;
                entry.tails = std::move(tails);
            } else if constexpr (std::is_same_v<Entry, detail::ColumnEntry>) {
                Option<Column> current;
                auto column = columns_.find(entry.name);
                if (column != columns_.end()) {
                    current = std::move(column->second);
                    columns_.erase(column);
                }
                if (entry.column) {
                    Column restored = std::move(entry.column).unwrap();
                    touch(restored, none);
                    columns_.emplace(entry.name, std::move(restored));
                }
                entry.column = std::move(current);
            } else {
                std::map<std::string, Column> current;
                for (auto column = columns_.begin(); column != columns_.end();) {
                    if (column->second.domain != entry.domain) {
                        ++column;
                        continue;
                    }
                    if (!column->second.derived) {
                        current.emplace(column->first, std::move(column->second));
                    }
                    column = columns_.erase(column);
                }
                for (auto &[name, column] : entry.columns) {
                    touch(column, none);
                    columns_.emplace(name, std::move(column));
                }
                entry.columns = std::move(current);
                const usize current_size = size(entry.domain);
                sizes_[static_cast<usize>(entry.domain)] = entry.size;
                entry.size = current_size;
            }
        },
        journal.value);
    refreshReserved();
}

const StringList &materialSlotNames(const MeshAttributes &attributes) {
    static const StringList empty;
    auto names = attributes.get(attributes::material_slot_names);
    return names ? names.unwrap().get().front() : empty;
}

Result<Unit, std::string> setMaterialSlotNames(MeshAttributes &attributes, StringList names) {
    if (!attributes.has(attributes::material_slot_names.name)) {
        auto added = attributes.add(attributes::material_slot_names);
        if (!added) {
            return added;
        }
    }
    return attributes.set(attributes::material_slot_names, 0, names);
}

} // namespace vernon::geometry
