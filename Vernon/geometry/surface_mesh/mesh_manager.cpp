#include "mesh_manager.h"
#include "surface_mesh.h"

namespace vernon::geometry {

VertexAttrTag::VertexAttrTag(Kind kind, int slot_id) : kind_(kind), slot_id_(slot_id) {}

VertexAttrTag::VertexAttrTag(std::string attr_key, DataType dtype, uint8_t shape0, uint8_t shape1, int slot_id)
    : kind_(getCustomzedKind(dtype, shape0, shape1)), slot_id_(slot_id), attr_key_(std::move(attr_key)) {}

bool VertexAttrTag::operator==(const VertexAttrTag &tag) const {
    bool cond = (kind_ == tag.kind_) && (slot_id_ == tag.slot_id_);
    if (cond) {
        // customzed type
        if (attr_key_.has_value()) {
            return attr_key_.value() == tag.attr_key_.value();
        }
    }
    return false;
}

DataType VertexAttrTag::getDataType() const { return static_cast<DataType>((kind_ >> 8) & 0x000000ff); }

int VertexAttrTag::elemNum() const { return getShape0() * getShape1(); }

std::pair<int, int> VertexAttrTag::getShape() const { return {getShape0(), getShape1()}; }

uint32_t VertexAttrTag::kind() const { return kind_; }

int VertexAttrTag::slotId() const { return slot_id_; }

const Option<std::string> &VertexAttrTag::attrKey() const { return attr_key_; }

int VertexAttrTag::getShape0() const { return kind_ >> 24; }

int VertexAttrTag::getShape1() const { return (kind_ >> 16) & 0x000000ff; }

uint32_t VertexAttrTag::getCustomzedKind(DataType dtype, uint8_t shape0, uint8_t shape1) const {
    return static_cast<int>(shape0) << 24 | static_cast<int>(shape1) << 16 | static_cast<int>(dtype) << 8 | 10;
}

std::string IndexTriangle::triangleKey() const {
    std::string key;
    for (auto val : utils::canonPermutation({a, b, c})) {
        key += std::to_string(val) + "_";
    }
    return key;
}

void VertexAttr::setAttr(const VertexAttrTag &tag, Eigen::VectorXf data) { attrs_[tag] = std::move(data); }

void VertexAttr::removeAttr(const VertexAttrTag &tag) { attrs_.erase(tag); }

bool VertexAttr::hasAttr(const VertexAttrTag &tag) const { return attrs_.count(tag); }

const Eigen::VectorXf &VertexAttr::getAttr(const VertexAttrTag &tag) const { return attrs_.at(tag); }

VertexAttr::Iterator VertexAttr::begin() { return attrs_.begin(); }

VertexAttr::Iterator VertexAttr::end() { return attrs_.end(); }

VertexAttr::ConstIterator VertexAttr::begin() const { return attrs_.begin(); }

VertexAttr::ConstIterator VertexAttr::end() const { return attrs_.end(); }

VertexAttr::ConstIterator VertexAttr::cbegin() const { return attrs_.cbegin(); }

VertexAttr::ConstIterator VertexAttr::cend() const { return attrs_.cend(); }

VertexAttrBuffer::VertexAttrBuffer(int elem_num) : elem_num_(elem_num) {}

void VertexAttrBuffer::append(const Eigen::VectorXf &data) {
    if (elem_num_ == -1) {
        elem_num_ = data.size();
    }
    VERNON_EXPECT(data.size() == elem_num_, "Attr data size not equal to elem num");
    for (int i = 0; i < elem_num_; ++i)
        attr_.emplace_back(data(i));
}

Eigen::Map<Eigen::VectorXf> VertexAttrBuffer::operator[](size_t index) {
    return Eigen::Map<Eigen::VectorXf>(attr_.data() + index * elem_num_, elem_num_);
}

Eigen::Map<const Eigen::VectorXf> VertexAttrBuffer::at(size_t index) const {
    return Eigen::Map<const Eigen::VectorXf>(attr_.data() + index * elem_num_, elem_num_);
}

void VertexAttrBuffer::erase(size_t index) {
    if (!size())
        return;
    if (index != size() - 1) {
        size_t last_idx = size() - 1;
        for (int i = 0; i < elem_num_; ++i) {
            std::swap(attr_[index * elem_num_ + i], attr_[last_idx * elem_num_ + i]);
        }
    }
    attr_.resize(attr_.size() - elem_num_);
}

void VertexAttrBuffer::swap(size_t a, size_t b) {
    if (a != b) {
        for (int i = 0; i < elem_num_; ++i) {
            std::swap(attr_[a * elem_num_ + i], attr_[b * elem_num_ + i]);
        }
    }
}

void VertexAttrBuffer::pop_back(size_t num) {
    if (num > 0) {
        attr_.resize(attr_.size() - num * elem_num_);
    }
}

const std::vector<float> &VertexAttrBuffer::attr() const { return attr_; }

int VertexAttrBuffer::elemNum() const { return elem_num_; }

size_t VertexAttrBuffer::size() const { return attr_.size() / elem_num_; }

void VertexAttrBuffer::clear() { attr_.clear(); }

bool PrimitiveAttrBuffer::hasAttr(const VertexAttrTag &tag) const { return attr_buffer_.count(tag); }

size_t PrimitiveAttrBuffer::size() const {
    size_t buffer_len = 0;
    int i = 0;
    for (auto &attr_buffer : attr_buffer_) {
        if (i > 0) {
            VERNON_EXPECT(buffer_len == attr_buffer.second.size(), "Each Attr should have same length");
        }
        buffer_len = attr_buffer.second.size();
        ++i;
    }
    return buffer_len;
}

void PrimitiveAttrBuffer::clear() {
    attr_buffer_.clear();
    index_buffer_.clear();
}

// SurfaceMeshFaceBuffer implement
Eigen::Vector3f SurfaceMeshAttrBuffer::vertex(VertexId vid, BufferId bid) const {
    if (attr_offset_.at(bid).count(vid)) {
        VertexAttrTag tag{VertexAttrTag::Position};
        for (auto &tri_attr : attr_offset_.at(bid).at(vid)) {
            for (auto &tri_offset : tri_attr.second) {
                return attr_buffer_.at(tag).at(tri_offset.second);
            }
        }
    }
    return Eigen::Vector3f::Constant(std::numeric_limits<float>::quiet_NaN());
}

void SurfaceMeshAttrBuffer::addVertex(VertexId vid, const Eigen::Vector3f &position, BufferId bid) {
    if (attr_offset_[bid].count(vid)) {
        VertexAttrTag tag{VertexAttrTag::Position};
        for (auto &tri_attr : attr_offset_[bid][vid]) {
            for (auto &tri_offset : tri_attr.second) {
                attr_buffer_[tag][tri_offset.second] = position;
            }
        }
    }
}

void SurfaceMeshAttrBuffer::removeVertex(VertexId vid, BufferId bid) {
    if (attr_offset_[bid].count(vid)) {
        for (auto &tri_attr : attr_offset_[bid][vid]) {
            for (auto &tri_offset : tri_attr.second) {
                for (auto &attr : attr_buffer_) {
                    attr.second.erase(tri_offset.second);
                }
            }
        }
    }
}

void SurfaceMeshAttrBuffer::addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                                    BufferId bid) {
    FaceId fid = face.fid;
    for (const auto &tri : face.triangles) {
        bool new_face = true;
        TriangleKey tri_key = tri.triangleKey();
        std::array<VertexId, 3> vids{tri.a, tri.b, tri.c};
        for (auto &vid : vids) {
            if (attr_offset_[bid][vid][fid].count(tri_key)) {
                size_t offset = attr_offset_[bid][vid][fid][tri_key];
                for (auto &attr : attrs.at(vid)) {
                    attr_buffer_[attr.first][offset] = attr.second;
                }
                new_face = false;
            } else {
                size_t offset = 0;
                if (attr_buffer_.size()) {
                    offset = attr_buffer_.begin()->second.size();
                }
                attr_offset_[bid][vid][fid][tri_key] = offset;
                offset_info_[offset] = OffsetTriangleInfo{bid, fid, tri_key, vid};

                for (auto &attr : attrs.at(vid)) {
                    if (!attr_buffer_.count(attr.first)) {
                        attr_buffer_[attr.first] = VertexAttrBuffer(attr.first.elemNum());
                    }
                    attr_buffer_[attr.first].append(attr.second);
                }
            }
        }
        if (new_face) {
            int a_offset = attr_offset_[bid][tri.a][fid][tri_key];
            int b_offset = attr_offset_[bid][tri.b][fid][tri_key];
            int c_offset = attr_offset_[bid][tri.c][fid][tri_key];
            index_buffer_.emplace_back(a_offset);
            index_buffer_.emplace_back(b_offset);
            index_buffer_.emplace_back(c_offset);
        }
    }
}

void SurfaceMeshAttrBuffer::removeFace(const IndexFace &face, BufferId bid) {
    for (const auto &tri : face.triangles) {
        TriangleKey tri_key = tri.triangleKey();
        int size = attr_buffer_.begin()->second.size();
        OffsetTriangleInfo last_a = offset_info_[size - 3];
        OffsetTriangleInfo last_b = offset_info_[size - 2];
        OffsetTriangleInfo last_c = offset_info_[size - 1];
        int offset_a = attr_offset_[bid][tri.a][face.fid][tri_key];
        int offset_b = attr_offset_[bid][tri.b][face.fid][tri_key];
        int offset_c = attr_offset_[bid][tri.c][face.fid][tri_key];

        for (auto &attr : attr_buffer_) {
            if (offset_a < size - 3) {
                // {0,1,2},{3,4,5}
                assert(offset_a <= size - 6);
                // swap triangle data
                attr.second.swap(offset_a, size - 3);
                attr.second.swap(offset_b, size - 2);
                attr.second.swap(offset_c, size - 1);
            }
            attr.second.pop_back(3);
        }

        offset_info_.erase(size - 3);
        offset_info_.erase(size - 2);
        offset_info_.erase(size - 1);

        if (offset_a < size - 3) {
            offset_info_[offset_a] = last_a;
            offset_info_[offset_b] = last_b;
            offset_info_[offset_c] = last_c;
        }

        attr_offset_[bid][tri.a][face.fid].erase(tri_key);
        attr_offset_[bid][tri.b][face.fid].erase(tri_key);
        attr_offset_[bid][tri.c][face.fid].erase(tri_key);

        index_buffer_.pop_back();
        index_buffer_.pop_back();
        index_buffer_.pop_back();
    }
}

VertexAttr SurfaceMeshAttrBuffer::faceVertexAttr(FaceId fid, VertexId vid, BufferId bid) const {
    VertexAttr attr;
    size_t offset = attr_offset_.at(bid).at(vid).at(fid).begin()->second;
    for (auto &tri_attr : attr_buffer_) {
        attr.setAttr(tri_attr.first, tri_attr.second.at(offset));
    }
    return attr;
}

Eigen::VectorXf SurfaceMeshAttrBuffer::faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                                      BufferId bid) const {
    size_t offset = attr_offset_.at(bid).at(vid).at(fid).begin()->second;
    return attr_buffer_.at(tag).at(offset);
}

void SurfaceMeshAttrBuffer::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                                 const Eigen::VectorXf &data, BufferId bid) {
    auto buffer_len = size();
    if (!attr_buffer_.count(tag)) {
        attr_buffer_[tag] = VertexAttrBuffer(tag.elemNum());
        for (int i = 0; i < buffer_len; ++i) {
            Eigen::VectorXf dummy_data =
                Eigen::VectorXf::Constant(tag.elemNum(), std::numeric_limits<float>::quiet_NaN());
            attr_buffer_[tag].append(dummy_data);
        }
    }
    // update all triangles in face
    for (auto &tri_offset : attr_offset_[bid][vid][fid]) {
        attr_buffer_[tag][tri_offset.second] = data;
    }
}

std::unordered_set<FaceId> SurfaceMeshAttrBuffer::adjacentFaceIndice(VertexId vid, BufferId bid) const {
    std::unordered_set<FaceId> face_indice;
    for (auto &foffset : attr_offset_.at(bid).at(vid)) {
        face_indice.insert(foffset.first);
    }
    return face_indice;
}

void SurfaceMeshAttrBuffer::clear(BufferId id) {
    /// TODO: clear specific buffer
    attr_offset_.clear();
}

void SurfaceMeshAttrBuffer::clear() {
    PrimitiveAttrBuffer::clear();
    attr_offset_.clear();
    offset_info_.clear();
}

// surface mesh manager implement
void SurfaceMeshManager::addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) {
    // if already add face, update vertex here
    mesh_data_buffer_.addVertex(vid, position);
}

void SurfaceMeshManager::removeVertex(SurfaceMesh *mesh, VertexId vid) {
    // if already add face, remove vertex here
    mesh_data_buffer_.removeVertex(vid);
}

void SurfaceMeshManager::addFace(SurfaceMesh *mesh, const IndexFace &face,
                                 const std::unordered_map<VertexId, VertexAttr> &attrs, const std::string &group_name) {
    mesh_data_buffer_.addFace(face, attrs);
}

void SurfaceMeshManager::removeFace(SurfaceMesh *mesh, const IndexFace &face) { mesh_data_buffer_.removeFace(face); }

void SurfaceMeshManager::substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) {
    // nothing need to do
}

Eigen::Vector3f SurfaceMeshManager::vertex(const SurfaceMesh *mesh, VertexId vid) const {
    return mesh_data_buffer_.vertex(vid);
}

std::unordered_map<VertexId, VertexAttr> SurfaceMeshManager::faceVertexAttr(const SurfaceMesh *mesh, FaceId fid) const {
    std::unordered_map<VertexId, VertexAttr> attrs;
    const auto &index_face = mesh->indexFace(fid);
    for (const auto &vid : index_face.vertexIndice()) {
        attrs[vid] = faceVertexAttr(mesh, index_face.fid, vid);
    }
    return attrs;
}

VertexAttr SurfaceMeshManager::faceVertexAttr(const SurfaceMesh *mesh, FaceId fid, VertexId vid) const {
    return mesh_data_buffer_.faceVertexAttr(fid, vid);
}

Eigen::VectorXf SurfaceMeshManager::faceVertexAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid,
                                                   VertexId vid) const {
    return mesh_data_buffer_.faceVertexAttr(tag, fid, vid);
}

void SurfaceMeshManager::updateFaceVertexAttr(SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                              const Eigen::VectorXf &data) {
    mesh_data_buffer_.updateFaceVertexAttr(tag, fid, vid, data);
}

void SurfaceMeshManager::updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid,
                                              const std::unordered_map<VertexId, VertexAttr> &attrs) {
    for (const auto &[vid, attr] : attrs) {
        for (const auto &at : attr) {
            updateFaceVertexAttr(mesh, at.first, fid, vid, at.second);
        }
    }
}

// std::unordered_set<FaceId> SurfaceMeshManager::adjacentFaceIndice(const SurfaceMesh *mesh, VertexId vid) const {
//     std::unordered_set<FaceId> fids;
//     for (auto &[name, group] : mesh->meshGroups()) {
//         if (group_buffer_map_.count(name)) {
//             BufferId bid = group_buffer_map_.at(name);
//             std::unordered_set<FaceId> adj = mesh_data_buffer_.adjacentFaceIndice(vid, bid);
//             fids.insert(adj.begin(), adj.end());
//         }
//     }
//     return fids;
// }

bool SurfaceMeshManager::hasAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag) const {
    return mesh_data_buffer_.hasAttr(tag);
}

void SurfaceMeshManager::clear(SurfaceMesh *mesh) { mesh_data_buffer_.clear(); }

void SurfaceMeshProxy::updateFaceVertexAttr(FaceId fid, const std::unordered_map<VertexId, VertexAttr> &attrs) {
    auto gname = getGroupName(fid);
    data_manager_[gname]->updateFaceVertexAttr(mesh_, fid, attrs);
}

void SurfaceMeshProxy::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                            const Eigen::VectorXf &data) {
    auto gname = getGroupName(fid);
    data_manager_[gname]->updateFaceVertexAttr(mesh_, tag, fid, vid, data);
}

SurfaceMeshProxy::SurfaceMeshProxy(SurfaceMesh *mesh) : mesh_(mesh) {}

SurfaceMeshProxy::SurfaceMeshProxy(const SurfaceMeshProxy &proxy) { *this = proxy; }

SurfaceMeshProxy::SurfaceMeshProxy(SurfaceMeshProxy &&proxy) noexcept { *this = std::move(proxy); }

SurfaceMeshProxy &SurfaceMeshProxy::operator=(const SurfaceMeshProxy &proxy) {
    // clear first
    clear();
    // construct mesh
    for (const auto &vid : proxy.vertexIndice()) {
        addVertex(vid, proxy.vertex(vid));
    }

    for (const auto &fid : proxy.faceIndice()) {
        const auto &index_face = proxy.indexFace(fid);
        index_faces_[fid] = index_face;
        std::string gname;
        for (const auto &[name, group] : proxy.meshGroups()) {
            if (group.face_index.count(fid)) {
                gname = name;
                break;
            }
        }
        addFace(fid);
        addFace(index_face, proxy.faceVertexAttr(fid), gname);
    }
    return *this;
}

SurfaceMeshProxy &SurfaceMeshProxy::operator=(SurfaceMeshProxy &&proxy) noexcept {
    positions_ = std::move(proxy.positions_);
    vertex_id_manager_ = std::move(proxy.vertex_id_manager_);
    face_id_manager_ = std::move(proxy.face_id_manager_);
    index_faces_ = std::move(proxy.index_faces_);
    mesh_groups_ = std::move(proxy.mesh_groups_);
    data_manager_ = std::move(proxy.data_manager_);
    for (auto &[name, manager] : data_manager_) {
        manager->substitute(proxy.mesh_, mesh_);
    }
    return *this;
}

Eigen::Vector3f SurfaceMeshProxy::vertex(VertexId vid) const { return positions_.at(vid); }

const std::unordered_set<VertexId> &SurfaceMeshProxy::vertexIndice() const { return vertex_id_manager_.usedIds(); }

const std::unordered_set<FaceId> &SurfaceMeshProxy::faceIndice() const { return face_id_manager_.usedIds(); }

VertexId SurfaceMeshProxy::addVertex(const Eigen::Vector3f &position) {
    VertexId vid = vertex_id_manager_.allocateID();
    addVertex(vid, position);
    return vid;
}

void SurfaceMeshProxy::addVertex(VertexId vid, const Eigen::Vector3f &position) {
    vertex_id_manager_.allocateID(vid);
    positions_[vid] = position;
    for (auto &group : mesh_groups_) {
        if (group.second.vertex_index.count(vid)) {
            data_manager_[group.first]->addVertex(mesh_, vid, position);
        }
    }
}

void SurfaceMeshProxy::updateNormalFromTransform(const Eigen::Matrix4f &trs) {
    Eigen::Matrix3f normal_transform = trs.block<3, 3>(0, 0).inverse().transpose();
    for (auto &fid : faceIndice()) {
        auto &face = index_faces_[fid];
        for (auto &tri : face.triangles) {
            /// FIXME: transform may also affect triangle area
            tri.normal = (normal_transform * tri.normal).normalized();
        }
        auto gname = getGroupName(fid);
        auto attrs = data_manager_.at(gname)->faceVertexAttr(mesh_, fid);
        auto smooth_normal_tag = VertexAttrTag{VertexAttrTag::Normal};
        auto flatten_normal_tag = VertexAttrTag{VertexAttrTag::Normal, 1};
        for (auto &attr : attrs) {
            VertexId vid = attr.first;
            Eigen::Vector3f smooth_normal = (normal_transform * attrs[vid].getAttr(smooth_normal_tag)).normalized();
            attrs[vid].setAttr(smooth_normal_tag, smooth_normal);
            Eigen::Vector3f flatten_normal = (normal_transform * attrs[vid].getAttr(flatten_normal_tag)).normalized();
            attrs[vid].setAttr(flatten_normal_tag, flatten_normal);
        }
        data_manager_[gname]->updateFaceVertexAttr(mesh_, fid, attrs);
    }
}

void SurfaceMeshProxy::removeVertex(VertexId vid) {
    vertex_id_manager_.deallocateID(vid);
    for (auto &group : mesh_groups_) {
        if (group.second.vertex_index.count(vid)) {
            data_manager_[group.first]->removeVertex(mesh_, vid);
            group.second.vertex_index.erase(vid);
        }
    }
}

FaceId SurfaceMeshProxy::addFace() { return face_id_manager_.allocateID(); }

void SurfaceMeshProxy::addFace(FaceId fid) { face_id_manager_.allocateID(fid); }

const std::unordered_map<FaceId, IndexFace> &SurfaceMeshProxy::indexFaces() const { return index_faces_; }

IndexFace &SurfaceMeshProxy::indexFace(FaceId fid) { return index_faces_[fid]; }

const IndexFace &SurfaceMeshProxy::indexFace(FaceId fid) const { return index_faces_.at(fid); }

VertexAttr SurfaceMeshProxy::faceVertexAttr(FaceId fid, VertexId vid) const {
    auto gname = getGroupName(fid);
    return data_manager_.at(gname)->faceVertexAttr(mesh_, fid, vid);
}

std::unordered_map<VertexId, VertexAttr> SurfaceMeshProxy::faceVertexAttr(FaceId fid) const {
    auto gname = getGroupName(fid);
    return data_manager_.at(gname)->faceVertexAttr(mesh_, fid);
}

void SurfaceMeshProxy::addFace(const IndexFace &index_face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                               const std::string &group_name) {
    if (!data_manager_.count(group_name)) {
        data_manager_[group_name] = std::make_shared<SurfaceMeshManager>();
    }
    mesh_groups_[group_name].face_index.insert(index_face.fid);
    for (const auto &vid : index_face.vertexIndice()) {
        mesh_groups_[group_name].vertex_index.insert(vid);
    }
    std::unordered_map<VertexId, VertexAttr> required_attrs = attrs;
    auto pos_tag = VertexAttrTag{VertexAttrTag::Position};
    auto smooth_normal_tag = VertexAttrTag{VertexAttrTag::Normal};
    auto flatten_normal_tag = VertexAttrTag{VertexAttrTag::Normal, 1};
    auto color_tag = VertexAttrTag{VertexAttrTag::Color};
    auto uv2_tag = VertexAttrTag{VertexAttrTag::UV2};
    auto face_nromal = index_face.normal();
    for (const auto &vid : index_face.vertexIndice()) {
        if (!required_attrs.count(vid)) {
            required_attrs.insert(std::pair<VertexId, VertexAttr>{vid, VertexAttr()});
        }
        VertexAttr &attr = required_attrs[vid];
        if (!attr.hasAttr(pos_tag)) {
            attr.setAttr(pos_tag, vertex(vid));
        }
        if (!attr.hasAttr(smooth_normal_tag)) {
            // when add face, smooth normal also use flatten one
            attr.setAttr(smooth_normal_tag, face_nromal);
        }
        if (!attr.hasAttr(flatten_normal_tag)) {
            attr.setAttr(flatten_normal_tag, face_nromal);
        }
        if (!attr.hasAttr(color_tag)) {
            // default color
            Eigen::Vector4f default_color(0.6, 0.6, 0.6, 1.0);
            attr.setAttr(color_tag, default_color);
        }
        if (!attr.hasAttr(uv2_tag)) {
            // use (0,0) as default
            attr.setAttr(uv2_tag, Eigen::Vector2f::Zero());
        }
    }
    data_manager_[group_name]->addFace(mesh_, index_face, required_attrs, group_name);
}

void SurfaceMeshProxy::removeFace(FaceId fid) {
    face_id_manager_.deallocateID(fid);
    auto gname = getGroupName(fid);
    data_manager_[gname]->removeFace(mesh_, index_faces_[fid]);
    index_faces_.erase(fid);
    for (auto &[name, group] : mesh_groups_) {
        group.face_index.erase(fid);
    }
}

std::unordered_map<std::string, MeshGroup> &SurfaceMeshProxy::meshGroups() { return mesh_groups_; }

const std::unordered_map<std::string, MeshGroup> &SurfaceMeshProxy::meshGroups() const { return mesh_groups_; }

const geometry::SurfaceMeshAttrBuffer &SurfaceMeshProxy::attributeBuffer(const std::string &group_name) const {
    return data_manager_.at(group_name)->attributeBuffer();
}

std::string SurfaceMeshProxy::getGroupName(FaceId fid) const {
    for (auto &[name, group] : mesh_groups_) {
        if (group.face_index.count(fid)) {
            return name;
        }
    }
    return "";
}

void SurfaceMeshProxy::clear() {
    vertex_id_manager_.clear();
    face_id_manager_.clear();
    data_manager_.clear();
    index_faces_.clear();
    mesh_groups_.clear();
}

} // namespace vernon::geometry
