#include "mesh_manager.h"
#include "surface_mesh.h"

namespace vernon::geometry {

VertexAttrTag::VertexAttrTag(Kind kind, u32 slot_id) : kind_(kind), slot_id_(slot_id) {}

VertexAttrTag::VertexAttrTag(std::string attr_key, DataType dtype, u8 shape0, u8 shape1, u32 slot_id)
    : kind_(getCustomzedKind(dtype, shape0, shape1)), slot_id_(slot_id), attr_key_(std::move(attr_key)) {}

bool VertexAttrTag::operator==(const VertexAttrTag &tag) const {
    bool cond = (kind_ == tag.kind_) && (slot_id_ == tag.slot_id_);
    if (cond) {
        // customzed type
        if (attr_key_.has_value()) {
            return attr_key_.value() == tag.attr_key_.value();
        }
        return true;
    }
    return false;
}

DataType VertexAttrTag::getDataType() const { return static_cast<DataType>((kind_ >> 8) & 0x000000ff); }

u32 VertexAttrTag::elemNum() const { return getShape0() * getShape1(); }

std::pair<u32, u32> VertexAttrTag::getShape() const { return {getShape0(), getShape1()}; }

u32 VertexAttrTag::kind() const { return kind_; }

u32 VertexAttrTag::slotId() const { return slot_id_; }

const Option<std::string> &VertexAttrTag::attrKey() const { return attr_key_; }

u32 VertexAttrTag::getShape0() const { return kind_ >> 24; }

u32 VertexAttrTag::getShape1() const { return (kind_ >> 16) & 0x000000ff; }

u32 VertexAttrTag::getCustomzedKind(DataType dtype, u8 shape0, u8 shape1) const {
    return static_cast<u32>(shape0) << 24 | static_cast<u32>(shape1) << 16 | static_cast<u32>(dtype) << 8 | 10;
}

std::string IndexTriangle::triangleKey() const {
    std::string key;
    for (auto val : utils::canonPermutation({a, b, c})) {
        key += std::to_string(val) + "_";
    }
    return key;
}

void VertexAttr::setAttr(const VertexAttrTag &tag, const void *data) {
    u32 elem_num = tag.elemNum();
    usize elem_bytes = getBytes(tag.getDataType());
    usize len = elem_num * elem_bytes;
    attrs_[tag].resize(elem_num * elem_bytes);
    std::memcpy(attrs_[tag].data(), data, len);
}

const void *VertexAttr::getAttrPtr(const VertexAttrTag &tag) const {
    const auto &raw_data = attrs_.at(tag);
    return raw_data.data();
}

void VertexAttr::removeAttr(const VertexAttrTag &tag) { attrs_.erase(tag); }

bool VertexAttr::hasAttr(const VertexAttrTag &tag) const { return attrs_.find(tag) != attrs_.end(); }

VertexAttr::Iterator VertexAttr::begin() { return attrs_.begin(); }

VertexAttr::Iterator VertexAttr::end() { return attrs_.end(); }

VertexAttr::ConstIterator VertexAttr::begin() const { return cbegin(); }

VertexAttr::ConstIterator VertexAttr::end() const { return cend(); }

VertexAttr::ConstIterator VertexAttr::cbegin() const { return attrs_.cbegin(); }

VertexAttr::ConstIterator VertexAttr::cend() const { return attrs_.cend(); }

// VertexAttrBuffer impl

void VertexAttrBuffer::append(const void *ptr) {
    // data_type_v<T> == tag_.getDataType()
    u32 elem_num = elemNum();
    u32 elem_bytes = getBytes(tag_.getDataType());
    usize len = elem_num * elem_bytes;
    usize old_size = raw_data_.size();
    raw_data_.resize(raw_data_.size() + len);
    std::memcpy(raw_data_.data() + old_size, ptr, len);
}

void VertexAttrBuffer::setAttr(usize index, const void *ptr) {
    u32 elem_num = elemNum();
    u32 elem_bytes = getBytes(tag_.getDataType());
    usize len = elem_num * elem_bytes;
    usize start = index * len;
    std::memcpy(raw_data_.data() + start, ptr, len);
}

const void *VertexAttrBuffer::getAttrPtr(usize index) const {
    u32 elem_num = elemNum();
    usize len = elem_num * getBytes(tag_.getDataType());
    usize start = index * len;
    return (raw_data_.data() + start);
}

/// \brief erase data and swap with tail element
void VertexAttrBuffer::erase(usize index) {
    usize cur_size = size();
    if (index >= cur_size) {
        return;
    }
    u32 elem_num = elemNum();
    u32 elem_bytes = getBytes(tag_.getDataType());
    usize len = elem_num * elem_bytes;
    if (index != cur_size - 1) {
        usize last_idx = cur_size - 1;
        swap(index, last_idx);
    }
    raw_data_.resize(raw_data_.size() - len);
}

void VertexAttrBuffer::swap(usize a, usize b) {
    usize cur_size = size();
    if (a >= cur_size || b >= cur_size || a == b) {
        return;
    }
    u32 elem_num = elemNum();
    u32 elem_bytes = getBytes(tag_.getDataType());
    usize len = elem_num * elem_bytes;
    for (u32 i = 0; i < len; ++i) {
        std::swap(raw_data_[a * len + i], raw_data_[b * len + i]);
    }
}

void VertexAttrBuffer::pop_back(usize num) {
    usize pop_bytes = num * elemNum() * getBytes(tag_.getDataType());
    if (raw_data_.size() > pop_bytes) {
        raw_data_.resize(raw_data_.size() - pop_bytes);
    } else {
        raw_data_.clear();
    }
}
const u8 *VertexAttrBuffer::data() const { return raw_data_.data(); }

u32 VertexAttrBuffer::elemNum() const { return tag_.elemNum(); }

usize VertexAttrBuffer::size() const { return raw_data_.size() / (elemNum() * getBytes(tag_.getDataType())); }

void VertexAttrBuffer::clear() { raw_data_.clear(); }

bool PrimitiveAttrBuffer::hasAttr(const VertexAttrTag &tag) const { return attr_buffer_.count(tag); }

usize PrimitiveAttrBuffer::size() const {
    usize buffer_len = 0;
    i32 i = 0;
    for (const auto &attr_buffer : attr_buffer_) {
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
Eigen::Vector3f SurfaceMeshAttrBuffer::vertex(VertexId vid) const {
    if (attr_offset_.count(vid)) {
        VertexAttrTag tag{VertexAttrTag::Position};
        for (auto &tri_attr : attr_offset_.at(vid)) {
            for (auto &tri_offset : tri_attr.second) {
                return attr_buffer_.at(tag).getAttr<f32>(tri_offset.second);
            }
        }
    }
    return Eigen::Vector3f::Constant(std::numeric_limits<float>::quiet_NaN());
}

void SurfaceMeshAttrBuffer::addVertex(VertexId vid, const Eigen::Vector3f &position) {
    if (attr_offset_.count(vid)) {
        VertexAttrTag tag{VertexAttrTag::Position};
        for (auto &tri_attr : attr_offset_[vid]) {
            for (auto &tri_offset : tri_attr.second) {
                attr_buffer_[tag].setAttr<f32>(tri_offset.second, position);
            }
        }
    }
}

void SurfaceMeshAttrBuffer::removeVertex(VertexId vid) {
    if (attr_offset_.count(vid)) {
        for (auto &tri_attr : attr_offset_[vid]) {
            for (auto &tri_offset : tri_attr.second) {
                for (auto &attr : attr_buffer_) {
                    attr.second.erase(tri_offset.second);
                }
            }
        }
    }
}

void SurfaceMeshAttrBuffer::addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs) {
    FaceId fid = face.fid;
    for (const auto &tri : face.triangles) {
        bool new_face = true;
        TriangleKey tri_key = tri.triangleKey();
        std::array<VertexId, 3> vids{tri.a, tri.b, tri.c};
        for (auto &vid : vids) {
            if (attr_offset_[vid][fid].count(tri_key)) {
                size_t offset = attr_offset_[vid][fid][tri_key];
                for (auto &attr : attrs.at(vid)) {
                    attr_buffer_[attr.first].setAttr(offset, attr.second.data());
                }
                new_face = false;
            } else {
                size_t offset = 0;
                if (attr_buffer_.size()) {
                    offset = attr_buffer_.begin()->second.size();
                }
                attr_offset_[vid][fid][tri_key] = offset;
                offset_info_[offset] = OffsetTriangleInfo{fid, tri_key, vid};

                for (auto &attr : attrs.at(vid)) {
                    if (!attr_buffer_.count(attr.first)) {
                        attr_buffer_[attr.first] = VertexAttrBuffer(attr.first);
                    }
                    attr_buffer_[attr.first].append(attr.second.data());
                }
            }
        }
        if (new_face) {
            usize a_offset = attr_offset_[tri.a][fid][tri_key];
            usize b_offset = attr_offset_[tri.b][fid][tri_key];
            usize c_offset = attr_offset_[tri.c][fid][tri_key];
            index_buffer_.emplace_back(a_offset);
            index_buffer_.emplace_back(b_offset);
            index_buffer_.emplace_back(c_offset);
        }
    }
}

void SurfaceMeshAttrBuffer::removeFace(const IndexFace &face) {
    for (const auto &tri : face.triangles) {
        TriangleKey tri_key = tri.triangleKey();
        usize size = attr_buffer_.begin()->second.size();
        OffsetTriangleInfo last_a = offset_info_[size - 3];
        OffsetTriangleInfo last_b = offset_info_[size - 2];
        OffsetTriangleInfo last_c = offset_info_[size - 1];
        usize offset_a = attr_offset_[tri.a][face.fid][tri_key];
        usize offset_b = attr_offset_[tri.b][face.fid][tri_key];
        usize offset_c = attr_offset_[tri.c][face.fid][tri_key];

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

        attr_offset_[tri.a][face.fid].erase(tri_key);
        attr_offset_[tri.b][face.fid].erase(tri_key);
        attr_offset_[tri.c][face.fid].erase(tri_key);

        index_buffer_.pop_back();
        index_buffer_.pop_back();
        index_buffer_.pop_back();
    }
}

VertexAttr SurfaceMeshAttrBuffer::faceVertexAttr(FaceId fid, VertexId vid) const {
    VertexAttr attr;
    size_t offset = attr_offset_.at(vid).at(fid).begin()->second;
    for (const auto &tri_attr : attr_buffer_) {
        attr.setAttr(tri_attr.first, tri_attr.second.getAttrPtr(offset));
    }
    return attr;
}

void SurfaceMeshAttrBuffer::updateFaceVertexAttr(FaceId fid, VertexId vid, const VertexAttr &attr) {
    auto buffer_len = size();
    for (const auto &[tag, vattr] : attr) {
        if (!attr_buffer_.count(tag)) {
            attr_buffer_[tag] = VertexAttrBuffer(tag);
            for (int i = 0; i < buffer_len; ++i) {
                Eigen::VectorXf dummy_data =
                    Eigen::VectorXf::Constant(tag.elemNum(), std::numeric_limits<float>::quiet_NaN());
                attr_buffer_[tag].append(dummy_data.data());
            }
        }
        // update all triangles in face
        for (auto &tri_offset : attr_offset_[vid][fid]) {
            attr_buffer_[tag].setAttr(tri_offset.second, attr.getAttrPtr(tag));
            // attr_buffer_[tag][tri_offset.second] = data;
        }
    }
}

std::unordered_set<FaceId> SurfaceMeshAttrBuffer::adjacentFaceIndice(VertexId vid) const {
    std::unordered_set<FaceId> face_indice;
    for (const auto &foffset : attr_offset_.at(vid)) {
        face_indice.insert(foffset.first);
    }
    return face_indice;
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

void SurfaceMeshManager::updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid, VertexId vid, const VertexAttr &attr) {
    mesh_data_buffer_.updateFaceVertexAttr(fid, vid, attr);
}

void SurfaceMeshManager::updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid,
                                              const std::unordered_map<VertexId, VertexAttr> &attrs) {
    for (const auto &[vid, attr] : attrs) {
        updateFaceVertexAttr(mesh, fid, vid, attr);
        // for (const auto &at : attr) {
        //     updateFaceVertexAttr(mesh, at.first, fid, vid, at.second);
        // }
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

void SurfaceMeshProxy::updateFaceVertexAttr(FaceId fid, VertexId vid, const VertexAttr &attr) {
    auto gname = getGroupName(fid);
    data_manager_[gname]->updateFaceVertexAttr(mesh_, fid, vid, attr);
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
            Eigen::Vector3f smooth_normal =
                (normal_transform * attrs[vid].getAttr<f32>(smooth_normal_tag)).normalized();
            attrs[vid].setAttr<f32>(smooth_normal_tag, smooth_normal);
            Eigen::Vector3f flatten_normal =
                (normal_transform * attrs[vid].getAttr<f32>(flatten_normal_tag)).normalized();
            attrs[vid].setAttr<f32>(flatten_normal_tag, flatten_normal);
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

    auto pos_tag = VertexAttrTag{VertexAttrTag::Position};
    auto smooth_normal_tag = VertexAttrTag{VertexAttrTag::Normal};
    auto flatten_normal_tag = VertexAttrTag{VertexAttrTag::Normal, 1};
    auto color_tag = VertexAttrTag{VertexAttrTag::Color};
    auto uv2_tag = VertexAttrTag{VertexAttrTag::UV2};
    auto face_normal = index_face.normal();

    std::unordered_map<VertexId, VertexAttr> required_attrs;
    for (const auto &vid : index_face.vertexIndice()) {
        if (!attrs.count(vid)) {
            required_attrs.insert(std::pair<VertexId, VertexAttr>{vid, VertexAttr()});
        } else {
            required_attrs[vid] = attrs.at(vid);
        }
        VertexAttr &attr = required_attrs[vid];
        if (!attr.hasAttr(pos_tag)) {
            attr.setAttr<f32>(pos_tag, vertex(vid));
        }
        if (!attr.hasAttr(smooth_normal_tag)) {
            // when add face, smooth normal also use flatten one
            attr.setAttr<f32>(smooth_normal_tag, face_normal);
        }
        if (!attr.hasAttr(flatten_normal_tag)) {
            attr.setAttr<f32>(flatten_normal_tag, face_normal);
        }
        if (!attr.hasAttr(color_tag)) {
            // default color
            Eigen::Vector4f default_color(0.6, 0.6, 0.6, 1.0);
            attr.setAttr<f32>(color_tag, default_color);
        }
        if (!attr.hasAttr(uv2_tag)) {
            // use (0,0) as default
            attr.setAttr<f32>(uv2_tag, Eigen::Vector2f::Zero());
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
    for (const auto &[name, group] : mesh_groups_) {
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
