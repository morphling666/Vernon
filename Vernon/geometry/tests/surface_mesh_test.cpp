#include "geometry/surface_mesh/surface_mesh.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::geometry;

// class SurfaceMeshTest : public vernon::AppTestEnvironment {};
class SurfaceMeshTest : public testing::Test {};

void meshCheck(const SurfaceMesh &mesh, const std::vector<Eigen::Vector3f> &vertices, bool cooked = false) {
    const auto *desc = mesh.getDescriptor();
    if (!cooked) {
        EXPECT_EQ(desc->vertexNum(), 8);
        EXPECT_EQ(desc->edgeNum(), 12);
        EXPECT_EQ(desc->faceNum(), 6);
    } else {
        EXPECT_EQ(desc, nullptr);
    }

    EXPECT_EQ(mesh.center(), Eigen::Vector3f(0, 0, 0));

    for (int i = 0; i < vertices.size(); ++i) {
        EXPECT_EQ(mesh.vertex(i), vertices[i]);
    }
    // check attr
    VertexAttrTag position_tag{VertexAttrTag::Position};
    // check flatten normal
    VertexAttrTag normal_tag{VertexAttrTag::Normal, 1};
    for (const auto &fid : mesh.faceIndice()) {
        auto const &index_face = mesh.indexFace(fid);
        for (const auto &vid : index_face.vertexIndice()) {
            VertexAttr attr = mesh.faceVertexAttr(fid, vid);
            const auto &normal = attr.getAttr<f32>(normal_tag);
            const auto &position = attr.getAttr<f32>(position_tag);
            EXPECT_EQ(normal, index_face.normal());
            EXPECT_EQ(position, vertices[vid]);
        }
    }
}

TEST_F(SurfaceMeshTest, BuildMesh) {
    // SurfaceMesh mesh;
    NonDeformableMesh mesh;
    auto *desc = mesh.getDescriptor();

    std::vector<Eigen::Vector3f> vertices{
        // bottom face vertex
        Eigen::Vector3f(-1, -1, -1),
        Eigen::Vector3f(1, -1, -1),
        Eigen::Vector3f(1, -1, 1),
        Eigen::Vector3f(-1, -1, 1),
        // top face vertex
        Eigen::Vector3f(-1, 1, -1),
        Eigen::Vector3f(-1, 1, 1),
        Eigen::Vector3f(1, 1, 1),
        Eigen::Vector3f(1, 1, -1),
    };
    // add vertex
    for (int i = 0; i < vertices.size(); ++i) {
        desc->addVertex(i, vertices[i]);
    }

    // bottom face
    desc->addFace({0, 1, 2, 3});
    // top face
    desc->addFace({4, 5, 6, 7});
    // left face
    desc->addFace({0, 3, 5, 4});
    // right face
    desc->addFace({2, 1, 7, 6});
    // front face
    desc->addFace({3, 2, 6, 5});
    // back face
    desc->addFace({1, 0, 4, 7});
    // commit descriptor
    mesh.commitDescriptor();
    // base mesh check
    meshCheck(mesh, vertices);
    // test mesh copy
    NonDeformableMesh copy_mesh = mesh;
    meshCheck(copy_mesh, vertices);

    // test mesh move
    NonDeformableMesh move_mesh = std::move(copy_mesh);
    meshCheck(move_mesh, vertices);

    mesh.build();
    // test mesh copy after mesh cooked
    NonDeformableMesh copy_cooked_mesh = mesh;
    meshCheck(copy_cooked_mesh, vertices, true);

    // test mesh move
    NonDeformableMesh move_cooked_mesh = std::move(copy_cooked_mesh);
    meshCheck(move_cooked_mesh, vertices, true);
}

class VertexAttrNew {
public:
    using Iterator = std::unordered_map<VertexAttrTag, std::vector<vernon::u8>>::iterator;
    using ConstIterator = std::unordered_map<VertexAttrTag, std::vector<vernon::u8>>::const_iterator;
    template <typename T> void setAttr(const VertexAttrTag &tag, const Eigen::MatrixX<T> &data) {
        vernon::u32 elem_num = tag.elemNum();
        if (data.size() == elem_num) {
            vernon::usize elem_bytes = vernon::getBytes(tag.getDataType());
            vernon::usize len = elem_num * elem_bytes;
            attrs_[tag].resize(elem_num * elem_bytes);
            std::memcpy(attrs_[tag].data(), data.data(), len);
        }
    }
    void removeAttr(const VertexAttrTag &tag) { attrs_.erase(tag); }

    bool hasAttr(const VertexAttrTag &tag) const { return attrs_.find(tag) != attrs_.end(); }

    template <typename T> Eigen::Map<const Eigen::MatrixX<T>> getAttr(const VertexAttrTag &tag) const {
        const auto &raw_data = attrs_.at(tag);
        vernon::usize elem_bytes = vernon::getBytes(tag.getDataType());
        vernon::u32 elem_num = tag.elemNum();
        vernon::usize len = elem_num * elem_bytes;
        auto shape = tag.getShape();
        return Eigen::Map<const Eigen::MatrixX<T>>(reinterpret_cast<const T *>(raw_data.data()), shape.first,
                                                   shape.second);
    }

    Iterator begin();
    Iterator end();
    ConstIterator begin() const;
    ConstIterator end() const;
    ConstIterator cbegin() const;
    ConstIterator cend() const;

private:
    std::unordered_map<VertexAttrTag, std::vector<vernon::u8>> attrs_;
};

class VertexAttrBufferNew {
public:
    VertexAttrBufferNew(VertexAttrTag tag) : tag_(std::move(tag)) {}
    template <typename T> void append(const Eigen::MatrixX<T> &data) {
        // vernon::data_type_v<T> == tag_.getDataType()
        if (data.size() == elemNum()) {
            append(data.data());
        }
    }
    /// \brief won't check if out-of-bound
    void append(const void *ptr) {
        // vernon::data_type_v<T> == tag_.getDataType()
        vernon::u32 elem_num = elemNum();
        vernon::u32 elem_bytes = vernon::getBytes(tag_.getDataType());
        vernon::usize len = elem_num * elem_bytes;
        vernon::usize old_size = raw_data_.size();
        raw_data_.resize(raw_data_.size() + len);
        std::memcpy(raw_data_.data() + old_size, ptr, len);
    }
    void setAttr(vernon::usize index, const void *ptr) {
        vernon::u32 elem_num = elemNum();
        vernon::u32 elem_bytes = vernon::getBytes(tag_.getDataType());
        vernon::usize len = elem_num * elem_bytes;
        vernon::usize start = index * len;
        std::memcpy(raw_data_.data() + start, ptr, len);
    }
    template <typename T> void setAttr(vernon::usize index, const Eigen::MatrixX<T> &data) {
        setAttr(index, data.data());
    }
    template <typename T> Eigen::Map<const Eigen::MatrixX<T>> getAttr(vernon::usize index) const {
        vernon::u32 elem_num = elemNum();
        vernon::usize len = elem_num * sizeof(T);
        vernon::usize start = index * len;
        auto shape = tag_.getShape();
        return Eigen::Map<const Eigen::MatrixX<T>>(reinterpret_cast<const T *>(raw_data_.data() + start), shape.first,
                                                   shape.second);
    }
    /// \brief erase data and swap with tail element
    // void erase(vernon::usize index) {
    //     vernon::usize cur_size = size();
    //     if (index >= cur_size) {
    //         return;
    //     }
    //     vernon::u32 elem_num = elemNum();
    //     vernon::u32 elem_bytes = vernon::getBytes(tag_.getDataType());
    //     vernon::usize len = elem_num * elem_bytes;
    //     if (index != cur_size - 1) {
    //         vernon::usize last_idx = cur_size - 1;
    //         for (vernon::u32 i = 0; i < len; ++i) {
    //             std::swap(raw_data_[index * len + i], raw_data_[last_idx * len + i]);
    //         }
    //     }
    //     raw_data_.resize(raw_data_.size() - len);
    // }
    void swap(vernon::usize a, vernon::usize b) {
        vernon::usize cur_size = size();
        if (a >= cur_size || b >= cur_size) {
            return;
        }
        vernon::u32 elem_num = elemNum();
        vernon::u32 elem_bytes = vernon::getBytes(tag_.getDataType());
        vernon::usize len = elem_num * elem_bytes;
        for (vernon::u32 i = 0; i < len; ++i) {
            std::swap(raw_data_[a * len + i], raw_data_[b * len + i]);
        }
    }
    void pop_back(vernon::usize num = 1) {
        vernon::usize pop_bytes = num * elemNum() * vernon::getBytes(tag_.getDataType());
        if (raw_data_.size() > pop_bytes) {
            raw_data_.resize(raw_data_.size() - pop_bytes);
        } else {
            raw_data_.clear();
        }
    }
    const vernon::u8 *data() const { return raw_data_.data(); }
    vernon::u32 elemNum() const { return tag_.elemNum(); }
    vernon::usize size() const { return raw_data_.size() / (elemNum() * vernon::getBytes(tag_.getDataType())); }
    void clear() { raw_data_.clear(); }

private:
    VertexAttrTag tag_;
    std::vector<vernon::u8> raw_data_;
};

TEST(VertexAttrBufferTest, ReadWrite) {
    VertexAttrBufferNew pos_buf(VertexAttrTag::Position);
    pos_buf.append<vernon::f32>(Eigen::Vector3f(1, 2, 3));
    pos_buf.append<vernon::f32>(Eigen::Vector3f(4, 5, 1));
    pos_buf.append<vernon::f32>(Eigen::Vector3f(7, 6, 9));
    EXPECT_EQ(pos_buf.getAttr<vernon::f32>(0), Eigen::Vector3f(1, 2, 3));
    EXPECT_EQ(pos_buf.getAttr<vernon::f32>(1), Eigen::Vector3f(4, 5, 1));
    EXPECT_EQ(pos_buf.getAttr<vernon::f32>(2), Eigen::Vector3f(7, 6, 9));
    EXPECT_EQ(pos_buf.size(), 3);
    EXPECT_EQ(pos_buf.elemNum(), 3);

    pos_buf.setAttr<vernon::f32>(0, Eigen::Vector3f(3, 4, 3));
    EXPECT_EQ(pos_buf.getAttr<vernon::f32>(0), Eigen::Vector3f(3, 4, 3));
    pos_buf.pop_back();
    EXPECT_EQ(pos_buf.size(), 2);

    VertexAttrBufferNew joint_buf(VertexAttrTag::JointIndex);
    joint_buf.append<vernon::i32>(Eigen::Vector4i(1, 2, 3, 4));
    joint_buf.append<vernon::i32>(Eigen::Vector4i(4, 5, 1, 5));
    joint_buf.append<vernon::i32>(Eigen::Vector4i(7, 6, 9, 7));

    EXPECT_EQ(joint_buf.getAttr<vernon::i32>(0), Eigen::Vector4i(1, 2, 3, 4));
    EXPECT_EQ(joint_buf.getAttr<vernon::i32>(1), Eigen::Vector4i(4, 5, 1, 5));
    EXPECT_EQ(joint_buf.getAttr<vernon::i32>(2), Eigen::Vector4i(7, 6, 9, 7));
    EXPECT_EQ(joint_buf.size(), 3);
    EXPECT_EQ(joint_buf.elemNum(), 4);
    joint_buf.swap(2, 1);
    EXPECT_EQ(joint_buf.getAttr<vernon::i32>(1), Eigen::Vector4i(7, 6, 9, 7));
    EXPECT_EQ(joint_buf.getAttr<vernon::i32>(2), Eigen::Vector4i(4, 5, 1, 5));

    joint_buf.clear();
    EXPECT_EQ(joint_buf.size(), 0);

    VertexAttrNew attrs;
    attrs.setAttr<vernon::f32>(VertexAttrTag(VertexAttrTag::Position), Eigen::Vector3f(1, 2, 3));
    attrs.setAttr<vernon::i32>(VertexAttrTag(VertexAttrTag::JointIndex), Eigen::Vector4i(4, 2, 1, 3));

    EXPECT_EQ(attrs.getAttr<vernon::f32>(VertexAttrTag(VertexAttrTag::Position)), Eigen::Vector3f(1, 2, 3));
    EXPECT_EQ(attrs.getAttr<vernon::i32>(VertexAttrTag(VertexAttrTag::JointIndex)), Eigen::Vector4i(4, 2, 1, 3));
}
