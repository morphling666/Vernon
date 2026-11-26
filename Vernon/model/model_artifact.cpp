#include "model/model_artifact.h"

#include "render/scene/geometry_table.h"
#include "render/scene/mesh_geometry.h"
#include "utils/serialization.h"

#include <type_traits>
#include <variant>

namespace vernon {
namespace {

namespace attributes = geometry::attributes;
using geometry::SurfaceMesh;

/// Bits of the columns a mesh keeps beyond its positions and polygons.
enum MeshColumn : u8 {
    normal_column = 1U << 0U,
    tangent_column = 1U << 1U,
    uv0_column = 1U << 2U,
    material_slot_column = 1U << 3U,
    slot_names_column = 1U << 4U,
    joints_column = 1U << 5U,
    color0_column = 1U << 6U,
};

/// Per-element vectors as the columns of one matrix, which serializes as one block rather than a vector of matrices
/// each led by its shape.
template <typename T, int N> using Columns = Eigen::Matrix<T, N, Eigen::Dynamic>;

template <typename T, int N> Columns<T, N> packed(const std::vector<Eigen::Matrix<T, N, 1>> &values) {
    Columns<T, N> matrix(N, static_cast<Eigen::Index>(values.size()));
    for (usize index = 0; index < values.size(); ++index) {
        matrix.col(static_cast<Eigen::Index>(index)) = values[index];
    }
    return matrix;
}

template <typename T, int N> std::vector<Eigen::Matrix<T, N, 1>> unpacked(const Columns<T, N> &matrix) {
    std::vector<Eigen::Matrix<T, N, 1>> values(static_cast<usize>(matrix.cols()));
    for (usize index = 0; index < values.size(); ++index) {
        values[index] = matrix.col(static_cast<Eigen::Index>(index));
    }
    return values;
}

template <typename T> const std::vector<T> *column(const SurfaceMesh &mesh, const geometry::Attribute<T> &attribute) {
    auto values = mesh.attributes().get(attribute);
    return values ? &values->get() : nullptr;
}

Result<Unit, std::string> putGeometry(BinarySerializer &out, const render::Geometry &geometry) {
    const SurfaceMesh &surface = *render::geometryMesh(geometry);
    const auto *normals = column(surface, attributes::normal);
    const auto *tangents = column(surface, attributes::tangent);
    const auto *uvs = column(surface, attributes::uv0);
    const auto *colors = column(surface, attributes::color0);
    const auto *slots = column(surface, attributes::material_slot);
    const auto *joints = column(surface, attributes::joint_indices);
    const auto *weights = column(surface, attributes::joint_weights);
    if ((joints == nullptr) != (weights == nullptr)) {
        return Err(std::string("the mesh has joint indices without weights or weights without indices"));
    }
    const bool named_slots = surface.attributes().has(attributes::material_slot_names.name);

    // Corners go face after face from each face's first, the order `SurfaceMesh::fromPolygons` numbers them in, so the
    // loaded faces start where these do and triangulate alike.
    std::vector<u32> face_sizes;
    std::vector<u32> corner_points;
    std::vector<u32> order;
    face_sizes.reserve(surface.faceCount());
    corner_points.reserve(surface.cornerCount());
    order.reserve(surface.cornerCount());
    for (const geometry::FaceIndex face : surface.faces()) {
        face_sizes.push_back(static_cast<u32>(surface.faceSize(face)));
        for (const geometry::CornerIndex corner : surface.faceCorners(face)) {
            order.push_back(corner.value);
            corner_points.push_back(surface.cornerPoint(corner).value);
        }
    }
    out << static_cast<u8>(geometry.usage) << packed(surface.positions()) << face_sizes << corner_points;
    out << static_cast<u8>((normals ? normal_column : 0U) | (tangents ? tangent_column : 0U) | (uvs ? uv0_column : 0U) |
                           (slots ? material_slot_column : 0U) | (named_slots ? slot_names_column : 0U) |
                           (joints ? joints_column : 0U) | (colors ? color0_column : 0U));
    const auto putCorners = [&](const auto *values) {
        if (values != nullptr) {
            std::decay_t<decltype(*values)> ordered;
            ordered.reserve(order.size());
            for (const u32 corner : order) {
                ordered.push_back((*values)[corner]);
            }
            out << packed(ordered);
        }
    };
    putCorners(normals);
    putCorners(tangents);
    putCorners(uvs);
    putCorners(colors);
    if (slots != nullptr) {
        out << *slots;
    }
    if (named_slots) {
        out << geometry::materialSlotNames(surface.attributes());
    }
    if (joints != nullptr) {
        out << packed(*joints) << packed(*weights);
    }
    return Ok(unit);
}

/// The column `columns` marks with `bit`; empty if unmarked.
template <typename T, int N> std::vector<Eigen::Matrix<T, N, 1>> takeColumn(ArtifactDecoder &in, u8 columns, u8 bit) {
    return (columns & bit) == 0U ? std::vector<Eigen::Matrix<T, N, 1>>{} : unpacked(in.take<Columns<T, N>>());
}

render::Geometry takeGeometry(ArtifactDecoder &in) {
    const u8 usage = in.take<u8>();
    if (usage > static_cast<u8>(render::GeometryUsage::Dynamic)) {
        in.fail("the mesh has an unknown usage");
    }
    std::vector<Eigen::Vector3f> positions = unpacked(in.take<Columns<f32, 3>>());
    const auto face_sizes = in.take<std::vector<u32>>();
    const auto corner_points = in.take<std::vector<u32>>();
    const u8 columns = in.take<u8>();
    auto normals = takeColumn<f32, 3>(in, columns, normal_column);
    auto tangents = takeColumn<f32, 4>(in, columns, tangent_column);
    auto uvs = takeColumn<f32, 2>(in, columns, uv0_column);
    auto colors = takeColumn<f32, 4>(in, columns, color0_column);
    std::vector<u32> slots;
    if ((columns & material_slot_column) != 0U) {
        slots = in.take<std::vector<u32>>();
    }
    geometry::StringList slot_names;
    if ((columns & slot_names_column) != 0U) {
        slot_names = in.take<geometry::StringList>();
    }
    auto joints = takeColumn<i32, 4>(in, columns, joints_column);
    auto weights = takeColumn<f32, 4>(in, columns, joints_column);
    if (in.failed()) {
        return {};
    }

    std::vector<geometry::PointIndex> points;
    points.reserve(corner_points.size());
    for (const u32 point : corner_points) {
        points.emplace_back(point);
    }
    auto built = SurfaceMesh::fromPolygons(std::move(positions), face_sizes, points);
    if (!built) {
        in.fail("the mesh: " + built.unwrap_err());
        return {};
    }
    SurfaceMesh surface = std::move(built).unwrap();
    geometry::MeshAttributes &values = surface.attributes();
    const auto fill = [&](const auto &attribute, auto column) {
        if (!column.empty()) {
            values.writable(attribute).expect("a fresh mesh has none of the kept columns").get() = std::move(column);
        }
    };
    fill(attributes::normal, std::move(normals));
    fill(attributes::tangent, std::move(tangents));
    fill(attributes::uv0, std::move(uvs));
    fill(attributes::color0, std::move(colors));
    fill(attributes::material_slot, std::move(slots));
    fill(attributes::joint_indices, std::move(joints));
    fill(attributes::joint_weights, std::move(weights));
    if ((columns & slot_names_column) != 0U) {
        geometry::setMaterialSlotNames(values, std::move(slot_names)).expect("a fresh mesh has no slot names");
    }
    // The columns were filled whole, so only this catches one without a value per element of its domain.
    if (auto valid = surface.validate(); !valid) {
        in.fail("the mesh: " + valid.unwrap_err());
        return {};
    }
    const bool skinned = (columns & joints_column) != 0U;
    auto geometry = render::makeGeometry({skinned ? render::skinnedMeshKind() : render::staticMeshKind(),
                                          render::meshInput(std::make_shared<const SurfaceMesh>(std::move(surface))),
                                          static_cast<render::GeometryUsage>(usage)});
    if (!geometry) {
        in.fail("the mesh: " + geometry.unwrap_err());
        return {};
    }
    return std::move(geometry).unwrap();
}

void putMaterials(BinarySerializer &out, const std::map<u32, asset::AssetId> &materials) {
    std::map<u32, std::string> ids;
    for (const auto &[slot, material] : materials) {
        ids.emplace(slot, material.string());
    }
    out << ids;
}

std::map<u32, asset::AssetId> takeMaterials(ArtifactDecoder &in) {
    std::map<u32, asset::AssetId> materials;
    for (auto &[slot, id] : in.take<std::map<u32, std::string>>()) {
        materials.emplace(slot, asset::AssetId(std::move(id)));
    }
    return materials;
}

void putTransform(BinarySerializer &out, const SpaceTransform &transform) {
    out << static_cast<u8>(transform.index());
    std::visit(
        [&](const auto &value) {
            using Transform = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Transform, utils::AffineTransform<f64, 3>>) {
                out << Eigen::Matrix3d(value.linear());
            } else {
                out << Eigen::Matrix3d(value.rotation().matrix());
                if constexpr (std::is_same_v<Transform, utils::SimilarityTransform<f64, 3>>) {
                    out << static_cast<f64>(value.scale());
                } else if constexpr (std::is_same_v<Transform, utils::VectorScaleTransform<f64, 3>>) {
                    out << Eigen::Vector3d(value.scale());
                }
            }
            out << Eigen::Vector3d(value.translation());
        },
        transform);
}

SpaceTransform takeTransform(ArtifactDecoder &in) {
    const u8 kind = in.take<u8>();
    const auto linear = in.take<Eigen::Matrix3d>();
    f64 scale = 1.0;
    Eigen::Vector3d scales = Eigen::Vector3d::Ones();
    if (kind == 1) {
        scale = in.take<f64>();
    } else if (kind == 2) {
        scales = in.take<Eigen::Vector3d>();
    }
    const auto translation = in.take<Eigen::Vector3d>();
    if (in.failed()) {
        return utils::RigidTransform<f64, 3>{};
    }
    if (kind == 3) {
        if (auto affine = utils::AffineTransform<f64, 3>::from(linear, translation)) {
            return std::move(affine).unwrap();
        }
    } else if (auto rotation = utils::Rotation<f64, 3>::from(linear)) {
        if (kind == 0) {
            if (auto rigid = utils::RigidTransform<f64, 3>::from(rotation.unwrap(), translation)) {
                return std::move(rigid).unwrap();
            }
        } else if (kind == 1) {
            if (auto similarity = utils::SimilarityTransform<f64, 3>::from(rotation.unwrap(), scale, translation)) {
                return std::move(similarity).unwrap();
            }
        } else if (kind == 2) {
            if (auto vector_scale = utils::VectorScaleTransform<f64, 3>::from(rotation.unwrap(), scales, translation)) {
                return std::move(vector_scale).unwrap();
            }
        }
    }
    in.fail("a transform is not valid");
    return utils::RigidTransform<f64, 3>{};
}

void putKeyFrame(BinarySerializer &out, const KeyFrame &key_frame) {
    out << static_cast<u8>(key_frame.interpolation) << static_cast<u8>(key_frame.channel) << key_frame.timeStamp
        << key_frame.transform << key_frame.in_tangent << key_frame.out_tangent;
}

KeyFrame takeKeyFrame(ArtifactDecoder &in) {
    KeyFrame key_frame;
    const u8 interpolation = in.take<u8>();
    const u8 channel = in.take<u8>();
    if (interpolation > static_cast<u8>(InterpolationType::CubicSpline) ||
        channel > static_cast<u8>(TransformChannel::Rotation)) {
        in.fail("a channel has an unknown interpolation or transform");
    }
    key_frame.interpolation = static_cast<InterpolationType>(interpolation);
    key_frame.channel = static_cast<TransformChannel>(channel);
    key_frame.timeStamp = in.take<std::vector<f32>>();
    key_frame.transform = in.take<std::vector<Eigen::VectorXf>>();
    key_frame.in_tangent = in.take<std::vector<Eigen::VectorXf>>();
    key_frame.out_tangent = in.take<std::vector<Eigen::VectorXf>>();
    return key_frame;
}

/// Tags of `PrefabAsset::Parent`, in its alternatives' order.
enum class ParentTag : u8 { Prefab, Node, Bone };
/// Tags of `PrefabAsset::Place`, in its alternatives' order.
enum class PlaceTag : u8 { Node, Bone };

void putPlace(BinarySerializer &out, const PrefabAsset::Place &place) {
    out << static_cast<u8>(place.index());
    if (const auto *node = std::get_if<usize>(&place)) {
        out << static_cast<u32>(*node);
    } else {
        const auto &bone = std::get<PrefabAsset::Bone>(place);
        out << static_cast<u32>(bone.skeleton) << bone.bone;
    }
}

PrefabAsset::Place takePlace(ArtifactDecoder &in) {
    const u8 tag = in.take<u8>();
    const auto index = static_cast<usize>(in.take<u32>());
    if (tag == static_cast<u8>(PlaceTag::Bone)) {
        return PrefabAsset::Bone{index, in.take<std::string>()};
    }
    if (tag != static_cast<u8>(PlaceTag::Node)) {
        in.fail("a physics component is at something unknown");
    }
    return index;
}

void putInterval(BinarySerializer &out, const Option<physics::Interval> &interval) {
    putFlag(out, interval.has_value());
    if (interval) {
        out << interval->lower << interval->upper;
    }
}

Option<physics::Interval> takeInterval(ArtifactDecoder &in) {
    if (!in.flag()) {
        return none;
    }
    const auto lower = in.take<f64>();
    return physics::Interval{lower, in.take<f64>()};
}

void putPose(BinarySerializer &out, const physics::kinematics::JointPose &pose) {
    out << Eigen::Matrix3d(pose.rotation().matrix()) << Eigen::Vector3d(pose.translation());
}

physics::kinematics::JointPose takePose(ArtifactDecoder &in) {
    const auto linear = in.take<Eigen::Matrix3d>();
    const auto translation = in.take<Eigen::Vector3d>();
    if (!in.failed()) {
        if (auto rotation = utils::Rotation<f64, 3>::from(linear)) {
            if (auto rigid = physics::kinematics::JointPose::from(rotation.unwrap(), translation)) {
                return std::move(rigid).unwrap();
            }
        }
        in.fail("a constraint frame is not rigid");
    }
    return {};
}

void putSoftness(BinarySerializer &out, const Option<physics::SoftConstraint> &softness) {
    putFlag(out, softness.has_value());
    if (softness) {
        for (const f64 value : softness->solref) {
            out << value;
        }
        for (const f64 value : softness->solimp) {
            out << value;
        }
        out << softness->impratio;
    }
}

Option<physics::SoftConstraint> takeSoftness(ArtifactDecoder &in) {
    if (!in.flag()) {
        return none;
    }
    physics::SoftConstraint softness;
    for (f64 &value : softness.solref) {
        value = in.take<f64>();
    }
    for (f64 &value : softness.solimp) {
        value = in.take<f64>();
    }
    softness.impratio = in.take<f64>();
    return softness;
}

void putName(BinarySerializer &out, const Option<std::string> &name) {
    putFlag(out, name.has_value());
    if (name) {
        out << *name;
    }
}

Option<std::string> takeName(ArtifactDecoder &in) {
    if (!in.flag()) {
        return none;
    }
    return in.take<std::string>();
}

void putConstraints(BinarySerializer &out, const physics::ArticulationConstraints &constraints) {
    putCount(out, constraints.loops.size());
    for (const physics::LoopConstraint &loop : constraints.loops) {
        out << static_cast<u8>(loop.kind) << loop.link_a;
        putName(out, loop.link_b);
        putPose(out, loop.frame_a);
        putPose(out, loop.frame_b);
        putSoftness(out, loop.softness);
    }
    putCount(out, constraints.tendons.size());
    for (const physics::FixedTendon &tendon : constraints.tendons) {
        out << tendon.name;
        putCount(out, tendon.joints.size());
        for (const auto &[joint, coefficient] : tendon.joints) {
            out << joint << coefficient;
        }
        putInterval(out, tendon.range);
        out << tendon.stiffness << tendon.spring.lower << tendon.spring.upper << tendon.damping << tendon.frictionloss;
        putSoftness(out, tendon.softness);
    }
    putCount(out, constraints.couplings.size());
    for (const physics::Coupling &coupling : constraints.couplings) {
        out << static_cast<u8>(coupling.kind) << coupling.first;
        putName(out, coupling.second);
        for (const f64 value : coupling.polynomial) {
            out << value;
        }
        putSoftness(out, coupling.softness);
    }
}

physics::ArticulationConstraints takeConstraints(ArtifactDecoder &in) {
    physics::ArticulationConstraints constraints;
    for (usize index = 0, loops = in.count(); index < loops && !in.failed(); ++index) {
        physics::LoopConstraint loop;
        const u8 kind = in.take<u8>();
        if (kind != static_cast<u8>(physics::LoopConstraint::Kind::Weld) &&
            kind != static_cast<u8>(physics::LoopConstraint::Kind::Ball)) {
            in.fail("a loop constraint has an unknown kind");
        }
        loop.kind = static_cast<physics::LoopConstraint::Kind>(kind);
        loop.link_a = in.take<std::string>();
        loop.link_b = takeName(in);
        loop.frame_a = takePose(in);
        loop.frame_b = takePose(in);
        loop.softness = takeSoftness(in);
        constraints.loops.push_back(std::move(loop));
    }
    for (usize index = 0, tendons = in.count(); index < tendons && !in.failed(); ++index) {
        physics::FixedTendon tendon;
        tendon.name = in.take<std::string>();
        for (usize at = 0, joints = in.count(); at < joints && !in.failed(); ++at) {
            auto joint = in.take<std::string>();
            tendon.joints.emplace_back(std::move(joint), in.take<f64>());
        }
        tendon.range = takeInterval(in);
        tendon.stiffness = in.take<f64>();
        tendon.spring.lower = in.take<f64>();
        tendon.spring.upper = in.take<f64>();
        tendon.damping = in.take<f64>();
        tendon.frictionloss = in.take<f64>();
        tendon.softness = takeSoftness(in);
        constraints.tendons.push_back(std::move(tendon));
    }
    for (usize index = 0, couplings = in.count(); index < couplings && !in.failed(); ++index) {
        physics::Coupling coupling;
        const u8 kind = in.take<u8>();
        if (kind > static_cast<u8>(physics::Coupling::Kind::Tendon)) {
            in.fail("a coupling has an unknown kind");
        }
        coupling.kind = static_cast<physics::Coupling::Kind>(kind);
        coupling.first = in.take<std::string>();
        coupling.second = takeName(in);
        for (f64 &value : coupling.polynomial) {
            value = in.take<f64>();
        }
        coupling.softness = takeSoftness(in);
        constraints.couplings.push_back(std::move(coupling));
    }
    return constraints;
}

} // namespace

Result<Unit, std::string> encode(BinarySerializer &out, const MeshAsset &mesh) {
    if (auto put = putGeometry(out, mesh.geometry); !put) {
        return put;
    }
    putMaterials(out, mesh.materials);
    putFlag(out, mesh.skin.has_value());
    if (mesh.skin) {
        out << mesh.skin->bones << mesh.skin->inverse_binds;
    }
    return Ok(unit);
}

void decode(ArtifactDecoder &in, MeshAsset &mesh) {
    mesh.geometry = takeGeometry(in);
    mesh.materials = takeMaterials(in);
    if (in.flag()) {
        MeshSkin &skin = mesh.skin.emplace();
        skin.bones = in.take<std::vector<std::string>>();
        skin.inverse_binds = in.take<std::vector<Eigen::Matrix4d>>();
    }
}

Result<Unit, std::string> encode(BinarySerializer &out, const TetMeshAsset &mesh) {
    if (auto valid = mesh.validate(); !valid) {
        return valid;
    }
    std::vector<u32> corners;
    corners.reserve(mesh.mesh->tetCount() * 4);
    for (const std::array<u32, 4> &tet : mesh.mesh->tets()) {
        corners.insert(corners.end(), tet.begin(), tet.end());
    }
    out << mesh.mesh->positions() << corners;
    return Ok(unit);
}

void decode(ArtifactDecoder &in, TetMeshAsset &mesh) {
    auto positions = in.take<std::vector<Eigen::Vector3d>>();
    const auto corners = in.take<std::vector<u32>>();
    if (in.failed()) {
        return;
    }
    if (corners.size() % 4 != 0) {
        in.fail("a tet mesh's corners are not four per tet");
        return;
    }
    std::vector<std::array<u32, 4>> tets(corners.size() / 4);
    for (usize tet = 0; tet < tets.size(); ++tet) {
        std::copy_n(corners.begin() + static_cast<std::ptrdiff_t>(4 * tet), 4, tets[tet].begin());
    }
    auto created = geometry::TetMesh::create(std::move(positions), std::move(tets));
    if (!created) {
        in.fail(std::move(created).unwrap_err());
        return;
    }
    mesh.mesh = std::move(created).unwrap();
}

Result<Unit, std::string> encode(BinarySerializer &out, const PolylineAsset &line) {
    if (auto valid = line.validate(); !valid) {
        return valid;
    }
    out << line.line->positions() << line.line->offsets();
    return Ok(unit);
}

void decode(ArtifactDecoder &in, PolylineAsset &line) {
    auto positions = in.take<std::vector<Eigen::Vector3d>>();
    auto offsets = in.take<std::vector<u32>>();
    if (in.failed()) {
        return;
    }
    auto created = geometry::Polyline::create(std::move(positions), std::move(offsets));
    if (!created) {
        in.fail(std::move(created).unwrap_err());
        return;
    }
    line.line = std::move(created).unwrap();
}

Result<Unit, std::string> encode(BinarySerializer &out, const SkeletonAsset &skeleton) {
    putCount(out, skeleton.bones.size());
    for (const SkeletonAsset::Bone &bone : skeleton.bones) {
        out << bone.name;
        putIndex(out, bone.parent);
        putTransform(out, bone.parent_from_local);
    }
    putCount(out, skeleton.joints.size());
    for (const SkeletonAsset::Joint &joint : skeleton.joints) {
        out << joint.name << static_cast<u8>(joint.type) << joint.axis;
        putInterval(out, joint.range);
        out << joint.damping << joint.frictionloss << joint.stiffness << joint.springref << joint.armature;
    }
    putConstraints(out, skeleton.constraints);
    return Ok(unit);
}

void decode(ArtifactDecoder &in, SkeletonAsset &skeleton) {
    for (usize index = 0, bones = in.count(); index < bones && !in.failed(); ++index) {
        SkeletonAsset::Bone bone;
        bone.name = in.take<std::string>();
        bone.parent = in.index();
        bone.parent_from_local = takeTransform(in);
        skeleton.bones.push_back(std::move(bone));
    }
    for (usize index = 0, joints = in.count(); index < joints && !in.failed(); ++index) {
        SkeletonAsset::Joint joint;
        joint.name = in.take<std::string>();
        const u8 type = in.take<u8>();
        if (type > static_cast<u8>(JointType::Ball)) {
            in.fail("a joint has an unknown type");
        }
        joint.type = static_cast<JointType>(type);
        joint.axis = in.take<Eigen::Vector3d>();
        joint.range = takeInterval(in);
        joint.damping = in.take<f64>();
        joint.frictionloss = in.take<f64>();
        joint.stiffness = in.take<f64>();
        joint.springref = in.take<f64>();
        joint.armature = in.take<f64>();
        skeleton.joints.push_back(std::move(joint));
    }
    if (!in.failed()) {
        skeleton.constraints = takeConstraints(in);
    }
}

Result<Unit, std::string> encode(BinarySerializer &out, const AnimationAsset &animation) {
    out << animation.name;
    putCount(out, animation.channels.size());
    for (const AnimationAsset::Channel &channel : animation.channels) {
        out << channel.joint;
        putKeyFrame(out, channel.key_frame);
    }
    return Ok(unit);
}

void decode(ArtifactDecoder &in, AnimationAsset &animation) {
    animation.name = in.take<std::string>();
    for (usize index = 0, channels = in.count(); index < channels && !in.failed(); ++index) {
        AnimationAsset::Channel channel;
        channel.joint = in.take<std::string>();
        channel.key_frame = takeKeyFrame(in);
        animation.channels.push_back(std::move(channel));
    }
}

Result<Unit, std::string> encode(BinarySerializer &out, const PrefabAsset &prefab) {
    putCount(out, prefab.nodes.size());
    for (const PrefabAsset::Node &node : prefab.nodes) {
        out << node.name << static_cast<u8>(node.parent.index());
        if (const auto *parent = std::get_if<usize>(&node.parent)) {
            out << static_cast<u32>(*parent);
        } else if (const auto *bone = std::get_if<PrefabAsset::Bone>(&node.parent)) {
            out << static_cast<u32>(bone->skeleton) << bone->bone;
        }
        putTransform(out, node.parent_from_local);
        putCount(out, node.renderers.size());
        for (const PrefabAsset::Renderer &renderer : node.renderers) {
            out << renderer.name << renderer.mesh.string();
            putMaterials(out, renderer.materials);
            putIndex(out, renderer.skeleton);
        }
    }
    putCount(out, prefab.skeletons.size());
    for (const PrefabAsset::Skeleton &skeleton : prefab.skeletons) {
        out << skeleton.skeleton.string();
        putIndex(out, skeleton.node);
        out << static_cast<u8>(skeleton.self_collision ? 1 : 0);
    }
    std::vector<std::string> animations;
    for (const asset::AssetId &animation : prefab.animations) {
        animations.push_back(animation.string());
    }
    out << animations;
    putCount(out, prefab.collisions.size());
    for (const PrefabAsset::Collision &collision : prefab.collisions) {
        out << collision.name;
        putPlace(out, collision.at);
        out << collision.collider.string() << collision.filter.groups << collision.filter.mask;
    }
    putCount(out, prefab.bodies.size());
    for (const PrefabAsset::Body &body : prefab.bodies) {
        putPlace(out, body.at);
        putId(out, body.body);
    }
    putCount(out, prefab.actuators.size());
    for (const PrefabAsset::Actuator &actuator : prefab.actuators) {
        out << actuator.name << static_cast<u32>(actuator.skeleton) << actuator.joint << actuator.motor.string()
            << actuator.gear;
        putInterval(out, actuator.control_range);
    }
    putCount(out, prefab.deformables.size());
    for (const PrefabAsset::Deformable &deformable : prefab.deformables) {
        out << deformable.name << static_cast<u32>(deformable.node) << static_cast<u8>(deformable.kind)
            << deformable.mesh.string() << deformable.derived.string() << deformable.material.string()
            << static_cast<u8>(deformable.mass ? 1 : 0) << deformable.mass.value_or(0.0) << deformable.drag
            << static_cast<u8>(deformable.self_contact ? 1 : 0);
    }
    putCount(out, prefab.attachments.size());
    for (const PrefabAsset::Attachment &attachment : prefab.attachments) {
        out << attachment.name << static_cast<u32>(attachment.deformable);
        for (const Eigen::Vector3d *corner : {&attachment.low, &attachment.high}) {
            out << corner->x() << corner->y() << corner->z();
        }
        out << static_cast<u8>(attachment.to ? 1 : 0);
        if (attachment.to) {
            putPlace(out, *attachment.to);
        }
        out << attachment.stiffness;
    }
    putCount(out, prefab.continua.size());
    for (const PrefabAsset::Continuum &continuum : prefab.continua) {
        out << continuum.name << static_cast<u32>(continuum.node) << static_cast<u8>(continuum.region.index());
        if (const auto *box = std::get_if<geometry::Box3f>(&continuum.region)) {
            out << box->size().x() << box->size().y() << box->size().z();
        } else if (const auto *sphere = std::get_if<geometry::Sphere3f>(&continuum.region)) {
            out << sphere->radius();
        } else {
            const auto &capsule = std::get<geometry::Capsule3f>(continuum.region);
            out << capsule.length() << capsule.radius();
        }
        out << continuum.material.string() << continuum.velocity.x() << continuum.velocity.y() << continuum.velocity.z()
            << static_cast<u8>(continuum.bed);
    }
    return Ok(unit);
}

void decode(ArtifactDecoder &in, PrefabAsset &prefab) {
    for (usize index = 0, nodes = in.count(); index < nodes && !in.failed(); ++index) {
        PrefabAsset::Node node;
        node.name = in.take<std::string>();
        const u8 tag = in.take<u8>();
        if (tag == static_cast<u8>(ParentTag::Node)) {
            node.parent = static_cast<usize>(in.take<u32>());
        } else if (tag == static_cast<u8>(ParentTag::Bone)) {
            const auto skeleton = static_cast<usize>(in.take<u32>());
            node.parent = PrefabAsset::Bone{skeleton, in.take<std::string>()};
        } else if (tag != static_cast<u8>(ParentTag::Prefab)) {
            in.fail("node '" + node.name + "' is attached to something unknown");
        }
        node.parent_from_local = takeTransform(in);
        for (usize renderer = 0, renderers = in.count(); renderer < renderers && !in.failed(); ++renderer) {
            PrefabAsset::Renderer drawn;
            drawn.name = in.take<std::string>();
            drawn.mesh = in.id();
            drawn.materials = takeMaterials(in);
            drawn.skeleton = in.index();
            node.renderers.push_back(std::move(drawn));
        }
        prefab.nodes.push_back(std::move(node));
    }
    for (usize index = 0, skeletons = in.count(); index < skeletons && !in.failed(); ++index) {
        PrefabAsset::Skeleton skeleton;
        skeleton.skeleton = in.id();
        skeleton.node = in.index();
        skeleton.self_collision = in.take<u8>() != 0;
        prefab.skeletons.push_back(std::move(skeleton));
    }
    for (std::string &animation : in.take<std::vector<std::string>>()) {
        prefab.animations.emplace_back(std::move(animation));
    }
    for (usize index = 0, collisions = in.count(); index < collisions && !in.failed(); ++index) {
        PrefabAsset::Collision collision;
        collision.name = in.take<std::string>();
        collision.at = takePlace(in);
        collision.collider = in.id();
        collision.filter.groups = in.take<u32>();
        collision.filter.mask = in.take<u32>();
        prefab.collisions.push_back(std::move(collision));
    }
    for (usize index = 0, bodies = in.count(); index < bodies && !in.failed(); ++index) {
        PrefabAsset::Place at = takePlace(in);
        prefab.bodies.push_back({std::move(at), in.optionalId()});
    }
    for (usize index = 0, actuators = in.count(); index < actuators && !in.failed(); ++index) {
        PrefabAsset::Actuator actuator;
        actuator.name = in.take<std::string>();
        actuator.skeleton = static_cast<usize>(in.take<u32>());
        actuator.joint = in.take<std::string>();
        actuator.motor = in.id();
        actuator.gear = in.take<f64>();
        actuator.control_range = takeInterval(in);
        prefab.actuators.push_back(std::move(actuator));
    }
    for (usize index = 0, deformables = in.count(); index < deformables && !in.failed(); ++index) {
        PrefabAsset::Deformable deformable;
        deformable.name = in.take<std::string>();
        deformable.node = static_cast<usize>(in.take<u32>());
        const u8 kind = in.take<u8>();
        if (kind > static_cast<u8>(PrefabAsset::SimulationMesh::Polyline)) {
            in.fail("deformable '" + deformable.name + "' has a simulation mesh of an unknown type");
        }
        deformable.kind = static_cast<PrefabAsset::SimulationMesh>(kind);
        deformable.mesh = in.id();
        deformable.derived = in.id();
        deformable.material = in.id();
        const bool massive = in.take<u8>() != 0;
        const f64 mass = in.take<f64>();
        deformable.mass = massive ? Option<f64>(mass) : none;
        deformable.drag = in.take<f64>();
        const u8 self_contact = in.take<u8>();
        if (self_contact > 1) {
            in.fail("deformable '" + deformable.name + "' has a self-contact flag that is neither 0 nor 1");
        }
        deformable.self_contact = self_contact == 1;
        prefab.deformables.push_back(std::move(deformable));
    }
    for (usize index = 0, attachments = in.count(); index < attachments && !in.failed(); ++index) {
        PrefabAsset::Attachment attachment;
        attachment.name = in.take<std::string>();
        attachment.deformable = static_cast<usize>(in.take<u32>());
        for (Eigen::Vector3d *corner : {&attachment.low, &attachment.high}) {
            for (Eigen::Index k = 0; k < 3; ++k) {
                (*corner)[k] = in.take<f64>();
            }
        }
        if (in.take<u8>() != 0) {
            attachment.to = takePlace(in);
        }
        attachment.stiffness = in.take<f64>();
        prefab.attachments.push_back(std::move(attachment));
    }
    for (usize index = 0, continua = in.count(); index < continua && !in.failed(); ++index) {
        PrefabAsset::Continuum continuum;
        continuum.name = in.take<std::string>();
        continuum.node = static_cast<usize>(in.take<u32>());
        const u8 kind = in.take<u8>();
        if (kind == 0) {
            const f32 x = in.take<f32>();
            const f32 y = in.take<f32>();
            const f32 z = in.take<f32>();
            continuum.region = geometry::Box3f(Eigen::Vector3f(x, y, z));
        } else if (kind == 1) {
            continuum.region = geometry::Sphere3f(in.take<f32>());
        } else if (kind == 2) {
            const f32 length = in.take<f32>();
            continuum.region = geometry::Capsule3f(length, in.take<f32>());
        } else {
            in.fail("continuum '" + continuum.name + "' fills a region of an unknown kind");
        }
        continuum.material = in.id();
        for (Eigen::Index k = 0; k < 3; ++k) {
            continuum.velocity[k] = in.take<f64>();
        }
        continuum.bed = in.take<u8>() != 0;
        prefab.continua.push_back(std::move(continuum));
    }
}

} // namespace vernon
