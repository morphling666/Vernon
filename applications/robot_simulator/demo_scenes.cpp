#include "demo_scenes.h"
#include "env.h"
#include "geometry/algorithm/quick_hull.h"
#include "geometry/surface_mesh/shapes.h"
#include "model/import/imported_scene.h"
#include "model/mesh_build.h"
#include "model/model.h"
#include "physics/articulation.h"
#include "physics/physics_components.h"
#include "scene/render_components.h"
#include "scene/render_records.h"
#include "world/owned_by.h"
#include "world/transient.h"

#include <Eigen/Geometry>

#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <tuple>
#include <utility>

namespace vernon {
namespace {

using Rigid = utils::RigidTransform<f64, 3>;
using Rotation = utils::Rotation<f64, 3>;

// Wood: the bodies weigh a few kilograms.
constexpr f64 density = 400.0;
constexpr f64 pi = EIGEN_PI;

MaterialRef checkerTileMaterial() {
    ImportedMaterial material{"checker tile", render::material::phongLitMaterial(), {}};
    material.maps.base_color = ImportedTexture::file(vernon_base_dir + "assets/tests/models/gltf/cube/checker.png",
                                                     render::TextureContent::Color);
    return std::make_shared<const render::material::MaterialInstance>(
        buildMaterial(material).expect("the checker tile builds"));
}

Rigid pose(const Eigen::Matrix3d &rotation, const Eigen::Vector3d &translation) {
    return Rigid::from(Rotation::from(rotation).expect("the demo's rotations are rotations"), translation)
        .expect("the demo's poses are finite");
}

Rigid at(const Eigen::Vector3d &translation) { return pose(Eigen::Matrix3d::Identity(), translation); }

Eigen::Matrix3d turn(f64 angle, const Eigen::Vector3d &axis) {
    return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}

Eigen::Matrix3d diagonal(f64 x, f64 y, f64 z) { return Eigen::Vector3d(x, y, z).asDiagonal(); }

/// Rolls and spins to a stop and bounces a little off a hard landing. Averaged with the plain ground's, the rolling
/// resistance of the demo's 0.1 m round bodies is about 0.02 of their weight.
physics::ContactMaterial wood() {
    physics::ContactMaterial material;
    material.rolling_friction = 0.004;
    material.torsional_friction = 0.004;
    material.restitution = 0.3;
    return material;
}

/// A solid capsule's inertia about its center, its segment `length` long along z.
physics::BodyInertia capsuleInertia(f64 length, f64 radius) {
    const f64 cylinder = density * pi * radius * radius * length;
    const f64 caps = density * 4.0 / 3.0 * pi * radius * radius * radius;
    const f64 across = cylinder * (length * length / 12.0 + radius * radius / 4.0) +
                       caps * (0.4 * radius * radius + length * length / 4.0 + 3.0 * length * radius / 8.0);
    const f64 along = cylinder * radius * radius / 2.0 + caps * 0.4 * radius * radius;
    return {cylinder + caps, diagonal(across, across, along)};
}

/// A plain `color` material record owned by `owner`.
world::Entity paint(world::World &world, const std::string &name, world::Entity owner, const Eigen::Vector3f &color) {
    ImportedMaterial material{name, render::material::phongLitMaterial(color.homogeneous()), {}};
    return Material::spawn(world, name, owner,
                           std::make_shared<const render::material::MaterialInstance>(
                               buildMaterial(material).expect("a plain color builds")))
        .expect("the owner is alive")
        .entity();
}

/// How one kind of shape looks: its mesh and material records, none when undrawn, and whether the mesh runs along y,
/// where the collider's shape runs along z.
struct Look {
    world::Entity mesh;
    world::Entity material;
    bool along_y{false};
};

class DropBuilder {
public:
    DropBuilder(world::World &world, bool drawn) : world_(world), drawn_(drawn) {
        drop_.root = spawnPart(world_, "falling bodies", world::Entity{}, Rigid{});
        world_.set(drop_.root, world::Transient{}).expect("the drop is alive");
    }

    Look look(const std::string &name, geometry::SurfaceMesh mesh, const Eigen::Vector3f &color, bool along_y = false) {
        if (!drawn_) {
            return {};
        }
        const Mesh record = Mesh::spawn(world_, name, drop_.root, buildGeometry(std::move(mesh)).expect("shapes build"))
                                .expect("the drop is alive");
        return {record.entity(), paint(world_, name, drop_.root, color), along_y};
    }

    /// A body in world space at `place`, owned by the drop.
    world::Entity body(const std::string &name, const Rigid &place) {
        const world::Entity entity = spawnPart(world_, name, world::Entity{}, place);
        world_.set(entity, world::OwnedBy{drop_.root}).expect("the drop is alive");
        world_.set(entity, world::Transient{}).expect("a new body is alive");
        return entity;
    }

    /// A collider of `shape` at `place` in `body`, drawn as `look`.
    void shape(world::Entity body, const Rigid &place, physics::ColliderShape shape, const Look &look) {
        const world::Entity collider = spawnPart(world_, "collider", body, place);
        world_.set(collider, physics::Collider{std::move(shape), wood()}).expect("a new part is alive");
        if (!look.mesh.valid()) {
            return;
        }
        const world::Entity visual =
            spawnPart(world_, "visual", collider,
                      look.along_y ? pose(turn(pi / 2, Eigen::Vector3d::UnitX()), Eigen::Vector3d::Zero()) : Rigid{});
        world_.set(visual, MeshRenderer{look.mesh, {{0, look.material}}}).expect("a new part is alive");
    }

    void rigid(const std::string &name, const Rigid &place, physics::BodyInertia inertia,
               physics::ColliderShape collider, const Look &look) {
        const world::Entity entity = body(name, place);
        world_.set(entity, std::move(inertia)).expect("a new body is alive");
        world_.set(entity, physics::RigidMotion{}).expect("a new body is alive");
        shape(entity, Rigid{}, std::move(collider), look);
        drop_.rigid_bodies.push_back(entity);
    }

    void particle(const Eigen::Vector3d &position, f64 radius, const Look &look) {
        const world::Entity entity = body("particle", at(position));
        world_.set(entity, physics::BodyInertia{density * 4.0 / 3.0 * pi * radius * radius * radius})
            .expect("a new body is alive");
        world_.set(entity, physics::PointMotion{}).expect("a new body is alive");
        shape(entity, Rigid{}, geometry::Sphere3f(static_cast<f32>(radius)), look);
        drop_.particles.push_back(entity);
    }

    world::Entity link(const std::string &name, world::Entity parent, physics::BodyInertia inertia) {
        const world::Entity entity = spawnPart(world_, name, parent, Rigid{});
        world_.set(entity, std::move(inertia)).expect("a new part is alive");
        return entity;
    }

    world::Entity hinge(const std::string &name, world::Entity parent, const Eigen::Vector3d &position,
                        const Eigen::Vector3f &axis, f64 range, physics::JointDynamics dynamics) {
        const world::Entity entity = spawnPart(world_, name, parent, at(position));
        physics::kinematics::JointLimit limit;
        limit.lower = -range;
        limit.upper = range;
        world_.set(entity, physics::Joint{physics::kinematics::RevoluteJointParam(axis, limit), dynamics})
            .expect("a new part is alive");
        return entity;
    }

    /// Articulates `links` below `root`, the first hanging from it by a floating joint, turned by `tilt`.
    void articulate(world::Entity root, const std::vector<world::Entity> &links, const Eigen::Matrix3d &tilt) {
        world_.set(links.front(), ParentFromLocal{root, pose(tilt, Eigen::Vector3d::Zero())})
            .expect("the first link is alive");
        physics::articulate(world_, root, links).expect("the demo's articulations are trees of named links");
        drop_.articulations.push_back(root);
    }

    BodyDrop finish() { return std::move(drop_); }

private:
    world::World &world_;
    bool drawn_;
    BodyDrop drop_;
};

/// `links` capsules hinged end to end along x, about z and y in turn, so the chain bends both ways, its first link
/// `tilt`ed in the upright `place`.
void spawnChain(DropBuilder &drop, const std::string &name, const Rigid &place, const Eigen::Matrix3d &tilt,
                const Look &look) {
    constexpr int links = 6;
    constexpr f64 length = 0.2;
    constexpr f64 radius = 0.05;
    constexpr f64 pitch = length + 2.0 * radius + 0.02;
    const world::Entity root = drop.body(name, place);
    physics::BodyInertia inertia = capsuleInertia(length, radius);
    // Along x rather than z.
    inertia.rotational = diagonal(inertia.rotational(2, 2), inertia.rotational(0, 0), inertia.rotational(0, 0));
    inertia.center = Eigen::Vector3d(pitch / 2, 0, 0);
    const Rigid along_x = pose(turn(pi / 2, Eigen::Vector3d::UnitY()), inertia.center);
    std::vector<world::Entity> chain;
    world::Entity parent = root;
    for (int i = 0; i < links; ++i) {
        if (i > 0) {
            parent = drop.hinge("hinge " + std::to_string(i), chain.back(), Eigen::Vector3d(pitch, 0, 0),
                                i % 2 == 1 ? Eigen::Vector3f::UnitZ() : Eigen::Vector3f::UnitY(), 0.8,
                                physics::JointDynamics{0.02});
        }
        chain.push_back(drop.link("link " + std::to_string(i), parent, inertia));
        drop.shape(chain.back(), along_x, geometry::Capsule3f(length, radius), look);
    }
    drop.articulate(root, chain, tilt);
}

/// A slab on four capsule legs hinged about y at its corners, sprung toward straight down, `tilt`ed in the upright
/// `place`.
void spawnTable(DropBuilder &drop, const std::string &name, const Rigid &place, const Eigen::Matrix3d &tilt,
                const Look &top_look, const Look &leg_look) {
    const Eigen::Vector3d top_size(0.5, 0.3, 0.06);
    constexpr f64 leg_length = 0.2;
    constexpr f64 leg_radius = 0.03;
    const world::Entity root = drop.body(name, place);
    const f64 top_mass = density * top_size.prod();
    const Eigen::Vector3d square = top_size.cwiseProduct(top_size);
    const world::Entity top =
        drop.link("top", root,
                  {top_mass, top_mass / 12.0 *
                                 diagonal(square.y() + square.z(), square.x() + square.z(), square.x() + square.y())});
    drop.shape(top, Rigid{}, geometry::Box3f(top_size.cast<f32>()), top_look);
    std::vector<world::Entity> links{top};
    physics::BodyInertia leg = capsuleInertia(leg_length, leg_radius);
    leg.center = Eigen::Vector3d(0, 0, -(leg_length / 2 + leg_radius));
    for (const auto &[label, x, y] : {std::tuple{"front left", 1.0, 1.0}, std::tuple{"front right", 1.0, -1.0},
                                      std::tuple{"back left", -1.0, 1.0}, std::tuple{"back right", -1.0, -1.0}}) {
        const world::Entity hip = drop.hinge(std::string(label) + " hip", top,
                                             Eigen::Vector3d(x * (top_size.x() / 2 - leg_radius),
                                                             y * (top_size.y() / 2 - leg_radius), -top_size.z() / 2),
                                             Eigen::Vector3f::UnitY(), 0.6, physics::JointDynamics{0.05, 0.0, 4.0});
        links.push_back(drop.link(std::string(label) + " leg", hip, leg));
        drop.shape(links.back(), at(leg.center), geometry::Capsule3f(leg_length, leg_radius), leg_look);
    }
    drop.articulate(root, links, tilt);
}

class DeformableBuilder {
public:
    DeformableBuilder(world::World &world, bool drawn, const std::string &name) : world_(world), drawn_(drawn) {
        scene_.root = spawnPart(world_, name, world::Entity{}, Rigid{});
        world_.set(scene_.root, world::Transient{}).expect("the demo is alive");
    }

    /// An entity in world space at `place`, owned by the demo.
    world::Entity part(const std::string &name, const Rigid &place) {
        const world::Entity entity = spawnPart(world_, name, world::Entity{}, place);
        world_.set(entity, world::OwnedBy{scene_.root}).expect("the demo is alive");
        world_.set(entity, world::Transient{}).expect("a new part is alive");
        return entity;
    }

    void deformable(const std::string &asset, const Rigid &place, const Eigen::Vector3f &color) {
        const world::Entity entity = part(asset, place);
        world_.set(entity, physics::Deformable{asset}).expect("a new part is alive");
        scene_.deformables.emplace_back(entity, drawn_ ? paint(world_, asset, scene_.root, color) : world::Entity{});
    }

    /// Draws `mesh` at `place` in `entity`.
    void draw(world::Entity entity, const std::string &name, geometry::SurfaceMesh mesh, const Rigid &place,
              const Eigen::Vector3f &color) {
        if (!drawn_) {
            return;
        }
        const world::Entity visual = spawnPart(world_, name, entity, place);
        const Mesh record = Mesh::spawn(world_, name, visual, buildGeometry(std::move(mesh)).expect("shapes build"))
                                .expect("the visual is alive");
        world_.set(visual, MeshRenderer{record.entity(), {{0, paint(world_, name, visual, color)}}})
            .expect("the visual is alive");
    }

    /// A collider of `shape` at `entity`'s origin.
    void collide(world::Entity entity, physics::ColliderShape shape) {
        const world::Entity collider = spawnPart(world_, "collider", entity, Rigid{});
        world_.set(collider, physics::Collider{std::move(shape), wood()}).expect("a new part is alive");
    }

    /// A free rigid body of `shape` at `place`, drawn as `mesh`.
    void body(const std::string &name, const Rigid &place, physics::BodyInertia inertia, physics::ColliderShape shape,
              geometry::SurfaceMesh mesh, const Eigen::Vector3f &color) {
        const world::Entity entity = part(name, place);
        world_.set(entity, std::move(inertia)).expect("a new body is alive");
        world_.set(entity, physics::RigidMotion{}).expect("a new body is alive");
        collide(entity, std::move(shape));
        draw(entity, name, std::move(mesh), Rigid{}, color);
    }

    DeformableScene finish(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus) {
        scene_.eye = eye;
        scene_.focus = focus;
        return std::move(scene_);
    }

private:
    world::World &world_;
    bool drawn_;
    DeformableScene scene_;
};

physics::BodyInertia ballInertia(f64 mass, f64 radius) {
    return {mass, Eigen::Matrix3d::Identity() * 0.4 * mass * radius * radius};
}

const Eigen::Vector3f steel(0.55F, 0.55F, 0.6F);

/// Turns y, along which the capsule meshes run, to z.
Eigen::Matrix3d upright() { return turn(pi / 2, Eigen::Vector3d::UnitX()); }

DeformableScene spawnHammock(world::World &world, bool drawn) {
    DeformableBuilder demo(world, drawn, "hammock demo");
    constexpr f64 height = 0.4;
    demo.deformable("hammock", at(Eigen::Vector3d(0, 0, height)), {0.85F, 0.35F, 0.2F});
    const world::Entity frame = demo.part("frame", Rigid{});
    for (const f64 x : {-0.3, 0.3}) {
        for (const f64 y : {-0.3, 0.3}) {
            demo.draw(frame, "post", geometry::capsuleMesh(static_cast<f32>(height), 0.015F),
                      pose(upright(), Eigen::Vector3d(x, y, height / 2)), steel);
        }
    }
    const f32 side = 0.1F;
    const f64 box_mass = 0.2;
    demo.body("box", pose(turn(0.4, Eigen::Vector3d(1, 0.5, 0)), Eigen::Vector3d(0.05, 0, height + 0.25)),
              {box_mass, Eigen::Matrix3d::Identity() * box_mass * side * side / 6.0},
              geometry::Box3f(Eigen::Vector3f::Constant(side)), geometry::boxMesh(Eigen::Vector3f::Constant(side)),
              {0.9F, 0.75F, 0.2F});
    constexpr f64 ball_radius = 0.04;
    demo.body("ball", at(Eigen::Vector3d(-0.1, 0.08, height + 0.55)), ballInertia(0.1, ball_radius),
              geometry::Sphere3f(static_cast<f32>(ball_radius)), geometry::sphereMesh(ball_radius),
              {0.2F, 0.45F, 0.9F});
    return demo.finish(Eigen::Vector3d(0.9, -1.1, 0.9), Eigen::Vector3d(0, 0, height - 0.05));
}

DeformableScene spawnStripCurtain(world::World &world, bool drawn) {
    DeformableBuilder demo(world, drawn, "strip curtain demo");
    // LittleDog spawns at the origin facing +x with its nose about 0.13 m ahead, so the strips hang a step in front.
    constexpr f64 ahead = 0.35;
    constexpr f64 rail = 0.46;
    // The strips hang across the asset's x, which the turn lays along y, across the dog's way along +x.
    demo.deformable("strip_curtain", pose(turn(pi / 2, Eigen::Vector3d::UnitZ()), Eigen::Vector3d(ahead, 0, 0)),
                    {0.2F, 0.55F, 0.8F});
    const world::Entity frame = demo.part("frame", Rigid{});
    demo.draw(frame, "rail", geometry::capsuleMesh(0.72F, 0.012F), at(Eigen::Vector3d(ahead, 0, rail)), steel);
    for (const f64 y : {-0.36, 0.36}) {
        demo.draw(frame, "post", geometry::capsuleMesh(static_cast<f32>(rail), 0.015F),
                  pose(upright(), Eigen::Vector3d(ahead, y, rail / 2)), steel);
    }
    return demo.finish(Eigen::Vector3d(-0.4, -1.2, 0.6), Eigen::Vector3d(0.2, 0, 0.2));
}

DeformableScene spawnJellyCube(world::World &world, bool drawn) {
    DeformableBuilder demo(world, drawn, "jelly cube demo");
    demo.deformable("jelly_cube", pose(turn(0.6, Eigen::Vector3d(1, 0.4, 0.2)), Eigen::Vector3d(0, 0, 0.45)),
                    {0.3F, 0.85F, 0.4F});
    const Eigen::Vector3f ledge_size(0.3F, 0.4F, 0.1F);
    const world::Entity ledge = demo.part("ledge", at(Eigen::Vector3d(0.17, 0, ledge_size.z() / 2)));
    demo.collide(ledge, geometry::Box3f(ledge_size));
    demo.draw(ledge, "ledge", geometry::boxMesh(ledge_size), Rigid{}, steel);
    return demo.finish(Eigen::Vector3d(0.8, -1.0, 0.6), Eigen::Vector3d(0, 0, 0.12));
}

DeformableScene spawnCable(world::World &world, bool drawn) {
    DeformableBuilder demo(world, drawn, "cable demo");
    const Eigen::Vector3d anchor(0, 0, 1.0);
    demo.deformable("cable", at(anchor), {0.1F, 0.1F, 0.1F});
    const world::Entity hook = demo.part("hook", at(anchor));
    demo.draw(hook, "hook", geometry::sphereMesh(0.02F), Rigid{}, steel);
    // A collider's capsule runs along its z, which the bar's turn lays along -y.
    constexpr f32 bar_length = 0.4F;
    constexpr f32 bar_radius = 0.03F;
    const world::Entity bar = demo.part("bar", pose(upright(), Eigen::Vector3d(0.45, 0, 0.75)));
    demo.collide(bar, geometry::Capsule3f(bar_length, bar_radius));
    demo.draw(bar, "bar", geometry::capsuleMesh(bar_length, bar_radius), pose(upright(), Eigen::Vector3d::Zero()),
              steel);
    return demo.finish(Eigen::Vector3d(1.3, -1.1, 1.1), Eigen::Vector3d(0.35, 0, 0.7));
}

} // namespace

world::Entity spawnGround(world::World &world, f64 height) {
    const world::Entity ground = spawnPart(world, "ground", world::Entity{}, Rigid{});
    world.set(ground, world::Transient{}).expect("the ground is alive");
    world
        .set(ground, physics::Collider{geometry::PlaneSurface3f(Eigen::Vector3f(0, 0, static_cast<f32>(height)),
                                                                Eigen::Vector3f::UnitZ()),
                                       {}})
        .expect("the ground is alive");
    const world::Entity plane =
        spawnPart(world, "plane", ground, pose(turn(pi / 2, Eigen::Vector3d::UnitX()), Eigen::Vector3d(0, 0, height)));
    const Mesh mesh =
        Mesh::spawn(world, "plane", plane, buildGeometry(geometry::planeMesh(10.0F, 10.0F)).expect("shapes build"))
            .expect("the plane is alive");
    const Material material =
        Material::spawn(world, "checker tile", plane, checkerTileMaterial()).expect("the plane is alive");
    world.set(plane, MeshRenderer{mesh.entity(), {{0, material.entity()}}}).expect("the plane is alive");
    return ground;
}

BodyDrop spawnBodyDrop(world::World &world, bool drawn) {
    DropBuilder drop(world, drawn);

    const Eigen::Vector3f cube_size = Eigen::Vector3f::Constant(0.25F);
    const Eigen::Vector3f slab_size(0.4F, 0.25F, 0.08F);
    constexpr f64 sphere_radius = 0.12;
    constexpr f64 capsule_length = 0.2;
    constexpr f64 capsule_radius = 0.08;
    constexpr f64 cylinder_length = 0.25;
    constexpr f64 cylinder_radius = 0.1;
    constexpr f64 cone_radius = 0.13;
    constexpr f64 cone_height = 0.26;
    constexpr f64 particle_radius = 0.04;

    const Look cube = drop.look("cube", geometry::boxMesh(cube_size), {0.9F, 0.5F, 0.15F});
    const Look slab = drop.look("slab", geometry::boxMesh(slab_size), {0.85F, 0.3F, 0.2F});
    const Look sphere = drop.look("sphere", geometry::sphereMesh(sphere_radius), {0.2F, 0.45F, 0.9F});
    const Look capsule =
        drop.look("capsule", geometry::capsuleMesh(capsule_length, capsule_radius), {0.25F, 0.75F, 0.3F}, true);
    const Look cylinder =
        drop.look("cylinder", geometry::cylinderMesh(cylinder_length, cylinder_radius, 16), {0.6F, 0.35F, 0.85F}, true);
    const geometry::SurfaceMesh cone_mesh = geometry::coneMesh(cone_radius, cone_height, 12);
    const Look cone = drop.look("cone", cone_mesh, {0.95F, 0.85F, 0.2F});
    const Look particle = drop.look("particle", geometry::sphereMesh(particle_radius, 12, 6), {0.95F, 0.95F, 0.95F});
    const Look link = drop.look("chain link", geometry::capsuleMesh(0.2F, 0.05F), {0.85F, 0.2F, 0.3F}, true);
    const Look table_top =
        drop.look("table top", geometry::boxMesh(Eigen::Vector3f(0.5F, 0.3F, 0.06F)), {0.15F, 0.7F, 0.7F});
    const Look table_leg = drop.look("table leg", geometry::capsuleMesh(0.2F, 0.03F), {0.1F, 0.5F, 0.5F}, true);

    std::vector<Eigen::Vector3d> cone_points;
    for (const Eigen::Vector3f &point : cone_mesh.positions()) {
        cone_points.push_back(point.cast<f64>());
    }
    geometry::ConvexHullf cone_hull(geometry::QuickHull(cone_points).generate());
    cone_hull.validate().expect("a cone is convex");

    const auto box_inertia = [](const Eigen::Vector3f &size) {
        const Eigen::Vector3d s = size.cast<f64>();
        const f64 mass = density * s.prod();
        const Eigen::Vector3d square = s.cwiseProduct(s);
        return physics::BodyInertia{
            mass, mass / 12.0 * diagonal(square.y() + square.z(), square.x() + square.z(), square.x() + square.y())};
    };
    const f64 sphere_mass = density * 4.0 / 3.0 * pi * std::pow(sphere_radius, 3);
    const f64 cylinder_mass = density * pi * cylinder_radius * cylinder_radius * cylinder_length;
    const f64 cylinder_across =
        cylinder_mass * (3.0 * cylinder_radius * cylinder_radius + cylinder_length * cylinder_length) / 12.0;
    const f64 cone_mass = density * pi * cone_radius * cone_radius * cone_height / 3.0;
    const f64 cone_across =
        cone_mass * (3.0 / 20.0 * cone_radius * cone_radius + 3.0 / 80.0 * cone_height * cone_height);

    // A fixed seed drops the same pile every time.
    std::mt19937 random(7);
    std::uniform_real_distribution<f64> unit(-1.0, 1.0);
    const auto tumbled = [&]() {
        return turn(pi * unit(random), Eigen::Vector3d(unit(random), unit(random), unit(random) + 1e-3));
    };

    // The upper layer sits over the lower one's gaps, so its bodies land on two or more below.
    constexpr int grid = 6;
    constexpr f64 spacing = 0.7;
    int index = 0;
    for (const auto &[height, shift] : {std::pair{0.5, 0.0}, std::pair{1.3, spacing / 2}}) {
        for (int i = 0; i < grid; ++i) {
            for (int j = 0; j < grid; ++j, ++index) {
                const Eigen::Vector3d center((i - (grid - 1) / 2.0) * spacing + shift,
                                             (j - (grid - 1) / 2.0) * spacing + shift, height);
                const Rigid place = pose(tumbled(), center);
                switch (index % 6) {
                case 0:
                    drop.rigid("cube", place, box_inertia(cube_size), geometry::Box3f(cube_size), cube);
                    break;
                case 1:
                    drop.rigid("slab", place, box_inertia(slab_size), geometry::Box3f(slab_size), slab);
                    break;
                case 2:
                    drop.rigid(
                        "sphere", place,
                        {sphere_mass, Eigen::Matrix3d::Identity() * 0.4 * sphere_mass * sphere_radius * sphere_radius},
                        geometry::Sphere3f(static_cast<f32>(sphere_radius)), sphere);
                    break;
                case 3:
                    drop.rigid("capsule", place, capsuleInertia(capsule_length, capsule_radius),
                               geometry::Capsule3f(capsule_length, capsule_radius), capsule);
                    break;
                case 4:
                    drop.rigid("cylinder", place,
                               {cylinder_mass, diagonal(cylinder_across, cylinder_across,
                                                        cylinder_mass * cylinder_radius * cylinder_radius / 2.0)},
                               geometry::Cylinderf(cylinder_length, cylinder_radius), cylinder);
                    break;
                default:
                    drop.rigid("cone", place,
                               {cone_mass,
                                diagonal(cone_across, 0.3 * cone_mass * cone_radius * cone_radius, cone_across),
                                Eigen::Vector3d(0, cone_height / 4, 0)},
                               cone_hull, cone);
                    break;
                }
            }
        }
    }

    // Light enough that the bodies they land on barely notice, so the pile still settles.
    constexpr int particle_grid = 10;
    for (int i = 0; i < particle_grid; ++i) {
        for (int j = 0; j < particle_grid; ++j) {
            drop.particle(Eigen::Vector3d((i - (particle_grid - 1) / 2.0) * 0.35,
                                          (j - (particle_grid - 1) / 2.0) * 0.35, 2.0 + 0.1 * unit(random)),
                          particle_radius, particle);
        }
    }

    // An articulation's root stays upright, as gravity acts along its -z, so its first link carries the tilt that makes
    // it land on one end and bend its joints.
    for (const f64 x : {-1.2, 1.2}) {
        spawnChain(drop, "chain", pose(turn(x * 0.4, Eigen::Vector3d::UnitZ()), Eigen::Vector3d(x - 0.8, 3.2, 1.0)),
                   turn(-0.5, Eigen::Vector3d::UnitY()) * turn(0.3, Eigen::Vector3d::UnitX()), link);
        spawnTable(drop, "table", pose(turn(x * 0.3, Eigen::Vector3d::UnitZ()), Eigen::Vector3d(x, -3.2, 0.8)),
                   turn(x * 0.35, Eigen::Vector3d::UnitY()) * turn(0.2, Eigen::Vector3d::UnitX()), table_top,
                   table_leg);
    }
    // One chain falls across the pile, touching rigid bodies and particles.
    spawnChain(drop, "chain", pose(turn(0.6, Eigen::Vector3d::UnitZ()), Eigen::Vector3d(-0.9, -0.3, 2.4)),
               turn(0.2, Eigen::Vector3d::UnitY()), link);
    return drop.finish();
}

DeformableScene spawnDeformableDemo(world::World &world, DeformableDemo demo, bool drawn) {
    switch (demo) {
    case DeformableDemo::Hammock:
        return spawnHammock(world, drawn);
    case DeformableDemo::StripCurtain:
        return spawnStripCurtain(world, drawn);
    case DeformableDemo::JellyCube:
        return spawnJellyCube(world, drawn);
    case DeformableDemo::Cable:
        break;
    }
    return spawnCable(world, drawn);
}

} // namespace vernon
