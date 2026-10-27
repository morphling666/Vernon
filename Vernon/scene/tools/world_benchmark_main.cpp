#include "physics_engine/physics_traits.h"
#include "render/frame/cull_tree.h"
#include "render/frame/frame_view.h"
#include "scene/frame_inputs.h"
#include "scene/render_proxies.h"
#include "scene/transform_hierarchy.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

namespace {

using vernon::f64;
using vernon::usize;
using vernon::world::Entity;
using vernon::world::World;
using Clock = std::chrono::steady_clock;
using Rigid = vernon::utils::RigidTransform<f64, 3>;
using Rotation = vernon::utils::Rotation<f64, 3>;

constexpr usize children_per_root = 9;
constexpr usize collider_every = 4;

struct Scene {
    World world;
    std::vector<Entity> roots;
};

Rigid at(f64 x, f64 y, f64 z) { return Rigid::from(Rotation{}, Eigen::Vector3d(x, y, z)).unwrap(); }

void place(World &world, Entity entity, Entity parent, Rigid parent_from_local) {
    world.emplace(entity, vernon::ParentFromLocal{parent, std::move(parent_from_local)})
        .expect("a new entity is placed");
}

/// Roots with `children_per_root` children each, a collider on every `collider_every`th entity, one camera and one sun,
/// under the derivations the editor adds.
void build(Scene &scene, usize entities) {
    World &world = scene.world;
    world.addDerivation<vernon::TransformHierarchy>();
    world.addDerivation<vernon::RenderProxies>();
    usize made = 0;
    const auto collide = [&](Entity entity) {
        if (made++ % collider_every == 0) {
            world.emplace(entity, vernon::physics::Collider{vernon::geometry::Sphere3f(0.5F), {}})
                .expect("a new entity takes a collider");
        }
    };
    const usize root_count = entities / (children_per_root + 1);
    for (usize root = 0; root < root_count; ++root) {
        const Entity parent = world.create();
        place(world, parent, {}, at(static_cast<f64>(root), 0.0, 0.0));
        collide(parent);
        scene.roots.push_back(parent);
        for (usize child = 0; child < children_per_root; ++child) {
            const Entity entity = world.create();
            place(world, entity, parent, at(0.0, static_cast<f64>(child), 0.0));
            collide(entity);
        }
    }
    const Entity camera = world.create();
    place(world, camera, {}, at(0.0, -10.0, 2.0));
    world.emplace(camera, vernon::CameraLens{}).expect("a new entity takes a lens");
    const Entity sun = world.create();
    place(world, sun, {}, at(0.0, 0.0, 100.0));
    world.emplace(sun, vernon::Sunlight{}).expect("a new entity takes a sunlight");
}

struct Timings {
    f64 move{};
    f64 views{};
    f64 suns{};
    f64 cameras{};
    f64 colliders{};
    f64 iterate{};
};

f64 since(Clock::time_point &start) {
    const Clock::time_point now = Clock::now();
    const f64 elapsed = std::chrono::duration<f64, std::micro>(now - start).count();
    start = now;
    return elapsed;
}

/// One frame: moves `movers` roots and their subtrees, then reads the world the way a frame does.
void frame(Scene &scene, usize movers, f64 time, Timings &timings) {
    World &world = scene.world;
    Clock::time_point start = Clock::now();
    for (usize root = 0; root < movers; ++root) {
        world.set(scene.roots[root], vernon::ParentFromLocal{{}, at(static_cast<f64>(root), time, 0.0)})
            .expect("a root moves");
    }
    timings.move += since(start);
    world.refreshDerivations();
    timings.views += since(start);
    vernon::frameLighting(world).expect("the world has one sun");
    timings.suns += since(start);
    usize cameras = 0;
    vernon::Camera::each(world, [&](const vernon::Camera &) { ++cameras; });
    timings.cameras += since(start);
    usize colliders = 0;
    vernon::physics::PlacedCollider::each(world, [&](const vernon::physics::PlacedCollider &) { ++colliders; });
    timings.colliders += since(start);
    f64 sum = 0.0;
    world.each<vernon::WorldFromLocal>([&](Entity, const vernon::WorldFromLocal &) { sum += 1.0; });
    timings.iterate += since(start);
    if (cameras != 1 || sum == 0.0 || colliders == 0) {
        std::fprintf(stderr, "the frame found %zu cameras and %zu colliders\n", cameras, colliders);
        std::exit(1);
    }
}

void report(const char *name, const Timings &timings, usize frames) {
    const f64 n = static_cast<f64>(frames);
    const f64 total =
        timings.move + timings.views + timings.suns + timings.cameras + timings.colliders + timings.iterate;
    std::printf("%-8s total %9.1f us | move %8.1f  views %8.1f  suns %8.1f  cameras %8.1f  colliders %8.1f  "
                "iterate %8.1f\n",
                name, total / n, timings.move / n, timings.views / n, timings.suns / n, timings.cameras / n,
                timings.colliders / n, timings.iterate / n);
}

using vernon::f32;
using vernon::u32;
using vernon::u64;
using vernon::u8;
using vernon::geometry::AxisAlignedBound3d;
using vernon::geometry::Frustum3d;
using vernon::render::CullLists;
using vernon::render::CullStats;
using vernon::render::CullTree;
using vernon::render::CullVolume;

constexpr u8 drawn = 1;
constexpr u8 casts_shadows = 2;

struct CullScene {
    const char *name{};
    std::vector<CullTree::Entry> entries;
    std::vector<CullVolume> volumes;
    /// Entries [0, movers) take a random step every frame.
    usize movers{};
};

Eigen::Vector3d perpendicular(const Eigen::Vector3d &direction) {
    const Eigen::Vector3d hint = std::abs(direction.z()) < 0.9 ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
    return direction.cross(hint).normalized();
}

/// A 16:9 camera at `eye` looking at `target`, testing drawn entries.
CullVolume viewVolume(const Eigen::Vector3d &eye, const Eigen::Vector3d &target, f32 z_far) {
    const Eigen::Vector3d forward = (target - eye).normalized();
    const Eigen::Vector3d right = perpendicular(forward);
    const Eigen::Vector3d up = right.cross(forward);
    Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
    view.block<1, 3>(0, 0) = right.cast<f32>().transpose();
    view.block<1, 3>(1, 0) = up.cast<f32>().transpose();
    view.block<1, 3>(2, 0) = -forward.cast<f32>().transpose();
    const Eigen::Matrix4f view_projection = vernon::render::perspective(1.0F, 16.0F / 9.0F, 0.1F, z_far) * view;
    return {Frustum3d::fromViewProjection(view_projection.cast<f64>()).translated(eye), drawn};
}

/// The casters of a cascade around `center` for light travelling along `light`: the box of half-width `radius` across
/// the light, stretched `caster_distance` toward it.
CullVolume casterVolume(const Eigen::Vector3d &center, const Eigen::Vector3d &light, f64 radius, f64 caster_distance) {
    const Eigen::Vector3d right = perpendicular(light);
    const Eigen::Vector3d up = light.cross(right);
    CullVolume volume;
    volume.classes = casts_shadows;
    // the inward normals of the box's faces, each face `offsets` from the center
    const std::array<Eigen::Vector3d, 6> normals{right, -right, up, -up, -light, light};
    const std::array<f64, 6> offsets{radius, radius, radius, radius, radius, radius + caster_distance};
    for (usize plane = 0; plane < 6; ++plane) {
        volume.frustum.planes[plane] =
            vernon::geometry::PlaneSurface3d(center - (normals[plane] * offsets[plane]), -normals[plane]);
    }
    return volume;
}

/// The view and four cascades splitting its first `shadow_range` meters.
std::vector<CullVolume> viewAndCascades(const Eigen::Vector3d &eye, const Eigen::Vector3d &target, f32 z_far,
                                        f64 shadow_range) {
    const Eigen::Vector3d light = Eigen::Vector3d(0.3, 0.4, -0.866).normalized();
    const Eigen::Vector3d forward = (target - eye).normalized();
    std::vector<CullVolume> volumes{viewVolume(eye, target, z_far)};
    for (const f64 split : {0.06, 0.15, 0.4, 1.0}) {
        const f64 radius = 0.5 * split * shadow_range;
        volumes.push_back(casterVolume(eye + (forward * radius), light, radius, 4.0 * radius));
    }
    return volumes;
}

AxisAlignedBound3d box(std::mt19937 &random, const Eigen::Vector3d &center, f64 small, f64 large) {
    const f64 size = std::uniform_real_distribution<f64>(small, large)(random);
    return AxisAlignedBound3d::fromCenter(center, Eigen::Vector3d(size, 0.7 * size, 1.3 * size));
}

std::vector<CullScene> cullScenes() {
    std::mt19937 random(11);
    std::uniform_real_distribution<f64> unit(0.0, 1.0);
    std::vector<CullScene> scenes;
    {
        CullScene scene{"boxes1k"};
        for (u32 id = 0; id < 1000; ++id) {
            const Eigen::Vector3d center(3.0 * (id % 10), 3.0 * ((id / 10) % 10), 3.0 * (id / 100));
            scene.entries.push_back(
                {id, AxisAlignedBound3d::fromCenter(center, Eigen::Vector3d::Constant(0.5)), drawn | casts_shadows});
        }
        scene.volumes = viewAndCascades({-10.0, -12.0, 15.0}, {13.5, 13.5, 13.5}, 200.0F, 80.0);
        scenes.push_back(std::move(scene));
    }
    {
        CullScene scene{"scatter100k"};
        for (u32 id = 0; id < 100000; ++id) {
            const Eigen::Vector3d center(2000.0 * unit(random) - 1000.0, 2000.0 * unit(random) - 1000.0,
                                         3.0 * unit(random));
            scene.entries.push_back({id, box(random, center, 0.3, 2.0), drawn | casts_shadows});
        }
        scene.volumes = viewAndCascades({0.0, 0.0, 2.0}, {100.0, 10.0, 0.0}, 1000.0F, 500.0);
        scenes.push_back(std::move(scene));
    }
    {
        CullScene scene{"planet1m"};
        constexpr f64 planet_radius = 6371000.0;
        std::normal_distribution<f64> normal;
        for (u32 id = 0; id < 1000000; ++id) {
            const Eigen::Vector3d up = Eigen::Vector3d(normal(random), normal(random), normal(random)).normalized();
            scene.entries.push_back(
                {id, box(random, up * (planet_radius + (50.0 * unit(random))), 1.0, 5.0), drawn | casts_shadows});
        }
        const Eigen::Vector3d nadir = Eigen::Vector3d(1.0, 0.2, 0.1).normalized() * planet_radius;
        const Eigen::Vector3d eye = nadir * ((planet_radius + 400000.0) / planet_radius);
        scene.volumes = viewAndCascades(eye, nadir + perpendicular(nadir) * 300000.0, 3.0e6F, 2.0e6);
        scenes.push_back(std::move(scene));
    }
    {
        CullScene scene{"robots200"};
        for (u32 id = 0; id < 10200; ++id) {
            const Eigen::Vector3d center(400.0 * unit(random) - 200.0, 400.0 * unit(random) - 200.0,
                                         id < 200 ? 0.5 : 3.0 * unit(random));
            scene.entries.push_back({id, box(random, center, 0.3, 2.0), drawn | casts_shadows});
        }
        scene.volumes = viewAndCascades({0.0, -150.0, 20.0}, {0.0, 0.0, 0.0}, 600.0F, 300.0);
        scene.movers = 200;
        scenes.push_back(std::move(scene));
    }
    return scenes;
}

/// Mean microseconds per cull over at least a quarter second, with the last cull's lists and stats.
template <typename Cull> f64 timeCull(const Cull &cull, CullLists &visible, CullStats &stats) {
    usize iterations = 0;
    f64 elapsed = 0.0;
    while (iterations < 3 || elapsed < 250000.0) {
        for (auto &list : visible) {
            list.clear();
        }
        Clock::time_point start = Clock::now();
        stats = cull().expect("the scene has at most max_cull_volumes volumes");
        elapsed += since(start);
        ++iterations;
    }
    return elapsed / static_cast<f64>(iterations);
}

usize listed(const CullLists &visible) {
    usize total = 0;
    for (const auto &list : visible) {
        total += list.size();
    }
    return total;
}

/// Times CullTree builds, culls of a view and four cascades against the flat baseline, and moving entries.
void cullBenchmark() {
    for (CullScene &scene : cullScenes()) {
        Clock::time_point start = Clock::now();
        CullTree tree;
        tree.build(scene.entries);
        const f64 build_us = since(start);
        CullLists visible;
        CullStats tree_stats;
        const f64 tree_us = timeCull([&] { return tree.cull(scene.volumes, visible); }, visible, tree_stats);
        const usize tree_listed = listed(visible);
        const usize in_view = visible[0].size();
        CullStats flat_stats;
        const f64 flat_us = timeCull([&] { return tree.cullFlat(scene.volumes, visible); }, visible, flat_stats);
        std::printf("%-12s %8zu entries, build %8.1f ms | cull %9.1f us (%9llu branch + %9llu leaf lanes, %8llu "
                    "accepted) | flat %9.1f us (%9llu lanes) | %zu in view, %zu listed (flat %zu)\n",
                    scene.name, scene.entries.size(), build_us / 1000.0, tree_us,
                    static_cast<unsigned long long>(tree_stats.branch_lanes_tested),
                    static_cast<unsigned long long>(tree_stats.leaf_lanes_tested),
                    static_cast<unsigned long long>(tree_stats.entries_accepted), flat_us,
                    static_cast<unsigned long long>(flat_stats.leaf_lanes_tested), in_view, tree_listed,
                    listed(visible));
        if (scene.movers == 0) {
            continue;
        }
        std::mt19937 random(5);
        std::normal_distribution<f64> step(0.0, 0.1);
        constexpr usize frames = 500;
        f64 move_us = 0.0;
        f64 cull_us = 0.0;
        for (usize frame = 0; frame < frames; ++frame) {
            start = Clock::now();
            for (u32 id = 0; id < scene.movers; ++id) {
                AxisAlignedBound3d &bounds = scene.entries[id].bounds;
                const Eigen::Vector3d offset(step(random), step(random), 0.0);
                bounds = AxisAlignedBound3d(bounds.minVertex() + offset, bounds.maxVertex() + offset);
                tree.move(id, bounds);
            }
            move_us += since(start);
            for (auto &list : visible) {
                list.clear();
            }
            tree.cull(scene.volumes, visible).expect("the scene has at most max_cull_volumes volumes");
            cull_us += since(start);
        }
        tree.validate().expect("moves keep the cull tree valid");
        std::printf("%-12s %zu movers over %zu frames: move %.1f us, cull %.1f us per frame\n", scene.name,
                    scene.movers, frames, move_us / frames, cull_us / frames);
    }
}

} // namespace

/// Times the world's per-frame work over a transform hierarchy: `world_benchmark [entities] [frames] [moving percent]`,
/// or the culling of scenes against the flat baseline: `world_benchmark cull`.
int main(int argc, char **argv) {
    if (argc > 1 && std::string(argv[1]) == "cull") {
        cullBenchmark();
        return 0;
    }
    const usize entities = argc > 1 ? std::stoul(argv[1]) : 20000;
    const usize frames = argc > 2 ? std::stoul(argv[2]) : 200;
    const usize moving_percent = argc > 3 ? std::stoul(argv[3]) : 10;
    Scene scene;
    Clock::time_point start = Clock::now();
    build(scene, entities);
    Timings warm;
    frame(scene, 0, 0.0, warm);
    std::printf("%zu entities, %zu frames, %zu%% of roots moving; built and warmed in %.1f ms\n", scene.world.size(),
                frames, moving_percent, since(start) / 1000.0);
    const usize movers = scene.roots.size() * moving_percent / 100;
    Timings moving;
    Timings still;
    for (usize at = 0; at < frames; ++at) {
        frame(scene, movers, static_cast<f64>(at + 1), moving);
        frame(scene, 0, 0.0, still);
    }
    report("moving", moving, frames);
    report("still", still, frames);
    return 0;
}
