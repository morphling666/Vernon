#include "physics_engine/physics_traits.h"
#include "scene/frame_inputs.h"
#include "scene/render_proxies.h"
#include "scene/transform_hierarchy.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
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

} // namespace

/// Times the world's per-frame work over a transform hierarchy: `world_benchmark [entities] [frames] [moving percent]`.
int main(int argc, char **argv) {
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
