#include "scene/transform_hierarchy.h"
#include "world/world.h"

#include <gtest/gtest.h>

#include <map>
#include <string>
#include <utility>
#include <vector>

// Spike: `PlanetActor`'s bookkeeping on the world, to compare with `scene/planet_actor.cpp`. Terrain patches and site
// assets are stand-ins; what is ported is the tile diff, rebuilds, site ownership and anchor placement.
namespace vernon {
namespace {

using world::ChangeCursor;
using world::Entity;
using world::RelationPolicy;
using world::World;
using Rigid = utils::RigidTransform<f64, 3>;
using TileKey = std::pair<u32, u64>;

struct Tile {
    TileKey key;
    u32 version{};
};

/// A pose in planet (ECEF) coordinates; its `ParentFromLocal` is that pose in the anchor's east-north-up space.
struct PlanetPlacement {
    Eigen::Vector3d origin_ecef{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d axes_ecef{Eigen::Matrix3d::Identity()};
};

struct SiteOf {
    static constexpr RelationPolicy policy = RelationPolicy::Cascade;
    static constexpr bool acyclic = false;

    Entity tile;

    Entity target() const { return tile; }
};

struct SiteLabel {
    std::string label;
};

/// Not saved: the actor rebuilds it from the planet.
struct Transient {};

struct TileInput {
    u32 version{};
    Eigen::Vector3d origin_ecef;
    std::vector<std::pair<std::string, Eigen::Vector3d>> sites;
};

class SpikePlanetActor {
public:
    explicit SpikePlanetActor(World &world) : world_(world) {}
    SpikePlanetActor(const SpikePlanetActor &) = delete;
    SpikePlanetActor &operator=(const SpikePlanetActor &) = delete;
    ~SpikePlanetActor() {
        for (const auto &[key, tile] : tiles_) {
            world_.destroy(tile).expect("the actor's tiles stay alive");
        }
    }

    void update(const std::map<TileKey, TileInput> &selected, const Eigen::Vector3d &anchor_ecef,
                const Eigen::Matrix3d &enu_basis) {
        const bool moved = anchor_ecef != anchor_ecef_ || enu_basis != enu_basis_;
        anchor_ecef_ = anchor_ecef;
        enu_basis_ = enu_basis;
        for (auto at = tiles_.begin(); at != tiles_.end();) {
            if (selected.count(at->first) != 0) {
                ++at;
                continue;
            }
            world_.destroy(at->second).expect("the actor's tiles stay alive");
            at = tiles_.erase(at);
        }
        for (const auto &[key, input] : selected) {
            const auto [found, inserted] = tiles_.try_emplace(key);
            if (inserted) {
                found->second = world_.create();
                world_.emplace(found->second, Transient{}).expect("a new tile takes its tag");
            }
            if (inserted || world_.get<Tile>(found->second)->get().version != input.version) {
                build(found->second, key, input);
            }
        }
        if (moved) {
            world_.each<PlanetPlacement>(
                [this](Entity entity, const PlanetPlacement &placement) { place(entity, placement); });
        }
    }

    Option<Entity> tile(const TileKey &key) const {
        const auto found = tiles_.find(key);
        return found != tiles_.end() ? Option<Entity>(found->second) : none;
    }
    const std::vector<Entity> &sites(Entity tile) const { return world_.sources<SiteOf>(tile); }

private:
    void build(Entity tile, const TileKey &key, const TileInput &input) {
        world_.set(tile, Tile{key, input.version}).expect("a tile takes its key");
        spawn(tile, PlanetPlacement{input.origin_ecef});
        const std::vector<Entity> stale = sites(tile);
        for (const Entity site : stale) {
            world_.destroy(site).expect("a tile's sites stay alive");
        }
        for (const auto &[label, origin] : input.sites) {
            const Entity site = world_.create();
            world_.emplace(site, SiteOf{tile}).expect("a new site stands on its tile");
            world_.emplace(site, SiteLabel{label}).expect("a new site takes its label");
            world_.emplace(site, Transient{}).expect("a new site takes its tag");
            spawn(site, PlanetPlacement{origin});
        }
    }

    void spawn(Entity entity, PlanetPlacement placement) {
        place(entity, placement);
        world_.set(entity, std::move(placement)).expect("a placed entity takes its planet pose");
    }

    void place(Entity entity, const PlanetPlacement &placement) {
        const auto rotation = utils::Rotation<f64, 3>::from(enu_basis_.transpose() * placement.axes_ecef)
                                  .expect("planet axes and the anchor basis are orthonormal");
        const Rigid anchor_from_local =
            Rigid::from(rotation, enu_basis_.transpose() * (placement.origin_ecef - anchor_ecef_))
                .expect("a planet pose is finite");
        world_.set(entity, ParentFromLocal{{}, anchor_from_local}).expect("a placed entity takes a transform");
    }

    World &world_;
    Eigen::Vector3d anchor_ecef_{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d enu_basis_{Eigen::Matrix3d::Identity()};
    std::map<TileKey, Entity> tiles_;
};

Eigen::Vector3d translation(const World &world, Entity entity) {
    const SpaceTransform &parent_from_local = world.get<ParentFromLocal>(entity)->get().transform;
    return transformAs<Rigid>(parent_from_local).expect("planet placements are rigid").get().translation();
}

std::vector<std::string> labels(const World &world, const std::vector<Entity> &sites) {
    std::vector<std::string> names;
    for (const Entity site : sites) {
        names.push_back(world.get<SiteLabel>(site)->get().label);
    }
    return names;
}

void expectValid(const World &world) {
    auto valid = world.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

const Eigen::Vector3d anchor{0.0, 0.0, 1000.0};

TileInput tileAt(u32 version, f64 east, std::vector<std::string> sites) {
    TileInput input{version, anchor + Eigen::Vector3d(east, 0.0, 0.0), {}};
    for (usize at = 0; at < sites.size(); ++at) {
        input.sites.emplace_back(sites[at], input.origin_ecef + Eigen::Vector3d(0.0, static_cast<f64>(at + 1), 0.0));
    }
    return input;
}

TEST(PlanetActorSpikeTest, DeselectedTilesTakeTheirSitesWithThem) {
    World world({1});
    {
        SpikePlanetActor actor(world);
        actor.update({{{0, 1}, tileAt(1, 10.0, {"tree", "house"})}, {{0, 2}, tileAt(1, 20.0, {"rock"})}}, anchor,
                     Eigen::Matrix3d::Identity());
        const Entity first = *actor.tile({0, 1});
        EXPECT_EQ(labels(world, actor.sites(first)), (std::vector<std::string>{"tree", "house"}));
        EXPECT_EQ(world.size(), 5U);
        expectValid(world);

        const std::vector<Entity> sites = actor.sites(first);
        actor.update({{{0, 2}, tileAt(1, 20.0, {"rock"})}}, anchor, Eigen::Matrix3d::Identity());
        EXPECT_FALSE(actor.tile({0, 1}));
        EXPECT_FALSE(world.alive(first));
        for (const Entity site : sites) {
            EXPECT_FALSE(world.alive(site));
        }
        EXPECT_EQ(world.size(), 2U);
        expectValid(world);
    }
    EXPECT_EQ(world.size(), 0U);
    expectValid(world);
}

TEST(PlanetActorSpikeTest, ANewTileVersionRebuildsItsSitesInPlace) {
    World world({1});
    SpikePlanetActor actor(world);
    actor.update({{{0, 1}, tileAt(1, 10.0, {"tree"})}}, anchor, Eigen::Matrix3d::Identity());
    const Entity tile = *actor.tile({0, 1});
    const Entity old_site = actor.sites(tile).front();

    actor.update({{{0, 1}, tileAt(1, 10.0, {"tree"})}}, anchor, Eigen::Matrix3d::Identity());
    EXPECT_EQ(actor.sites(tile).front(), old_site);

    actor.update({{{0, 1}, tileAt(2, 10.0, {"rock", "plant"})}}, anchor, Eigen::Matrix3d::Identity());
    EXPECT_EQ(*actor.tile({0, 1}), tile);
    EXPECT_FALSE(world.alive(old_site));
    EXPECT_EQ(labels(world, actor.sites(tile)), (std::vector<std::string>{"rock", "plant"}));
    expectValid(world);
}

TEST(PlanetActorSpikeTest, MovingTheAnchorPlacesTilesAndSitesAnew) {
    World world({1});
    SpikePlanetActor actor(world);
    const std::map<TileKey, TileInput> selected{{{0, 1}, tileAt(1, 10.0, {"tree"})}};
    actor.update(selected, anchor, Eigen::Matrix3d::Identity());
    const Entity tile = *actor.tile({0, 1});
    const Entity site = actor.sites(tile).front();
    EXPECT_TRUE(translation(world, tile).isApprox(Eigen::Vector3d(10.0, 0.0, 0.0)));
    EXPECT_TRUE(translation(world, site).isApprox(Eigen::Vector3d(10.0, 1.0, 0.0)));

    ChangeCursor<ParentFromLocal> cursor = world.cursor<ParentFromLocal>();
    (void)world.changes(cursor);
    actor.update(selected, anchor + Eigen::Vector3d(4.0, 0.0, 0.0), Eigen::Matrix3d::Identity());
    EXPECT_TRUE(translation(world, tile).isApprox(Eigen::Vector3d(6.0, 0.0, 0.0)));
    EXPECT_TRUE(translation(world, site).isApprox(Eigen::Vector3d(6.0, 1.0, 0.0)));
    EXPECT_EQ(world.changes(cursor).changed.size(), 2U);

    actor.update(selected, anchor + Eigen::Vector3d(4.0, 0.0, 0.0), Eigen::Matrix3d::Identity());
    EXPECT_TRUE(world.changes(cursor).changed.empty());
    expectValid(world);
}

} // namespace
} // namespace vernon
