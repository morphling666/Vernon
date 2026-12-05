#include "asset/artifact.h"
#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "physics/deformable_pools.h"
#include "program/core/program_provider.h"

#include <gtest/gtest.h>

#include <filesystem>

#if defined(VERNON_PHYSICS_COOKED_ASSETS)

namespace vernon {
namespace physics {
namespace {

/// The hammock prefab's sheet: a 0.6 m square grid of 16 x 16 cells, its vertices row by row from (-0.3, -0.3).
constexpr u32 sheet_side = 17;
constexpr f64 frame = 1.0 / 60.0;

struct TestDevice {
    std::string name;
    backend::DeviceRole role;
    backend::DeviceBackend backend;
    std::string root;
    f64 tolerance;
};

void PrintTo(const TestDevice &device, std::ostream *out) { *out << device.name; }

std::vector<TestDevice> testDevices() {
    std::vector<TestDevice> devices{{"Cpu", backend::DeviceRole::Host, backend::DeviceBackend::Cpu, "builtin", 1e-12}};
#if defined(VERNON_COOKS_VULKAN_PROGRAMS)
    devices.push_back(
        {"Vulkan", backend::DeviceRole::Graphics, backend::DeviceBackend::Vulkan, "vulkan/builtin", 1e-6});
#endif
#if defined(VERNON_COOKS_DIRECTX_PROGRAMS)
    devices.push_back(
        {"DirectX", backend::DeviceRole::Graphics, backend::DeviceBackend::DirectX, "directx/builtin", 1e-6});
#endif
#if defined(VERNON_COOKS_METAL_PROGRAMS)
    devices.push_back({"Metal", backend::DeviceRole::Graphics, backend::DeviceBackend::Metal, "metal/builtin", 1e-6});
#endif
#if defined(VERNON_HAS_CUDA_RUNTIME)
    devices.push_back({"Cuda", backend::DeviceRole::Compute, backend::DeviceBackend::Cuda, "cuda/builtin", 1e-6});
#endif
    return devices;
}

class DeformablePoolsTest : public ::testing::TestWithParam<TestDevice> {
protected:
    void SetUp() override {
        const TestDevice &device = GetParam();
        if (device.role == backend::DeviceRole::Graphics) {
            backend::DevicePreference preference = backend::devicePreference();
            preference.backend = device.backend;
            auto initialized = backend::Runtime::initialize(preference);
            ASSERT_TRUE(initialized) << initialized.unwrap_err();
        }
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>();
        ASSERT_TRUE(asset::AssetService::init(std::move(config)));
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        const std::filesystem::path cooked(VERNON_PHYSICS_COOKED_ASSETS);
        ASSERT_TRUE(provider.unwrap().get().mount(cooked / device.root));
        auto tiers = DeformablePools::tiers(cooked / "builtin" / "physics" / "deformables", device.role);
        ASSERT_TRUE(tiers) << tiers.unwrap_err();
        tiers_ = std::move(tiers).unwrap();
        auto sheet = readArtifact<DerivedDeformableAsset>(cooked / "builtin_models" / "physics" / "prefabs" /
                                                          "hammock" / "derived" / "sheet.cooked.vderived");
        ASSERT_TRUE(sheet) << sheet.unwrap_err();
        sheet_ = asset::AssetHandle<DerivedDeformableAsset>(asset::AssetId("physics/prefabs/hammock/derived/sheet"),
                                                            std::make_shared<DerivedDeformableAsset>(sheet.unwrap()));
        ASSERT_EQ(sheet_->rest.size(), sheet_side * sheet_side);
    }

    void TearDown() override {
        asset::AssetService::destroy();
        if (backend::Runtime::initialized()) {
            backend::Runtime::shutdown();
        }
    }

    std::unique_ptr<DeformablePools> pools(bool recording = false) const {
        auto created = DeformablePools::create(tiers_, 1, GetParam().role, recording);
        EXPECT_TRUE(created) << created.unwrap_err();
        if (!created) {
            return nullptr;
        }
        std::unique_ptr<DeformablePools> pools = std::move(created).unwrap();
        EXPECT_TRUE(pools->setWorld(0, {0.0, 0.0, -9.81}, DeformableGround{}));
        return pools;
    }

    /// The sheet at `position`, its first row's two ends pinned to the world.
    DeformableSpawn sheet(const Eigen::Vector3d &position, bool self_contact = false) const {
        DeformableSpawn spawn;
        spawn.derived = sheet_;
        spawn.material.density = 200.0;
        spawn.material.elastic = ElasticSection{5e6, 0.3, 0.002};
        spawn.material.shell = ShellSection{0.001, 1e-5};
        spawn.position = position;
        spawn.drag = 1.0;
        spawn.holds.push_back({{0, sheet_side - 1}, none, 0.0});
        spawn.self_contact = self_contact;
        return spawn;
    }

    std::vector<DeformableTier> tiers_;
    asset::AssetHandle<DerivedDeformableAsset> sheet_;
};

TEST_P(DeformablePoolsTest, SpawnsAtItsPlaceAndFallsBetweenItsPins) {
    std::unique_ptr<DeformablePools> pools = this->pools();
    ASSERT_NE(pools, nullptr);
    const Eigen::Vector3d place(0.0, 0.0, 0.4);
    auto id = pools->spawn(0, sheet(place));
    ASSERT_TRUE(id) << id.unwrap_err();
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
    auto spawned = pools->positions(id.unwrap());
    ASSERT_TRUE(spawned) << spawned.unwrap_err();
    ASSERT_EQ(spawned.unwrap().size(), sheet_->rest.size());
    for (usize p = 0; p < sheet_->rest.size(); ++p) {
        EXPECT_LT((spawned.unwrap()[p] - (sheet_->rest[p] + place)).norm(), GetParam().tolerance) << "vertex " << p;
    }
    for (int k = 0; k < 20; ++k) {
        ASSERT_TRUE(pools->step(frame));
    }
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
    auto stepped = pools->positions(id.unwrap());
    ASSERT_TRUE(stepped) << stepped.unwrap_err();
    for (const Eigen::Vector3d &x : stepped.unwrap()) {
        ASSERT_TRUE(x.allFinite());
    }
    for (const u32 pinned : {0U, sheet_side - 1}) {
        EXPECT_LT((stepped.unwrap()[pinned] - spawned.unwrap()[pinned]).norm(), GetParam().tolerance);
    }
    const u32 middle = (sheet_side * sheet_side) / 2;
    EXPECT_LT(stepped.unwrap()[middle].z(), spawned.unwrap()[middle].z() - 0.01);
}

TEST_P(DeformablePoolsTest, DespawnGivesBackItsRowsAndBlock) {
    std::unique_ptr<DeformablePools> pools = this->pools();
    ASSERT_NE(pools, nullptr);
    auto first = pools->spawn(0, sheet({0.0, 0.0, 0.4}));
    ASSERT_TRUE(first) << first.unwrap_err();
    const u32 first_block = pools->block(first.unwrap())->second;
    ASSERT_TRUE(pools->despawn(first.unwrap()));
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
    EXPECT_FALSE(pools->block(first.unwrap()));
    EXPECT_FALSE(pools->despawn(first.unwrap()));
    auto again = pools->spawn(0, sheet({0.0, 0.0, 0.6}));
    ASSERT_TRUE(again) << again.unwrap_err();
    EXPECT_NE(again.unwrap(), first.unwrap());
    EXPECT_EQ(pools->block(again.unwrap())->second, first_block);
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
    ASSERT_TRUE(pools->step(frame));
    ASSERT_TRUE(pools->despawn(again.unwrap()));
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
}

TEST_P(DeformablePoolsTest, SelfContactMovesEveryDeformableToATierWithIt) {
    ASSERT_TRUE(DeformablePools::counts(sheet_->derivation, true).self_contact);
    std::unique_ptr<DeformablePools> pools = this->pools();
    ASSERT_NE(pools, nullptr);
    ASSERT_FALSE(pools->tier().selfContact());
    auto plain = pools->spawn(0, sheet({0.0, 0.0, 0.4}));
    ASSERT_TRUE(plain) << plain.unwrap_err();
    for (int k = 0; k < 5; ++k) {
        ASSERT_TRUE(pools->step(frame));
    }
    auto before = pools->positions(plain.unwrap());
    auto moving = pools->velocities(plain.unwrap());
    ASSERT_TRUE(before && moving);
    const usize tier = pools->tierIndex();
    auto colliding = pools->spawn(0, sheet({0.0, 0.0, 0.8}, true));
    ASSERT_TRUE(colliding) << colliding.unwrap_err();
    EXPECT_GT(pools->tierIndex(), tier);
    EXPECT_TRUE(pools->tier().selfContact());
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
    auto after = pools->positions(plain.unwrap());
    auto kept = pools->velocities(plain.unwrap());
    ASSERT_TRUE(after && kept);
    EXPECT_EQ(after.unwrap(), before.unwrap());
    EXPECT_EQ(kept.unwrap(), moving.unwrap());
    for (int k = 0; k < 5; ++k) {
        ASSERT_TRUE(pools->step(frame));
    }
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
}

TEST_P(DeformablePoolsTest, RejectsWhatTheTiersCannotHold) {
    std::unique_ptr<DeformablePools> pools = this->pools();
    ASSERT_NE(pools, nullptr);
    EXPECT_FALSE(pools->reserve(tiers_.back().worlds + 1));
    DeformableSpawn beyond = sheet({0.0, 0.0, 0.4});
    beyond.holds.push_back({{sheet_side * sheet_side}, none, 0.0});
    EXPECT_FALSE(pools->spawn(0, beyond));
    DeformableSpawn twice = sheet({0.0, 0.0, 0.4});
    twice.holds.push_back({{0}, none, 0.0});
    EXPECT_FALSE(pools->spawn(0, twice));
    DeformableSpawn to_slot = sheet({0.0, 0.0, 0.4});
    to_slot.holds.push_back({{1}, Option<u32>(0U), 0.0});
    EXPECT_FALSE(pools->spawn(0, to_slot));
    EXPECT_FALSE(pools->setPins(0, std::vector<i32>(pools->tier().colliders.colliders + 1, -1)));
    EXPECT_FALSE(pools->setPins(0, {0})) << "a pin names a shape the collider library holds";
    ColliderLibrary beyond_library;
    beyond_library.shared.resize(pools->tier().library + 1);
    EXPECT_FALSE(pools->setLibrary(std::move(beyond_library)));
    EXPECT_FALSE(pools->step(0.0));
    ASSERT_TRUE(pools->validate()) << pools->validate().unwrap_err();
}

TEST_P(DeformablePoolsTest, RecordsEveryInputInOrder) {
    std::unique_ptr<DeformablePools> pools = this->pools(true);
    ASSERT_NE(pools, nullptr);
    auto id = pools->spawn(0, sheet({0.0, 0.0, 0.4}));
    ASSERT_TRUE(id) << id.unwrap_err();
    ASSERT_TRUE(pools->step(frame));
    ASSERT_TRUE(pools->despawn(id.unwrap()));
    std::vector<std::string> ops;
    for (const nlohmann::json &event : pools->recording()) {
        ops.push_back(event.at("op").get<std::string>());
    }
    EXPECT_EQ(ops, (std::vector<std::string>{"pools", "world", "spawn", "step", "despawn"}));
    const nlohmann::json &spawned = pools->recording()[2];
    EXPECT_EQ(spawned.at("derived").get<std::string>(), "physics/prefabs/hammock/derived/sheet");
    EXPECT_EQ(spawned.at("holds").size(), 1U);
    EXPECT_TRUE(spawned.at("mass").is_null());
    EXPECT_GE(pools->recording()[3].at("substeps").get<u32>(), 1U);
}

INSTANTIATE_TEST_SUITE_P(Devices, DeformablePoolsTest, ::testing::ValuesIn(testDevices()),
                         [](const ::testing::TestParamInfo<TestDevice> &info) { return info.param.name; });

} // namespace
} // namespace physics
} // namespace vernon

#endif
