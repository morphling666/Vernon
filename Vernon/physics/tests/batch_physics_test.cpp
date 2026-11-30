#include "asset/asset_service.h"
#include "backends/runtime.h"
#include "physics/batch_physics.h"
#include "physics/physics_system.h"
#include "program/core/program_provider.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>

#if defined(VERNON_PHYSICS_COOKED_ASSETS)

namespace vernon {
namespace physics {
namespace {

class BatchPhysicsTest : public ::testing::Test {
protected:
    void SetUp() override {
        asset::AssetServiceConfig config;
        config.addProvider<program::ProgramProvider>();
        ASSERT_TRUE(asset::AssetService::init(std::move(config)));
        auto provider = asset::AssetService::provider<program::ProgramProvider>();
        ASSERT_TRUE(provider) << provider.unwrap_err();
        const std::filesystem::path builtin = std::filesystem::path(VERNON_PHYSICS_COOKED_ASSETS) / "builtin";
        ASSERT_TRUE(provider.unwrap().get().mount(builtin));
        auto tiers = WorldTiers::load(builtin / "physics" / "world_tiers.json", backend::DeviceRole::Host);
        ASSERT_TRUE(tiers) << tiers.unwrap_err();
        tier_ = tiers.unwrap().tiers.front();
        auto executable = BatchPhysics::program(tier_.program_id, backend::DeviceRole::Host);
        ASSERT_TRUE(executable) << executable.unwrap_err();
        executable_ = std::move(executable).unwrap();
    }

    void TearDown() override {
        executable_.reset();
        asset::AssetService::destroy();
    }

    std::vector<BatchStorageSpec> storages() const {
        auto specs = tierStorages({executable_.get()}, tier_, VERNON_DATA_F64);
        EXPECT_TRUE(specs) << specs.unwrap_err();
        return specs ? std::move(specs).unwrap() : std::vector<BatchStorageSpec>{};
    }

    std::vector<BatchProgram> steps() const { return {BatchProgram{"step", executable_}}; }

    static std::vector<std::pair<std::string, u32>> values() {
        return {{"body_rows", 0}, {"shape_rows", 0}, {"body_groups", 1}, {"tet_groups", 1}};
    }

    WorldTier tier_;
    std::shared_ptr<program::ProgramExecutable> executable_;
};

TEST_F(BatchPhysicsTest, BindsTheStoragesItIsGivenByTheStepsNames) {
    std::vector<BatchStorageSpec> specs = storages();
    specs.push_back(BatchStorageSpec{"not.read", VERNON_DATA_F64, {3}, {}});
    BatchHeader header;
    header.substeps = 2;
    auto created = BatchPhysics::create(steps(), header, std::move(specs), values());
    ASSERT_TRUE(created) << created.unwrap_err();
    BatchPhysics &batch = *created.unwrap();
    EXPECT_EQ(batch.substeps(), 2U);
    EXPECT_EQ(batch.find("not.read"), nullptr) << "a storage the Step does not read is not allocated";
    const BatchStorage *q = batch.find("state.q");
    ASSERT_NE(q, nullptr);
    EXPECT_EQ(q->shape, (std::vector<u64>{tier_.bodies, 7}));
    std::vector<f64> poses(usize{tier_.bodies} * 7, 0.0);
    poses[3 * 7] = 1.0;
    ASSERT_TRUE(batch.write("state.q", poses.data(), poses.size() * sizeof(f64)));
    auto read = batch.readReals("state.q");
    ASSERT_TRUE(read) << read.unwrap_err();
    EXPECT_EQ(read.unwrap(), poses);
    EXPECT_FALSE(batch.write("state.q", poses.data(), 3 * sizeof(f64))) << "a write holds exactly the storage's bytes";
    auto stepped = batch.step();
    EXPECT_TRUE(stepped) << stepped.unwrap_err();
}

TEST_F(BatchPhysicsTest, NamesWhatTheStepReadsAndIsNotGiven) {
    std::vector<BatchStorageSpec> specs = storages();
    specs.erase(std::remove_if(specs.begin(), specs.end(), [](const auto &spec) { return spec.name == "gravity"; }),
                specs.end());
    auto missing = BatchPhysics::create(steps(), {}, std::move(specs), values());
    ASSERT_FALSE(missing);
    EXPECT_NE(missing.unwrap_err().find("gravity"), std::string::npos) << missing.unwrap_err();

    auto unvalued = BatchPhysics::create(steps(), {}, storages(), {{"body_rows", 0}});
    ASSERT_FALSE(unvalued);
    EXPECT_NE(unvalued.unwrap_err().find("shape_rows"), std::string::npos) << unvalued.unwrap_err();
}

TEST_F(BatchPhysicsTest, RefusesAStorageOfAnotherTypeOrSize) {
    std::vector<BatchStorageSpec> specs = storages();
    for (BatchStorageSpec &spec : specs) {
        if (spec.name == "state.asleep") {
            spec.dtype = VERNON_DATA_F64;
        }
    }
    EXPECT_FALSE(BatchPhysics::create(steps(), {}, std::move(specs), values()));

    specs = storages();
    for (BatchStorageSpec &spec : specs) {
        if (spec.name == "settings") {
            spec.initial.assign(3, 0);
        }
    }
    EXPECT_FALSE(BatchPhysics::create(steps(), {}, std::move(specs), values()));
}

TEST_F(BatchPhysicsTest, ResizesAStorageOnlyAlongTheAxesItsProgramsLeaveDynamic) {
    auto created = BatchPhysics::create(steps(), {}, storages(), values());
    ASSERT_TRUE(created) << created.unwrap_err();
    BatchPhysics &batch = *created.unwrap();
    const u64 rows = u64{tier_.bodies} + 2;
    std::vector<f64> poses(rows * 7, 0.0);
    auto grown = batch.resize("state.q", {rows, 7}, poses.data(), poses.size() * sizeof(f64));
    ASSERT_TRUE(grown) << grown.unwrap_err();
    EXPECT_EQ(batch.find("state.q")->shape, (std::vector<u64>{rows, 7}));

    std::vector<f64> wide(rows * 8, 0.0);
    auto refused = batch.resize("state.q", {rows, 8}, wide.data(), wide.size() * sizeof(f64));
    ASSERT_FALSE(refused);
    EXPECT_NE(refused.unwrap_err().find("fixed extent 7"), std::string::npos) << refused.unwrap_err();
    EXPECT_EQ(batch.find("state.q")->shape, (std::vector<u64>{rows, 7})) << "a refused shape keeps the storage";
    EXPECT_FALSE(batch.resize("state.q", {rows * 7}, poses.data(), poses.size() * sizeof(f64))) << "the rank stays";
    EXPECT_FALSE(batch.resize("state.q", {rows, 7}, poses.data(), 3 * sizeof(f64)));
}

TEST_F(BatchPhysicsTest, RunsItsProgramsByNameOverOneSetOfStorages) {
    auto created = BatchPhysics::create({BatchProgram{"step", executable_}, BatchProgram{"again", executable_}}, {},
                                        storages(), values());
    ASSERT_TRUE(created) << created.unwrap_err();
    BatchPhysics &batch = *created.unwrap();
    std::vector<f64> poses(usize{tier_.bodies} * 7, 0.0);
    poses[3 * 7] = 1.0;
    ASSERT_TRUE(batch.writeReals("state.q", poses));
    auto ran = batch.run("again");
    ASSERT_TRUE(ran) << ran.unwrap_err();
    EXPECT_EQ(batch.readReals("state.q").unwrap(), poses) << "both Programs read the storage written once";
    auto valued = batch.setValue("body_groups", 2);
    EXPECT_TRUE(valued) << valued.unwrap_err();
    EXPECT_TRUE(batch.step());
    EXPECT_FALSE(batch.run("missing"));
    EXPECT_FALSE(batch.setValue("not_read", 1));
    EXPECT_FALSE(BatchPhysics::create({BatchProgram{"step", executable_}, BatchProgram{"step", executable_}}, {},
                                      storages(), values()))
        << "a batch names each Program once";
}

} // namespace
} // namespace physics
} // namespace vernon

#endif
