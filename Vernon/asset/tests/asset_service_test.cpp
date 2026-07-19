#include "asset/asset_service.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace vernon::asset {
namespace {

struct TestMeshAsset {
    i32 value{0};
};

struct TestAudioAsset {
    i32 value{0};
};

struct ProviderLifecycle {
    i32 initialize_count{0};
    i32 clear_count{0};
    i32 shutdown_count{0};
    std::vector<std::string> events;
};

template <typename T> class MemoryProvider final : public TypedAssetProvider<T> {
public:
    explicit MemoryProvider(i32 value, std::shared_ptr<ProviderLifecycle> lifecycle = {}, std::string label = {},
                            bool fail_initialize = false, bool fail_mount = false)
        : value_(value), lifecycle_(std::move(lifecycle)), label_(std::move(label)), fail_initialize_(fail_initialize),
          fail_mount_(fail_mount) {}

    Result<Unit, std::string> initialize() override {
        if (lifecycle_ != nullptr) {
            ++lifecycle_->initialize_count;
            lifecycle_->events.push_back("initialize:" + label_);
        }
        if (fail_initialize_) {
            return Err("Provider initialization failed");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> mount(const std::filesystem::path &) override {
        ++mount_count;
        if (lifecycle_ != nullptr) {
            lifecycle_->events.push_back("mount:" + label_);
        }
        if (fail_mount_) {
            return Err("Provider mount failed");
        }
        return Ok(unit);
    }

    Result<AssetHandle<T>, std::string> load(const AssetId &id, const AssetLoadOptions &) override {
        if (resource_ == nullptr) {
            resource_ = std::make_shared<T>();
            resource_->value = value_;
        }
        return Ok(AssetHandle<T>(id, resource_, static_cast<u64>(value_)));
    }

    Result<Unit, std::string> validate() const override { return Ok(unit); }

    void clear() override {
        if (lifecycle_ != nullptr) {
            ++lifecycle_->clear_count;
        }
        resource_.reset();
    }

    void shutdown() override {
        if (lifecycle_ != nullptr) {
            ++lifecycle_->shutdown_count;
            lifecycle_->events.push_back("shutdown:" + label_);
        }
    }

    i32 mount_count{0};

private:
    i32 value_;
    std::shared_ptr<ProviderLifecycle> lifecycle_;
    std::string label_;
    bool fail_initialize_;
    bool fail_mount_;
    std::shared_ptr<T> resource_;
};

class AssetServiceTest : public testing::Test {
protected:
    void SetUp() override {
        AssetService::destroy();
        ASSERT_TRUE(AssetService::init());
        root_ = std::filesystem::temp_directory_path() / "vernon_asset_service_test";
        std::filesystem::remove_all(root_);
        std::filesystem::create_directories(root_);
    }

    void TearDown() override {
        AssetService::destroy();
        std::filesystem::remove_all(root_);
    }

    std::filesystem::path root_;
};

TEST_F(AssetServiceTest, RegistersProvidersAndReplaysMounts) {
    ASSERT_TRUE(AssetService::mount(root_));
    auto provider = std::make_unique<MemoryProvider<TestMeshAsset>>(7);
    auto *provider_ptr = provider.get();
    ASSERT_TRUE(AssetService::registerProvider<TestMeshAsset>(std::move(provider)));
    EXPECT_EQ(provider_ptr->mount_count, 1);

    auto first = AssetService::load<TestMeshAsset>("mesh/test");
    auto second = AssetService::load<TestMeshAsset>("mesh/test");
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    EXPECT_EQ(first.unwrap().shared(), second.unwrap().shared());
    EXPECT_EQ(first.unwrap()->value, 7);
}

TEST_F(AssetServiceTest, IsolatesIdsByAssetType) {
    ASSERT_TRUE(AssetService::registerProvider<TestMeshAsset>(std::make_unique<MemoryProvider<TestMeshAsset>>(11)));
    ASSERT_TRUE(AssetService::registerProvider<TestAudioAsset>(std::make_unique<MemoryProvider<TestAudioAsset>>(23)));

    auto mesh = AssetService::load<TestMeshAsset>("shared/id");
    auto audio = AssetService::load<TestAudioAsset>("shared/id");
    ASSERT_TRUE(mesh);
    ASSERT_TRUE(audio);
    EXPECT_EQ(mesh.unwrap()->value, 11);
    EXPECT_EQ(audio.unwrap()->value, 23);
}

TEST_F(AssetServiceTest, RejectsDuplicateAndUnregisteredProviders) {
    ASSERT_TRUE(AssetService::registerProvider<TestMeshAsset>(std::make_unique<MemoryProvider<TestMeshAsset>>(1)));
    EXPECT_FALSE(AssetService::registerProvider<TestMeshAsset>(std::make_unique<MemoryProvider<TestMeshAsset>>(2)));
    EXPECT_FALSE(AssetService::load<TestAudioAsset>("missing/type"));
}

TEST_F(AssetServiceTest, RunsProviderLifecycleHooks) {
    auto lifecycle = std::make_shared<ProviderLifecycle>();
    ASSERT_TRUE(
        AssetService::registerProvider<TestMeshAsset>(std::make_unique<MemoryProvider<TestMeshAsset>>(1, lifecycle)));
    EXPECT_EQ(lifecycle->initialize_count, 1);

    ASSERT_TRUE(AssetService::clear<TestMeshAsset>());
    EXPECT_EQ(lifecycle->clear_count, 1);

    AssetService::destroy();
    EXPECT_EQ(lifecycle->shutdown_count, 1);
}

TEST_F(AssetServiceTest, HandlesKeepResourcesAliveAcrossServiceShutdown) {
    ASSERT_TRUE(AssetService::registerProvider<TestMeshAsset>(std::make_unique<MemoryProvider<TestMeshAsset>>(31)));
    auto loaded = AssetService::load<TestMeshAsset>("mesh/persistent");
    ASSERT_TRUE(loaded);
    auto handle = std::move(loaded).unwrap();

    AssetService::destroy();
    EXPECT_FALSE(AssetService::initialized());
    EXPECT_EQ(handle->value, 31);

    EXPECT_TRUE(AssetService::init());
}

TEST_F(AssetServiceTest, ConfigInitializesProvidersInOrderThenMountsAndSupportsConcreteQuery) {
    AssetService::destroy();
    auto lifecycle = std::make_shared<ProviderLifecycle>();
    AssetServiceConfig config;
    config.addProvider<MemoryProvider<TestMeshAsset>>(7, lifecycle, "mesh");
    config.addProvider<MemoryProvider<TestAudioAsset>>(9, lifecycle, "audio");
    config.mounts.push_back(root_);

    ASSERT_TRUE(AssetService::init(std::move(config)));
    EXPECT_EQ(lifecycle->events,
              (std::vector<std::string>{"initialize:mesh", "initialize:audio", "mount:mesh", "mount:audio"}));
    EXPECT_EQ(AssetService::mountCount(), 1);

    auto provider = AssetService::provider<MemoryProvider<TestMeshAsset>>();
    ASSERT_TRUE(provider);
    EXPECT_EQ(provider.unwrap().get().mount_count, 1);
}

TEST_F(AssetServiceTest, ConfigFailureShutsDownAllInitializedProvidersAndResetsService) {
    AssetService::destroy();
    auto lifecycle = std::make_shared<ProviderLifecycle>();
    AssetServiceConfig config;
    config.addProvider<MemoryProvider<TestMeshAsset>>(7, lifecycle, "mesh");
    config.addProvider<MemoryProvider<TestAudioAsset>>(9, lifecycle, "audio", false, true);
    config.mounts.push_back(root_);

    auto initialized = AssetService::init(std::move(config));
    ASSERT_FALSE(initialized);
    EXPECT_FALSE(AssetService::initialized());
    EXPECT_EQ(lifecycle->events, (std::vector<std::string>{"initialize:mesh", "initialize:audio", "mount:mesh",
                                                           "mount:audio", "shutdown:audio", "shutdown:mesh"}));
}

TEST_F(AssetServiceTest, ClearWithoutTypeClearsEveryProvider) {
    auto mesh_lifecycle = std::make_shared<ProviderLifecycle>();
    auto audio_lifecycle = std::make_shared<ProviderLifecycle>();
    ASSERT_TRUE(AssetService::registerProvider<TestMeshAsset>(
        std::make_unique<MemoryProvider<TestMeshAsset>>(1, mesh_lifecycle)));
    ASSERT_TRUE(AssetService::registerProvider<TestAudioAsset>(
        std::make_unique<MemoryProvider<TestAudioAsset>>(2, audio_lifecycle)));

    ASSERT_TRUE(AssetService::clear());
    EXPECT_EQ(mesh_lifecycle->clear_count, 1);
    EXPECT_EQ(audio_lifecycle->clear_count, 1);
}

} // namespace
} // namespace vernon::asset
