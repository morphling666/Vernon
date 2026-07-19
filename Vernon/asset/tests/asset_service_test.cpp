#include "asset/asset_service.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>

namespace vernon::asset {
namespace {

struct TestMeshAsset {
    i32 value{0};
};

struct TestAudioAsset {
    i32 value{0};
};

template <typename T> class MemoryProvider final : public TypedAssetProvider<T> {
public:
    explicit MemoryProvider(i32 value) : value_(value) {}

    Result<Unit, std::string> mount(const std::filesystem::path &) override {
        ++mount_count;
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

    i32 mount_count{0};

private:
    i32 value_;
    std::shared_ptr<T> resource_;
};

class AssetServiceTest : public testing::Test {
protected:
    void SetUp() override {
        AssetService::destroy();
        ASSERT_TRUE(AssetService::initHeadless());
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

TEST_F(AssetServiceTest, RegistersRuntimeProvidersAndReplaysMounts) {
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

TEST_F(AssetServiceTest, HandlesKeepResourcesAliveAcrossServiceShutdown) {
    ASSERT_TRUE(AssetService::registerProvider<TestMeshAsset>(std::make_unique<MemoryProvider<TestMeshAsset>>(31)));
    auto loaded = AssetService::load<TestMeshAsset>("mesh/persistent");
    ASSERT_TRUE(loaded);
    auto handle = std::move(loaded).unwrap();

    AssetService::destroy();
    EXPECT_FALSE(AssetService::initialized());
    EXPECT_EQ(handle->value, 31);

    EXPECT_TRUE(AssetService::initHeadless());
}

} // namespace
} // namespace vernon::asset
