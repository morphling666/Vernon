#include "api/api_runtime.h"
#include "api/generated/vernon_api.h"
#include "api/generated/vernon_api_cpp.h"
#include "api/transform_abi.h"
#include "env.h"
#include "testing/common.h"
#include "world/schedule.h"

#include <gtest/gtest.h>

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::api {
namespace {

std::string lastErrorMessage() {
    u64 size = 0;
    const VernonEngineStatus probed = vernon_engine_v0_last_error(nullptr, 0, &size);
    EXPECT_TRUE(probed == VERNON_ENGINE_STATUS_OK || probed == VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL);
    std::string message(size, '\0');
    EXPECT_EQ(vernon_engine_v0_last_error(message.data(), message.size(), &size), VERNON_ENGINE_STATUS_OK);
    return message;
}

#define EXPECT_STATUS(call, status) EXPECT_EQ((call), (status)) << lastErrorMessage()
#define ASSERT_OK(call) ASSERT_EQ((call), VERNON_ENGINE_STATUS_OK) << lastErrorMessage()

bool contains(std::string_view text, std::string_view part) { return text.find(part) != std::string_view::npos; }

VernonEngineTransform translation(f64 x, f64 y, f64 z) {
    VernonEngineTransform transform{};
    transform.kind = VERNON_ENGINE_TRANSFORM_KIND_RIGID;
    transform.rotation = toC(Eigen::Matrix3d::Identity().eval());
    transform.translation = VernonEngineVec3d{x, y, z};
    return transform;
}

class ApiWorldTest : public testing::Test {
protected:
    void SetUp() override { ASSERT_OK(vernon_engine_v0_world_create(&world_)); }

    void TearDown() override { EXPECT_STATUS(vernon_engine_v0_world_destroy(world_), VERNON_ENGINE_STATUS_OK); }

    VernonEngineEntity create() {
        VernonEngineEntity entity{};
        EXPECT_STATUS(vernon_engine_v0_entity_create(world_, &entity), VERNON_ENGINE_STATUS_OK);
        return entity;
    }

    bool alive(VernonEngineEntity entity) {
        bool result = false;
        EXPECT_STATUS(vernon_engine_v0_entity_alive(world_, entity, &result), VERNON_ENGINE_STATUS_OK);
        return result;
    }

    VernonEngineEntity spawn(std::string_view name, VernonEngineEntity parent,
                             const VernonEngineTransform &parent_from_local) {
        VernonEngineEntity entity{};
        EXPECT_STATUS(vernon_engine_v0_spawn_part(world_, toC(name), parent, &parent_from_local, &entity),
                      VERNON_ENGINE_STATUS_OK);
        return entity;
    }

    VernonEngineWorld world_{};
};

TEST(HandleTableTest, StaleHandlesNameNoObject) {
    HandleTable<int> table("Number");
    const u64 first = table.insert(std::make_unique<int>(1), 0);
    const u64 second = table.insert(std::make_unique<int>(2), first);
    EXPECT_NE(first, 0U);
    EXPECT_EQ(table.find(second, "number").unwrap().get(), 2);

    EXPECT_TRUE(table.erase(first));
    EXPECT_FALSE(table.erase(first));
    auto stale = table.find(first, "number");
    ASSERT_FALSE(stale);
    EXPECT_EQ(stale.unwrap_err().status, VERNON_ENGINE_STATUS_INVALID_HANDLE);
    EXPECT_TRUE(contains(stale.unwrap_err().message, "number: Number"));

    // The freed slot is reused under a new generation, so the stale handle stays dead.
    const u64 third = table.insert(std::make_unique<int>(3), 0);
    EXPECT_EQ(third & 0xFFFFFFFFULL, first & 0xFFFFFFFFULL);
    EXPECT_NE(third, first);
    EXPECT_FALSE(table.find(first, "number"));
    EXPECT_TRUE(table.validate()) << table.validate().unwrap_err();

    table.eraseChildren(first);
    EXPECT_FALSE(table.find(second, "number"));
    EXPECT_EQ(table.find(third, "number").unwrap().get(), 3);
    table.clear();
    EXPECT_EQ(table.size(), 0U);
    EXPECT_TRUE(table.validate()) << table.validate().unwrap_err();
}

TEST(ApiTest, ADestroyedWorldIsAnInvalidHandle) {
    VernonEngineWorld world{};
    ASSERT_OK(vernon_engine_v0_world_create(&world));
    ASSERT_OK(vernon_engine_v0_world_destroy(world));
    VernonEngineEntity entity{};
    EXPECT_EQ(vernon_engine_v0_entity_create(world, &entity), VERNON_ENGINE_STATUS_INVALID_HANDLE);
    EXPECT_TRUE(contains(lastErrorMessage(), "world: World")) << lastErrorMessage();
    EXPECT_EQ(vernon_engine_v0_world_destroy(world), VERNON_ENGINE_STATUS_INVALID_HANDLE);
    EXPECT_EQ(vernon_engine_v0_entity_create(VernonEngineWorld{0}, &entity), VERNON_ENGINE_STATUS_INVALID_HANDLE);
    EXPECT_EQ(vernon_engine_v0_world_create(nullptr), VERNON_ENGINE_STATUS_INVALID_ARGUMENT);
    EXPECT_EQ(lastErrorMessage(), "out is null");
}

TEST_F(ApiWorldTest, EntitiesKeepTheirIds) {
    const VernonEngineEntity entity = create();
    EXPECT_NE(entity.bits, 0U);
    EXPECT_TRUE(alive(entity));
    u64 id = 0;
    ASSERT_OK(vernon_engine_v0_entity_id(world_, entity, &id));
    EXPECT_NE(id, 0U);
    VernonEngineEntity found{};
    ASSERT_OK(vernon_engine_v0_entity_find(world_, id, &found));
    EXPECT_EQ(found.bits, entity.bits);

    ASSERT_OK(vernon_engine_v0_entity_destroy(world_, entity));
    EXPECT_FALSE(alive(entity));
    EXPECT_EQ(vernon_engine_v0_entity_id(world_, entity, &id), VERNON_ENGINE_STATUS_FAILED);
    EXPECT_TRUE(contains(lastErrorMessage(), "is not alive")) << lastErrorMessage();
    ASSERT_OK(vernon_engine_v0_entity_find(world_, id, &found));
    EXPECT_EQ(found.bits, 0U);
    EXPECT_FALSE(alive(VernonEngineEntity{0}));
}

TEST_F(ApiWorldTest, StringResultsRetryWithTheSizeStored) {
    const VernonEngineEntity entity = create();
    ASSERT_OK(vernon_engine_v0_name_set_value(world_, entity, toC("camera")));
    u64 size = 0;
    EXPECT_EQ(vernon_engine_v0_name_get_value(world_, entity, nullptr, 0, &size),
              VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL);
    EXPECT_EQ(size, 6U);
    std::string name(size, '\0');
    ASSERT_OK(vernon_engine_v0_name_get_value(world_, entity, name.data(), name.size(), &size));
    EXPECT_EQ(name, "camera");
    EXPECT_EQ(vernon_engine_v0_name_set_value(world_, entity, VernonEngineStr{nullptr, 3}),
              VERNON_ENGINE_STATUS_INVALID_ARGUMENT);
    EXPECT_TRUE(contains(lastErrorMessage(), "value: ")) << lastErrorMessage();
}

TEST_F(ApiWorldTest, AShortBufferKeepsTheLastError) {
    const VernonEngineEntity entity = create();
    u64 size = 0;
    EXPECT_EQ(vernon_engine_v0_name_get_value(world_, entity, nullptr, 0, &size), VERNON_ENGINE_STATUS_FAILED);
    char head[4] = {};
    EXPECT_EQ(vernon_engine_v0_last_error(head, sizeof(head), &size), VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL);
    std::string message(size, '\0');
    ASSERT_EQ(vernon_engine_v0_last_error(message.data(), message.size(), &size), VERNON_ENGINE_STATUS_OK);
    EXPECT_TRUE(contains(message, "has no vernon:Name")) << message;
}

TEST_F(ApiWorldTest, ComponentsReadBackWhatWasWritten) {
    const VernonEngineEntity entity = create();
    bool has = true;
    ASSERT_OK(vernon_engine_v0_camera_lens_has(world_, entity, &has));
    EXPECT_FALSE(has);
    const VernonEngineCameraLens lens{0.5, 0.25, 100.0};
    ASSERT_OK(vernon_engine_v0_camera_lens_set(world_, entity, &lens));
    VernonEngineCameraLens read{};
    ASSERT_OK(vernon_engine_v0_camera_lens_get(world_, entity, &read));
    EXPECT_EQ(read.vertical_fov, 0.5);
    EXPECT_EQ(read.z_near, 0.25);
    EXPECT_EQ(read.z_far, 100.0);

    ASSERT_OK(vernon_engine_v0_camera_lens_remove(world_, entity));
    EXPECT_EQ(vernon_engine_v0_camera_lens_get(world_, entity, &read), VERNON_ENGINE_STATUS_FAILED);
    EXPECT_TRUE(contains(lastErrorMessage(), "has no vernon:CameraLens")) << lastErrorMessage();
}

TEST_F(ApiWorldTest, PartsArePlacedInTheirParentsSpace) {
    const VernonEngineEntity parent = spawn("parent", VernonEngineEntity{0}, translation(1.0, 0.0, 0.0));
    const VernonEngineEntity child = spawn("child", parent, translation(0.0, 2.0, 0.0));
    VernonEngineOwnedBy owned{};
    ASSERT_OK(vernon_engine_v0_owned_by_get(world_, child, &owned));
    EXPECT_EQ(owned.owner.bits, parent.bits);
    VernonEngineParentFromLocal placed{};
    ASSERT_OK(vernon_engine_v0_parent_from_local_get(world_, child, &placed));
    EXPECT_EQ(placed.parent.bits, parent.bits);
    EXPECT_EQ(placed.transform.kind, VERNON_ENGINE_TRANSFORM_KIND_RIGID);
    EXPECT_EQ(placed.transform.translation.y, 2.0);

    VernonEngineWorldFromLocal world_from_local{};
    ASSERT_OK(vernon_engine_v0_world_from_local_get(world_, child, &world_from_local));
    EXPECT_EQ(world_from_local.transform.translation.x, 1.0);
    EXPECT_EQ(world_from_local.transform.translation.y, 2.0);

    ASSERT_OK(vernon_engine_v0_entity_destroy(world_, parent));
    EXPECT_FALSE(alive(child));
}

TEST_F(ApiWorldTest, ContainerFieldsReadBackThroughTheirAccessors) {
    const VernonEngineEntity entity = create();
    const VernonEngineEntity mesh = create();
    const VernonEngineEntity material = create();
    const VernonEngineMeshRenderer renderer{mesh};
    ASSERT_OK(vernon_engine_v0_mesh_renderer_set(world_, entity, &renderer));
    const std::array<VernonEngineEntry_u32_Entity, 2> entries{{{3, material}, {1, mesh}}};
    ASSERT_OK(vernon_engine_v0_mesh_renderer_set_materials(world_, entity, {entries.data(), entries.size()}));
    std::array<VernonEngineEntry_u32_Entity, 2> materials{};
    u64 size = 0;
    EXPECT_STATUS(vernon_engine_v0_mesh_renderer_get_materials(world_, entity, materials.data(), 1, &size),
                  VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL);
    EXPECT_EQ(size, 2U);
    ASSERT_OK(vernon_engine_v0_mesh_renderer_get_materials(world_, entity, materials.data(), materials.size(), &size));
    EXPECT_EQ(materials[0].key, 1U);
    EXPECT_EQ(materials[1].key, 3U);
    EXPECT_EQ(materials[1].value.bits, material.bits);
    VernonEngineMeshRenderer read{};
    ASSERT_OK(vernon_engine_v0_mesh_renderer_get(world_, entity, &read));
    EXPECT_EQ(read.mesh.bits, mesh.bits);

    const std::array<VernonEngineTransform, 2> transforms{translation(1.0, 0.0, 0.0), translation(0.0, 2.0, 0.0)};
    ASSERT_OK(vernon_engine_v0_mesh_instances_set_transforms(world_, entity, {transforms.data(), transforms.size()}));
    std::array<VernonEngineTransform, 2> read_transforms{};
    ASSERT_OK(vernon_engine_v0_mesh_instances_get_transforms(world_, entity, read_transforms.data(),
                                                             read_transforms.size(), &size));
    EXPECT_EQ(size, 2U);
    EXPECT_EQ(read_transforms[1].translation.y, 2.0);
    VernonEngineTransform unknown = translation(0.0, 0.0, 0.0);
    unknown.kind = static_cast<VernonEngineTransformKind>(9);
    EXPECT_STATUS(vernon_engine_v0_mesh_instances_set_transforms(world_, entity, {&unknown, 1}),
                  VERNON_ENGINE_STATUS_INVALID_ARGUMENT);
    EXPECT_TRUE(contains(lastErrorMessage(), "element 0")) << lastErrorMessage();
}

TEST_F(ApiWorldTest, TransformsOfNoKindAreRejected) {
    VernonEngineTransform singular = translation(0.0, 0.0, 0.0);
    singular.rotation = VernonEngineMat3d{};
    VernonEngineEntity entity{};
    EXPECT_EQ(vernon_engine_v0_spawn_part(world_, toC("part"), VernonEngineEntity{0}, &singular, &entity),
              VERNON_ENGINE_STATUS_INVALID_ARGUMENT);
    EXPECT_TRUE(contains(lastErrorMessage(), "parent_from_local: ")) << lastErrorMessage();

    VernonEngineTransform unknown = translation(0.0, 0.0, 0.0);
    unknown.kind = static_cast<VernonEngineTransformKind>(9);
    EXPECT_EQ(vernon_engine_v0_spawn_part(world_, toC("part"), VernonEngineEntity{0}, &unknown, &entity),
              VERNON_ENGINE_STATUS_INVALID_ARGUMENT);
    EXPECT_TRUE(contains(lastErrorMessage(), "9 is no transform kind")) << lastErrorMessage();

    const VernonEngineEntity dead = create();
    ASSERT_OK(vernon_engine_v0_entity_destroy(world_, dead));
    const VernonEngineTransform identity = translation(0.0, 0.0, 0.0);
    EXPECT_EQ(vernon_engine_v0_spawn_part(world_, toC("part"), dead, &identity, &entity), VERNON_ENGINE_STATUS_FAILED);
    EXPECT_TRUE(contains(lastErrorMessage(), "parent: ")) << lastErrorMessage();
}

// The span the generator would declare for `List[bool]`, which no function takes.
struct FlagSpan {
    const bool *data;
    u64 size;
};

Result<SpaceTransform, std::string> transformFromC(const VernonEngineTransform &value) { return fromC(value); }

TEST(ApiSpanTest, ListsConvertEachElementAndNameTheOneThatFails) {
    VernonEngineTransform unknown = translation(0.0, 0.0, 0.0);
    unknown.kind = static_cast<VernonEngineTransformKind>(9);
    const std::array<VernonEngineTransform, 2> transforms{translation(1.0, 2.0, 3.0), unknown};

    auto first =
        fromCList<std::vector<SpaceTransform>>(VernonEngineSpan_Transform{transforms.data(), 1}, transformFromC);
    ASSERT_TRUE(first) << first.unwrap_err();
    ASSERT_EQ(first.unwrap().size(), 1U);
    EXPECT_EQ(toC(first.unwrap()[0]).translation.y, 2.0);

    auto both =
        fromCList<std::vector<SpaceTransform>>(VernonEngineSpan_Transform{transforms.data(), 2}, transformFromC);
    ASSERT_FALSE(both);
    EXPECT_EQ(both.unwrap_err(), "element 1: 9 is no transform kind");
    auto null = fromCList<std::vector<SpaceTransform>>(VernonEngineSpan_Transform{nullptr, 2}, transformFromC);
    ASSERT_FALSE(null);
    EXPECT_EQ(null.unwrap_err(), "null data of 2 elements");
    auto none = fromCList<std::vector<bool>>(FlagSpan{nullptr, 0}, Same{});
    ASSERT_TRUE(none);
    EXPECT_TRUE(none.unwrap().empty());
}

TEST(ApiSpanTest, AShortListBufferStoresTheSizeNeeded) {
    const std::vector<bool> flags{true, false, true};
    std::array<bool, 3> buffer{};
    u64 size = 0;
    auto short_buffer = writeList(flags, buffer.data(), 2, &size, Same{});
    ASSERT_FALSE(short_buffer);
    EXPECT_EQ(short_buffer.unwrap_err().status, VERNON_ENGINE_STATUS_BUFFER_TOO_SMALL);
    EXPECT_EQ(size, 3U);
    EXPECT_EQ(buffer, (std::array<bool, 3>{}));
    auto null = writeList(flags, static_cast<bool *>(nullptr), 3, &size, Same{});
    ASSERT_FALSE(null);
    EXPECT_EQ(null.unwrap_err().status, VERNON_ENGINE_STATUS_INVALID_ARGUMENT);

    ASSERT_TRUE(writeList(flags, buffer.data(), 3, &size, Same{}));
    EXPECT_EQ(buffer, (std::array<bool, 3>{true, false, true}));
    ASSERT_TRUE(writeList(std::vector<bool>{}, static_cast<bool *>(nullptr), 0, &size, Same{}));
    EXPECT_EQ(size, 0U);
}

TEST(ApiSpanTest, MapsRefuseRepeatedKeysAndAreWrittenInKeyOrder) {
    const VernonEngineEntity first{(1ULL << 32) | 5};
    const VernonEngineEntity second{(2ULL << 32) | 7};
    const std::array<VernonEngineEntry_u32_Entity, 3> entries{{{2, first}, {0, second}, {2, second}}};
    const auto entity_from_c = [](const VernonEngineEntity &value) { return fromC(value); };

    auto materials =
        fromCMap<std::map<u32, world::Entity>>(VernonEngineSpan_Entry_u32_Entity{entries.data(), 2}, entity_from_c);
    ASSERT_TRUE(materials) << materials.unwrap_err();
    ASSERT_EQ(materials.unwrap().size(), 2U);
    auto repeated =
        fromCMap<std::map<u32, world::Entity>>(VernonEngineSpan_Entry_u32_Entity{entries.data(), 3}, entity_from_c);
    ASSERT_FALSE(repeated);
    EXPECT_EQ(repeated.unwrap_err(), "entry 2 repeats key 2");

    std::array<VernonEngineEntry_u32_Entity, 2> written{};
    u64 size = 0;
    ASSERT_TRUE(writeMap(materials.unwrap(), written.data(), written.size(), &size,
                         [](world::Entity value) { return toC(value); }));
    EXPECT_EQ(size, 2U);
    EXPECT_EQ(written[0].key, 0U);
    EXPECT_EQ(written[0].value.bits, second.bits);
    EXPECT_EQ(written[1].key, 2U);
    EXPECT_EQ(written[1].value.bits, first.bits);
}

/// A system declared as a binding declares one, running `body` on its world.
class CallingSystem : public world::SystemBase {
public:
    CallingSystem(world::SystemDeclaration declaration, std::function<void()> body)
        : declaration_(std::move(declaration)), body_(std::move(body)) {}

    world::SystemDeclaration declaration() const override { return declaration_; }
    Result<Unit, std::string> execute(world::World *, const world::Clock &) override {
        body_();
        return Ok(unit);
    }

private:
    world::SystemDeclaration declaration_;
    std::function<void()> body_;
};

TEST(ApiTest, ComponentsAreBoundByTheirSchemaNames) {
    const auto placed = boundComponent("ParentFromLocal");
    ASSERT_TRUE(placed);
    EXPECT_EQ(placed->type, "vernon:ParentFromLocal");
    EXPECT_FALSE(placed->derived);
    const auto derived = boundComponent("WorldFromLocal");
    ASSERT_TRUE(derived);
    EXPECT_TRUE(derived->derived);
    EXPECT_FALSE(boundComponent("vernon:ParentFromLocal"));
}

TEST_F(ApiWorldTest, ARunningSystemCallsOnlyWhatItDeclares) {
    const VernonEngineEntity entity = create();
    world::World &rows = worldTable().find(world_.bits, "world").unwrap().get();
    const std::string placed = boundComponent("ParentFromLocal")->type;
    world::SystemDeclaration declared;
    declared.name = "Placer";
    declared.reads = {placed};
    declared.writes = {placed};

    struct Call {
        VernonEngineStatus status;
        std::string error;
    };
    std::vector<Call> calls;
    const auto record = [&](VernonEngineStatus status) {
        calls.push_back({status, status == VERNON_ENGINE_STATUS_OK ? std::string() : lastErrorMessage()});
    };
    const auto body = [&] {
        const VernonEngineParentFromLocal local{VernonEngineEntity{0}, translation(1.0, 0.0, 0.0)};
        record(vernon_engine_v0_parent_from_local_set(world_, entity, &local));
        bool alive = false;
        record(vernon_engine_v0_entity_alive(world_, entity, &alive));
        const VernonEngineCameraLens lens{0.5, 0.1, 10.0};
        record(vernon_engine_v0_camera_lens_set(world_, entity, &lens));
        VernonEngineCameraLens read{};
        record(vernon_engine_v0_camera_lens_get(world_, entity, &read));
        VernonEngineEntity created{};
        record(vernon_engine_v0_entity_create(world_, &created));
        VernonEngineWorld another{};
        record(vernon_engine_v0_world_create(&another));
    };
    world::Schedule schedule;
    auto added = schedule.add(std::make_unique<CallingSystem>(declared, body), &rows);
    ASSERT_TRUE(added) << added.unwrap_err();
    ASSERT_TRUE(schedule.run(Duration{0.0}));

    ASSERT_EQ(calls.size(), 6U);
    EXPECT_EQ(calls[0].status, VERNON_ENGINE_STATUS_OK) << calls[0].error;
    EXPECT_EQ(calls[1].status, VERNON_ENGINE_STATUS_OK) << calls[1].error;
    EXPECT_TRUE(contains(calls[2].error, "Placer writes vernon:CameraLens without declaring it")) << calls[2].error;
    EXPECT_TRUE(contains(calls[3].error, "Placer reads vernon:CameraLens without declaring it")) << calls[3].error;
    EXPECT_TRUE(contains(calls[4].error, "is not structural")) << calls[4].error;
    EXPECT_TRUE(contains(calls[5].error, "acts outside the process")) << calls[5].error;

    // Outside a system's run, every call is allowed.
    const VernonEngineCameraLens lens{0.5, 0.1, 10.0};
    ASSERT_OK(vernon_engine_v0_camera_lens_set(world_, entity, &lens));
}

TEST(ApiTest, LookAtPlacesARigidCamera) {
    const VernonEngineVec3d eye{0.0, 0.0, 5.0};
    const VernonEngineVec3d focus{0.0, 0.0, 0.0};
    const VernonEngineVec3d up{0.0, 1.0, 0.0};
    VernonEngineTransform pose{};
    ASSERT_OK(vernon_engine_v0_look_at(&eye, &focus, &up, &pose));
    EXPECT_EQ(pose.kind, VERNON_ENGINE_TRANSFORM_KIND_RIGID);
    EXPECT_EQ(pose.translation.z, 5.0);
    // Looking down -Z from +Z: the camera's axes are the world's.
    EXPECT_NEAR(pose.rotation.m[0], 1.0, 1e-12);
    EXPECT_NEAR(pose.rotation.m[8], 1.0, 1e-12);
    EXPECT_EQ(vernon_engine_v0_look_at(&eye, &eye, &up, &pose), VERNON_ENGINE_STATUS_FAILED);
    EXPECT_EQ(vernon_engine_v0_look_at(nullptr, &focus, &up, &pose), VERNON_ENGINE_STATUS_INVALID_ARGUMENT);
}

class ApiViewportTest : public AppTestEnvironment {
protected:
    static constexpr u32 size = 64;

    void SetUp() override {
        ASSERT_OK(vernon_engine_v0_world_create(&world_));
        const VernonEngineVec3d eye{0.0, 0.0, 6.0};
        const VernonEngineVec3d focus{0.0, 0.0, 0.0};
        const VernonEngineVec3d up{0.0, 1.0, 0.0};
        VernonEngineTransform pose{};
        ASSERT_OK(vernon_engine_v0_look_at(&eye, &focus, &up, &pose));
        ASSERT_OK(vernon_engine_v0_spawn_part(world_, toC("camera"), VernonEngineEntity{0}, &pose, &camera_));
        const VernonEngineCameraLens lens{EIGEN_PI / 4, 0.1, 100.0};
        ASSERT_OK(vernon_engine_v0_camera_lens_set(world_, camera_, &lens));
        const VernonEngineExtent extent{size, size};
        ASSERT_OK(vernon_engine_v0_viewport_create(world_, &extent, toC("cubemaps/skybox"), &viewport_));
    }

    void TearDown() override {
        vernon_engine_v0_viewport_destroy(viewport_);
        vernon_engine_v0_world_destroy(world_);
    }

    VernonEngineWorld world_{};
    VernonEngineEntity camera_{};
    VernonEngineViewport viewport_{};
};

TEST_F(ApiViewportTest, PicksAnImportedModel) {
    const std::string path = vernon_base_dir + "assets/tests/models/gltf/cube/cube1.gltf";
    VernonEngineEntity model{};
    ASSERT_OK(vernon_engine_v0_import_model(world_, toC(path), VernonEngineEntity{0}, &model));
    EXPECT_NE(model.bits, 0U);

    VernonEngineEntity picked{};
    ASSERT_OK(vernon_engine_v0_viewport_pick(viewport_, size / 2, size / 2, &picked));
    EXPECT_EQ(picked.bits, 0U);
    ASSERT_OK(vernon_engine_v0_viewport_render(viewport_, camera_));
    ASSERT_OK(vernon_engine_v0_viewport_pick(viewport_, size / 2, size / 2, &picked));
    EXPECT_NE(picked.bits, 0U);
    ASSERT_OK(vernon_engine_v0_viewport_pick(viewport_, 0, 0, &picked));
    EXPECT_EQ(picked.bits, 0U);

    EXPECT_EQ(vernon_engine_v0_import_model(world_, toC("missing.gltf"), VernonEngineEntity{0}, &model),
              VERNON_ENGINE_STATUS_FAILED);
    EXPECT_TRUE(contains(lastErrorMessage(), "cannot import missing.gltf")) << lastErrorMessage();
}

TEST_F(ApiViewportTest, ResizesItsDisplay) {
    const VernonEngineExtent resized{32, 48};
    ASSERT_OK(vernon_engine_v0_viewport_resize(viewport_, &resized));
    VernonEngineExtent extent{};
    ASSERT_OK(vernon_engine_v0_viewport_extent(viewport_, &extent));
    EXPECT_EQ(extent.width, 32U);
    EXPECT_EQ(extent.height, 48U);
    ASSERT_OK(vernon_engine_v0_viewport_render(viewport_, camera_));
}

TEST_F(ApiViewportTest, DestroyingTheWorldDestroysItsViewports) {
    ASSERT_OK(vernon_engine_v0_world_destroy(world_));
    VernonEngineExtent extent{};
    EXPECT_EQ(vernon_engine_v0_viewport_extent(viewport_, &extent), VERNON_ENGINE_STATUS_INVALID_HANDLE);
    EXPECT_TRUE(contains(lastErrorMessage(), "viewport: Viewport")) << lastErrorMessage();
}

TEST(ApiShutdownTest, ShuttingTheGraphicsDownDestroysTheViewportsLeft) {
    VernonEngineWorld world{};
    ASSERT_OK(vernon_engine_v0_world_create(&world));
    VernonEngineViewport viewport{};
    {
        Application app("TestApp", 64, 64);
        const VernonEngineExtent extent{16, 16};
        ASSERT_OK(vernon_engine_v0_viewport_create(world, &extent, toC("cubemaps/skybox"), &viewport));
    }
    EXPECT_EQ(vernon_engine_v0_viewport_destroy(viewport), VERNON_ENGINE_STATUS_INVALID_HANDLE);
    EXPECT_STATUS(vernon_engine_v0_world_destroy(world), VERNON_ENGINE_STATUS_OK);
}

} // namespace
} // namespace vernon::api
