#include "api/access.h"
#include "api/c_values.h"
#include "api/components.h"
#include "api/generated/vernon_engine_api.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "env.h"
#include "testing/common.h"
#include "world/schedule.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::api {
namespace {

std::string lastErrorMessage() {
    std::string message(vernon_engine_v0_last_error(nullptr, 0), '\0');
    vernon_engine_v0_last_error(message.data(), message.size() + 1);
    return message;
}

#define EXPECT_STATUS(call, status) EXPECT_EQ((call), (status)) << lastErrorMessage()
#define ASSERT_OK(call) ASSERT_EQ((call), 0) << lastErrorMessage()

bool contains(std::string_view text, std::string_view part) { return text.find(part) != std::string_view::npos; }

VhStrArg str(std::string_view text) { return {text.data(), text.size()}; }

constexpr VernonEngineEntity kNoEntity{0};

VernonEngineTransform translation(f64 x, f64 y, f64 z) {
    VernonEngineTransform transform{};
    transform.kind = VernonEngineTransformKind_rigid;
    toC(Eigen::Matrix3d::Identity().eval(), transform.rotation);
    transform.translation[0] = x;
    transform.translation[1] = y;
    transform.translation[2] = z;
    return transform;
}

/// The library's descriptor of the component `name`, which the generic externs take.
const VhType &component(std::string_view name) {
    const VhType *type = libraryType(name);
    EXPECT_NE(type, nullptr) << name;
    return *type;
}

void *mallocAllocate(void * /*user*/, u64 size, u64 /*alignment*/) { return std::malloc(size); }
void freeRelease(void * /*user*/, void *pointer, u64 /*size*/, u64 /*alignment*/) { std::free(pointer); }

constexpr VhAllocator kMallocAllocator{sizeof(VhAllocator), nullptr, mallocAllocate, freeRelease};

/// An owned result filled from `kMallocAllocator`.
struct OwnedList {
    VhList list{};
    OwnedList() = default;
    OwnedList(const OwnedList &) = delete;
    OwnedList &operator=(const OwnedList &) = delete;
    ~OwnedList() { std::free(vh_list_data(&list)); }
    template <typename Item> const Item *items() const { return static_cast<const Item *>(vh_list_data(&list)); }
};

using MaterialEntry = vh::Entry<u32, VernonEngineEntity>;

class ApiWorldTest : public testing::Test {
protected:
    void SetUp() override {
        ASSERT_OK(vernon_engine_v0_world_create(&world_));
        ASSERT_OK(vernon_engine_v0_world_access(world_, &access_));
    }

    void TearDown() override { EXPECT_STATUS(vernon_engine_v0_world_destroy(world_), 0); }

    VernonEngineEntity create() {
        VernonEngineEntity entity{};
        EXPECT_STATUS(vernon_engine_v0_entity_create(world_, &entity), 0);
        return entity;
    }

    bool alive(VernonEngineEntity entity) {
        bool result = false;
        EXPECT_STATUS(vernon_engine_v0_access_alive(access_, entity, &result), 0);
        return result;
    }

    VernonEngineEntity spawn(std::string_view name, VernonEngineEntity parent,
                             const VernonEngineTransform &parent_from_local) {
        VernonEngineEntity entity{};
        EXPECT_STATUS(vernon_engine_v0_spawn_part(world_, str(name), parent, &parent_from_local, &entity), 0);
        return entity;
    }

    VernonEngineWorld world_{};
    /// The whole world's access, as code outside a schedule's run uses it.
    VernonEngineAccess access_{};
};

TEST(ApiTest, ADestroyedWorldIsAnInvalidHandle) {
    VernonEngineWorld world{};
    ASSERT_OK(vernon_engine_v0_world_create(&world));
    ASSERT_OK(vernon_engine_v0_world_destroy(world));
    VernonEngineEntity entity{};
    EXPECT_EQ(vernon_engine_v0_entity_create(world, &entity), vh::kInvalidHandle);
    EXPECT_TRUE(contains(lastErrorMessage(), "world is not a live World")) << lastErrorMessage();
    EXPECT_EQ(vernon_engine_v0_world_destroy(world), vh::kInvalidHandle);
    EXPECT_EQ(vernon_engine_v0_entity_create(VernonEngineWorld{0}, &entity), vh::kInvalidHandle);
}

TEST(ApiTest, TheLibraryDescribesItsSchema) {
    EXPECT_STREQ(vernon_engine_v0_schema(), VERNON_ENGINE_V0_SCHEMA);
    u32 count = 0;
    const VhType *const *types = vernon_engine_v0_types(&count);
    ASSERT_GT(count, 0U);
    const VhType *lens = nullptr;
    for (u32 index = 0; index < count; ++index) {
        if (std::strcmp(types[index]->name, "CameraLens") == 0) {
            lens = types[index];
        }
    }
    ASSERT_NE(lens, nullptr);
    EXPECT_EQ(lens, libraryType("CameraLens"));
    EXPECT_EQ(lens->size, sizeof(VernonEngineCameraLens));
    const VhType &shape = component("MeshShape");
    const Option<std::string_view> torus = enumeratorName(shape, VernonEngineMeshShape_torus);
    ASSERT_TRUE(torus);
    EXPECT_EQ(*torus, "torus");
    const Option<i64> box = enumeratorValue(shape, "box");
    ASSERT_TRUE(box);
    EXPECT_EQ(*box, VernonEngineMeshShape_box);
    EXPECT_FALSE(enumeratorName(shape, 42));
}

TEST_F(ApiWorldTest, EntitiesKeepTheirIds) {
    const VernonEngineEntity entity = create();
    EXPECT_NE(entity.bits, 0U);
    EXPECT_TRUE(alive(entity));
    u64 id = 0;
    ASSERT_OK(vernon_engine_v0_access_id(access_, entity, &id));
    EXPECT_NE(id, 0U);
    VernonEngineEntity found{};
    ASSERT_OK(vernon_engine_v0_access_find(access_, id, &found));
    EXPECT_EQ(found.bits, entity.bits);

    ASSERT_OK(vernon_engine_v0_entity_destroy(world_, entity));
    EXPECT_FALSE(alive(entity));
    EXPECT_EQ(vernon_engine_v0_access_id(access_, entity, &id), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "is not alive")) << lastErrorMessage();
    ASSERT_OK(vernon_engine_v0_access_find(access_, id, &found));
    EXPECT_EQ(found.bits, 0U);
    EXPECT_FALSE(alive(kNoEntity));
}

TEST_F(ApiWorldTest, StringResultsAreOwnedByTheCaller) {
    const VernonEngineEntity entity = create();
    ASSERT_OK(vernon_engine_v0_name_set_value(access_, entity, str("camera")));
    OwnedList name;
    ASSERT_OK(vernon_engine_v0_name_get_value(access_, entity, &name.list, &kMallocAllocator));
    EXPECT_EQ(std::string_view(name.items<char>(), name.list.size), "camera");
}

TEST_F(ApiWorldTest, AShortBufferKeepsTheLastError) {
    const VernonEngineEntity entity = create();
    OwnedList name;
    EXPECT_EQ(vernon_engine_v0_name_get_value(access_, entity, &name.list, &kMallocAllocator), vh::kFailed);
    char head[4] = {};
    const u64 size = vernon_engine_v0_last_error(head, sizeof(head));
    EXPECT_GT(size, sizeof(head));
    EXPECT_EQ(head[3], '\0');
    std::string message(size, '\0');
    ASSERT_EQ(vernon_engine_v0_last_error(message.data(), size + 1), size);
    EXPECT_EQ(message.substr(0, 3), std::string_view(head, 3));
    EXPECT_TRUE(contains(message, "has no vernon:Name")) << message;
}

TEST_F(ApiWorldTest, ComponentsReadBackWhatWasWritten) {
    const VernonEngineEntity entity = create();
    const VhType &lens_type = component("CameraLens");
    bool has = true;
    ASSERT_OK(vernon_engine_v0_access_has(access_, entity, &lens_type, &has));
    EXPECT_FALSE(has);
    const VernonEngineCameraLens lens{0.5, 0.25, 100.0};
    ASSERT_OK(vernon_engine_v0_access_set(access_, entity, &lens_type, &lens));
    ASSERT_OK(vernon_engine_v0_access_has(access_, entity, &lens_type, &has));
    EXPECT_TRUE(has);
    VernonEngineCameraLens read{};
    ASSERT_OK(vernon_engine_v0_access_get(access_, entity, &lens_type, &read));
    EXPECT_EQ(read.vertical_fov, 0.5);
    EXPECT_EQ(read.z_near, 0.25);
    EXPECT_EQ(read.z_far, 100.0);

    ASSERT_OK(vernon_engine_v0_access_remove(access_, entity, &lens_type));
    EXPECT_EQ(vernon_engine_v0_access_get(access_, entity, &lens_type, &read), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "has no vernon:CameraLens")) << lastErrorMessage();
}

TEST_F(ApiWorldTest, GenericCallsRefuseWhatAComponentCannotDo) {
    const VernonEngineEntity entity = create();
    const VernonEngineCameraLens lens{0.5, 0.25, 100.0};
    VhType other_layout = component("CameraLens");
    other_layout.layout_hash ^= 1U;
    EXPECT_EQ(vernon_engine_v0_access_set(access_, entity, &other_layout, &lens), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "CameraLens of 24 bytes is no component to set")) << lastErrorMessage();

    const VernonEngineWorldFromLocal placed{};
    EXPECT_EQ(vernon_engine_v0_access_set(access_, entity, &component("WorldFromLocal"), &placed), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "no component to set")) << lastErrorMessage();
    VernonEngineName name{};
    EXPECT_EQ(vernon_engine_v0_access_get(access_, entity, &component("Name"), &name), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "no component to get")) << lastErrorMessage();
    bool has = false;
    EXPECT_EQ(vernon_engine_v0_access_has(access_, entity, &component("Extent"), &has), vh::kFailed);
    EXPECT_EQ(vernon_engine_v0_access_has(access_, entity, nullptr, &has), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "type is a null VhType")) << lastErrorMessage();

    VernonEngineProceduralMesh shape{};
    shape.shape = 42;
    EXPECT_EQ(vernon_engine_v0_access_set(access_, entity, &component("ProceduralMesh"), &shape), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "value.shape: ")) << lastErrorMessage();
}

TEST_F(ApiWorldTest, PartsArePlacedInTheirParentsSpace) {
    const VernonEngineEntity parent = spawn("parent", kNoEntity, translation(1.0, 0.0, 0.0));
    const VernonEngineEntity child = spawn("child", parent, translation(0.0, 2.0, 0.0));
    VernonEngineOwnedBy owned{};
    ASSERT_OK(vernon_engine_v0_access_get(access_, child, &component("OwnedBy"), &owned));
    EXPECT_EQ(owned.owner.bits, parent.bits);
    VernonEngineParentFromLocal placed{};
    ASSERT_OK(vernon_engine_v0_access_get(access_, child, &component("ParentFromLocal"), &placed));
    EXPECT_EQ(placed.parent.bits, parent.bits);
    EXPECT_EQ(placed.transform.kind, VernonEngineTransformKind_rigid);
    EXPECT_EQ(placed.transform.translation[1], 2.0);

    VernonEngineWorldFromLocal world_from_local{};
    ASSERT_OK(vernon_engine_v0_access_get(access_, child, &component("WorldFromLocal"), &world_from_local));
    EXPECT_EQ(world_from_local.transform.translation[0], 1.0);
    EXPECT_EQ(world_from_local.transform.translation[1], 2.0);

    ASSERT_OK(vernon_engine_v0_entity_destroy(world_, parent));
    EXPECT_FALSE(alive(child));
}

TEST_F(ApiWorldTest, ContainerFieldsReadBackThroughTheirAccessors) {
    const VernonEngineEntity entity = create();
    const VernonEngineEntity mesh = create();
    const VernonEngineEntity material = create();
    const VernonEngineMeshRenderer renderer{mesh};
    ASSERT_OK(vernon_engine_v0_access_set(access_, entity, &component("MeshRenderer"), &renderer));
    const std::array<MaterialEntry, 3> entries{{{3, material}, {1, mesh}, {3, mesh}}};
    ASSERT_OK(vernon_engine_v0_mesh_renderer_set_materials(access_, entity, {entries.data(), 2}));
    OwnedList owned_materials;
    ASSERT_OK(vernon_engine_v0_mesh_renderer_get_materials(access_, entity, &owned_materials.list, &kMallocAllocator));
    ASSERT_EQ(owned_materials.list.size, 2U);
    const auto *materials = owned_materials.items<MaterialEntry>();
    EXPECT_EQ(materials[0].key, 1U);
    EXPECT_EQ(materials[1].key, 3U);
    EXPECT_EQ(materials[1].value.bits, material.bits);
    EXPECT_EQ(vernon_engine_v0_mesh_renderer_set_materials(access_, entity, {entries.data(), 3}), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "materials: entry 2 repeats key 3")) << lastErrorMessage();

    const std::array<VernonEngineTransform, 2> transforms{translation(1.0, 0.0, 0.0), translation(0.0, 2.0, 0.0)};
    ASSERT_OK(vernon_engine_v0_mesh_instances_set_transforms(access_, entity, {transforms.data(), transforms.size()}));
    OwnedList read_transforms;
    ASSERT_OK(
        vernon_engine_v0_mesh_instances_get_transforms(access_, entity, &read_transforms.list, &kMallocAllocator));
    ASSERT_EQ(read_transforms.list.size, 2U);
    EXPECT_EQ(read_transforms.items<VernonEngineTransform>()[1].translation[1], 2.0);
    VernonEngineTransform unknown = translation(0.0, 0.0, 0.0);
    unknown.kind = 9;
    EXPECT_STATUS(vernon_engine_v0_mesh_instances_set_transforms(access_, entity, {&unknown, 1}), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "transforms: element 0: 9 is no transform kind")) << lastErrorMessage();
}

TEST_F(ApiWorldTest, TransformsOfNoKindAreRejected) {
    VernonEngineTransform singular = translation(0.0, 0.0, 0.0);
    std::fill(std::begin(singular.rotation), std::end(singular.rotation), 0.0);
    VernonEngineEntity entity{};
    EXPECT_EQ(vernon_engine_v0_spawn_part(world_, str("part"), kNoEntity, &singular, &entity), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "parent_from_local: ")) << lastErrorMessage();

    VernonEngineTransform unknown = translation(0.0, 0.0, 0.0);
    unknown.kind = 9;
    EXPECT_EQ(vernon_engine_v0_spawn_part(world_, str("part"), kNoEntity, &unknown, &entity), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "9 is no transform kind")) << lastErrorMessage();

    const VernonEngineEntity dead = create();
    ASSERT_OK(vernon_engine_v0_entity_destroy(world_, dead));
    const VernonEngineTransform identity = translation(0.0, 0.0, 0.0);
    EXPECT_EQ(vernon_engine_v0_spawn_part(world_, str("part"), dead, &identity, &entity), vh::kFailed);
    EXPECT_TRUE(contains(lastErrorMessage(), "parent: ")) << lastErrorMessage();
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

TEST(ApiTest, TheSchemaAndTheRegistryNameTheSameComponents) {
    u32 count = 0;
    const VhType *const *types = vernon_engine_v0_types(&count);
    for (u32 index = 0; index < count; ++index) {
        const VhType &type = *types[index];
        if (type.kind != VH_KIND_STRUCT) {
            continue;
        }
        const char *named = vh_find_meta(type.meta, type.meta_count, "component");
        const char *derived = vh_find_meta(type.meta, type.meta_count, "derived");
        const auto bound = boundComponent(type.name);
        if (named == nullptr && derived == nullptr) {
            EXPECT_FALSE(bound) << type.name << " is registered but its Struct names no component";
            continue;
        }
        ASSERT_TRUE(bound) << type.name << " names a component the registry lacks";
        EXPECT_EQ(bound->derived, derived != nullptr && std::string_view(derived) == "true") << type.name;
        if (named != nullptr) {
            EXPECT_EQ("\"" + bound->type + "\"", named) << type.name;
        }
    }
    for (std::string_view name : componentSchemas()) {
        EXPECT_NE(libraryType(name), nullptr) << name << " is registered but the schema has no such Struct";
    }
}

TEST_F(ApiWorldTest, ARunningSystemCallsOnlyWhatItDeclares) {
    const VernonEngineEntity entity = create();
    world::World *rows = impl::handles::find(world_);
    ASSERT_NE(rows, nullptr);
    const std::string placed = boundComponent("ParentFromLocal")->type;
    world::SystemDeclaration declared;
    declared.name = "Placer";
    declared.reads = {placed};
    declared.writes = {placed};

    struct Call {
        int32_t status;
        std::string error;
    };
    std::vector<Call> calls;
    const auto record = [&](int32_t status) {
        calls.push_back({status, status == 0 ? std::string() : lastErrorMessage()});
    };
    const VernonEngineCameraLens lens{0.5, 0.1, 10.0};
    VernonEngineAccess kept{};
    const auto body = [&] {
        const VernonEngineAccess access = systemAccess();
        kept = access;
        const VernonEngineParentFromLocal local{kNoEntity, translation(1.0, 0.0, 0.0)};
        record(vernon_engine_v0_access_set(access, entity, &component("ParentFromLocal"), &local));
        bool alive = false;
        record(vernon_engine_v0_access_alive(access, entity, &alive));
        record(vernon_engine_v0_access_set(access, entity, &component("CameraLens"), &lens));
        VernonEngineCameraLens read{};
        record(vernon_engine_v0_access_get(access, entity, &component("CameraLens"), &read));
        VernonEngineEntity created{};
        record(vernon_engine_v0_entity_create(world_, &created));
        VernonEngineWorld another{};
        record(vernon_engine_v0_world_create(&another));
        record(vernon_engine_v0_name_set_value(access, entity, str("placed")));
        record(vernon_engine_v0_entity_destroy(world_, entity));
        record(vernon_engine_v0_world_destroy(world_));
        VernonEngineAccess whole{};
        record(vernon_engine_v0_world_access(world_, &whole));
        record(vernon_engine_v0_access_alive(access_, entity, &alive));
    };
    world::Schedule schedule;
    auto added = schedule.add(std::make_unique<CallingSystem>(declared, body), rows);
    ASSERT_TRUE(added) << added.unwrap_err();
    ASSERT_TRUE(schedule.run(Duration{0.0}));

    ASSERT_EQ(calls.size(), 11U);
    EXPECT_EQ(calls[0].status, 0) << calls[0].error;
    EXPECT_EQ(calls[1].status, 0) << calls[1].error;
    EXPECT_TRUE(contains(calls[2].error, "Placer writes vernon:CameraLens without declaring it")) << calls[2].error;
    EXPECT_TRUE(contains(calls[3].error, "Placer reads vernon:CameraLens without declaring it")) << calls[3].error;
    EXPECT_TRUE(contains(calls[4].error, "is not structural")) << calls[4].error;
    EXPECT_TRUE(contains(calls[5].error, "acts outside the process")) << calls[5].error;
    // A component's own accessor is checked against the declaration of that component, not as a structural change.
    EXPECT_TRUE(contains(calls[6].error, "Placer writes vernon:Name without declaring it")) << calls[6].error;
    EXPECT_TRUE(contains(calls[7].error, "is not structural")) << calls[7].error;
    // A refused destroy leaves the world, and its handle, alive.
    EXPECT_TRUE(contains(calls[8].error, "is not structural")) << calls[8].error;
    // The whole world's access is refused to the system, made in its run or kept from outside it.
    EXPECT_TRUE(contains(calls[9].error, "is not structural")) << calls[9].error;
    EXPECT_TRUE(contains(calls[10].error, "through the Access it receives")) << calls[10].error;
    EXPECT_EQ(impl::handles::find(world_), rows);
    EXPECT_TRUE(alive(entity));

    // A system's access lives only for its run; outside a run, the world's access reaches everything.
    bool alive = false;
    EXPECT_EQ(vernon_engine_v0_access_alive(kept, entity, &alive), vh::kInvalidHandle);
    EXPECT_TRUE(contains(lastErrorMessage(), "lives only for its run")) << lastErrorMessage();
    ASSERT_OK(vernon_engine_v0_access_set(access_, entity, &component("CameraLens"), &lens));
}

TEST(ApiTest, LookAtPlacesARigidCamera) {
    const f64 eye[3] = {0.0, 0.0, 5.0};
    const f64 focus[3] = {0.0, 0.0, 0.0};
    const f64 up[3] = {0.0, 1.0, 0.0};
    VernonEngineTransform pose{};
    ASSERT_OK(vernon_engine_v0_look_at(eye, focus, up, &pose));
    EXPECT_EQ(pose.kind, VernonEngineTransformKind_rigid);
    EXPECT_EQ(pose.translation[2], 5.0);
    // Looking down -Z from +Z: the camera's axes are the world's.
    EXPECT_NEAR(pose.rotation[0], 1.0, 1e-12);
    EXPECT_NEAR(pose.rotation[8], 1.0, 1e-12);
    EXPECT_EQ(vernon_engine_v0_look_at(eye, eye, up, &pose), vh::kFailed);
}

class ApiViewportTest : public AppTestEnvironment {
protected:
    static constexpr u32 size = 64;

    void SetUp() override {
        ASSERT_OK(vernon_engine_v0_world_create(&world_));
        const f64 eye[3] = {0.0, 0.0, 6.0};
        const f64 focus[3] = {0.0, 0.0, 0.0};
        const f64 up[3] = {0.0, 1.0, 0.0};
        VernonEngineTransform pose{};
        ASSERT_OK(vernon_engine_v0_look_at(eye, focus, up, &pose));
        ASSERT_OK(vernon_engine_v0_spawn_part(world_, str("camera"), kNoEntity, &pose, &camera_));
        const VernonEngineCameraLens lens{EIGEN_PI / 4, 0.1, 100.0};
        VernonEngineAccess access{};
        ASSERT_OK(vernon_engine_v0_world_access(world_, &access));
        ASSERT_OK(vernon_engine_v0_access_set(access, camera_, &component("CameraLens"), &lens));
        const VernonEngineExtent extent{size, size};
        ASSERT_OK(vernon_engine_v0_viewport_create(world_, &extent, str("cubemaps/skybox"), &viewport_));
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
    ASSERT_OK(vernon_engine_v0_import_model(world_, str(path), kNoEntity, &model));
    EXPECT_NE(model.bits, 0U);

    VernonEngineEntity picked{};
    ASSERT_OK(vernon_engine_v0_viewport_pick(viewport_, size / 2, size / 2, &picked));
    EXPECT_EQ(picked.bits, 0U);
    ASSERT_OK(vernon_engine_v0_viewport_render(viewport_, camera_));
    ASSERT_OK(vernon_engine_v0_viewport_pick(viewport_, size / 2, size / 2, &picked));
    EXPECT_NE(picked.bits, 0U);
    ASSERT_OK(vernon_engine_v0_viewport_pick(viewport_, 0, 0, &picked));
    EXPECT_EQ(picked.bits, 0U);

    EXPECT_EQ(vernon_engine_v0_import_model(world_, str("missing.gltf"), kNoEntity, &model), vh::kFailed);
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
    EXPECT_EQ(vernon_engine_v0_viewport_extent(viewport_, &extent), vh::kInvalidHandle);
    EXPECT_TRUE(contains(lastErrorMessage(), "viewport is not a live Viewport")) << lastErrorMessage();
}

TEST(ApiShutdownTest, ShuttingTheGraphicsDownDestroysTheViewportsLeft) {
    VernonEngineWorld world{};
    ASSERT_OK(vernon_engine_v0_world_create(&world));
    VernonEngineViewport viewport{};
    {
        ApplicationConfig config;
        config.window = GUIConfig{"TestApp", 64, 64};
        Application app(std::move(config));
        const VernonEngineExtent extent{16, 16};
        ASSERT_OK(vernon_engine_v0_viewport_create(world, &extent, str("cubemaps/skybox"), &viewport));
    }
    EXPECT_EQ(vernon_engine_v0_viewport_destroy(viewport), vh::kInvalidHandle);
    EXPECT_STATUS(vernon_engine_v0_world_destroy(world), 0);
}

TEST(ApiApplicationTest, AHeldApplicationRefusesItsDestroyAndTheHoldMayEndAfterIt) {
    VernonEngineApplication handle{};
    ASSERT_OK(vernon_engine_v0_application_create(&handle));
    Application *app = impl::handles::find(handle);
    ASSERT_NE(app, nullptr);
    auto hold = std::make_unique<Application::DeviceHold>(*app);
    EXPECT_EQ(app->deviceHolds(), 1U);
    EXPECT_NE(vernon_engine_v0_application_destroy(handle), 0);
    EXPECT_TRUE(contains(lastErrorMessage(), "held by 1 physics worlds")) << lastErrorMessage();
    EXPECT_EQ(impl::handles::find(handle), app);

    // The sweep a Host app's exit runs destroys what is left without the Engine API's refusal.
    EXPECT_TRUE(impl::handles::destroy_all<VernonEngineApplication>().ok());
    EXPECT_EQ(impl::handles::find(handle), nullptr);
    hold.reset();
}

} // namespace
} // namespace vernon::api
