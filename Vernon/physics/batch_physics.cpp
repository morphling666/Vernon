#include "physics/batch_physics.h"

#include "asset/asset_service.h"
#include "program/core/program_invocation.h"
#include "utils/file_io.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <unordered_map>
#include <utility>

namespace vernon::physics {
namespace {

Result<std::pair<VernonDataType, usize>, std::string> dataType(const std::string &name) {
    static const std::unordered_map<std::string, std::pair<VernonDataType, usize>> types{{"f32", {VERNON_DATA_F32, 4}},
                                                                                         {"f64", {VERNON_DATA_F64, 8}},
                                                                                         {"i32", {VERNON_DATA_I32, 4}},
                                                                                         {"u32", {VERNON_DATA_U32, 4}}};
    const auto found = types.find(name);
    if (found == types.end()) {
        return Err("unknown storage type " + name);
    }
    return Ok(found->second);
}

} // namespace

Result<std::unique_ptr<BatchPhysics>, std::string> BatchPhysics::load(const std::string &program_id,
                                                                      const std::filesystem::path &world_file) {
    const auto failed = [&](const std::string &error) -> Result<std::unique_ptr<BatchPhysics>, std::string> {
        return Err(world_file.string() + ": " + error);
    };
    auto text = utils::readFile(world_file);
    if (!text) {
        return Err(std::move(text).unwrap_err());
    }
    const nlohmann::json world = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!world.is_object() || !world.contains("storages") || !world.at("storages").is_array() ||
        !world.contains("data") || !world.contains("worlds") || !world.contains("dt") || !world.contains("substeps") ||
        !world.contains("real") || !world.contains("links")) {
        return failed("not a physics world file");
    }
    if (world.value("id", std::string{}) != program_id) {
        return failed("its world is for " + world.value("id", std::string{}) + ", not " + program_id);
    }
    auto data = utils::readFile(world_file.parent_path() / world.at("data").get<std::string>());
    if (!data) {
        return failed(std::move(data).unwrap_err());
    }
    const std::string &blob = data.unwrap();

    auto asset = asset::AssetService::load<program::ProgramAsset>(program_id);
    if (!asset) {
        return failed(std::move(asset).unwrap_err());
    }
    auto executable = asset.unwrap()->resolve();
    if (!executable) {
        return failed(std::move(executable).unwrap_err());
    }

    std::unique_ptr<BatchPhysics> batch(new BatchPhysics());
    batch->executable_ = std::move(executable).unwrap();
    batch->worlds_ = world.at("worlds").get<u32>();
    batch->substeps_ = world.at("substeps").get<u32>();
    batch->time_step_ = world.at("dt").get<f64>();
    auto real = dataType(world.at("real").get<std::string>());
    if (!real) {
        return failed(std::move(real).unwrap_err());
    }
    batch->real_ = real.unwrap().first;
    batch->links_ = world.at("links").get<std::vector<std::string>>();

    for (const nlohmann::json &entry : world.at("storages")) {
        const std::string name = entry.value("name", std::string{});
        auto type = dataType(entry.value("dtype", std::string{}));
        if (!type) {
            return failed(name + ": " + std::move(type).unwrap_err());
        }
        const auto [dtype, element_bytes] = type.unwrap();
        std::vector<u64> shape = entry.value("shape", std::vector<u64>{});
        usize bytes = element_bytes;
        for (const u64 extent : shape) {
            bytes *= extent;
        }
        // A storage without an offset starts zeroed.
        std::vector<char> zeros;
        const char *initial = nullptr;
        if (entry.contains("offset")) {
            const usize offset = entry.at("offset").get<usize>();
            if (entry.value("bytes", usize{}) != bytes || offset + bytes > blob.size()) {
                return failed(name + " overruns the world data");
            }
            initial = blob.data() + offset;
        } else {
            zeros.assign(bytes, 0);
            initial = zeros.data();
        }
        const program::ProgramParameter *parameter = batch->executable_->findParameter(name);
        if (parameter == nullptr) {
            continue;
        }
        if (parameter->dtype != dtype) {
            return failed(name + " differs in type from the Step's parameter");
        }
        auto memory = batch->allocate(name, shape, initial, bytes);
        if (!memory) {
            return failed(name + ": " + std::move(memory).unwrap_err());
        }
        batch->storages_.push_back(BatchStorage{name, dtype, std::move(shape), bytes, std::move(memory).unwrap()});
    }

    if (world.contains("values")) {
        for (const auto &[name, value] : world.at("values").items()) {
            batch->values_.emplace_back(name, value.get<u32>());
        }
    }
    if (auto bound = batch->bindAll(); !bound) {
        return failed(std::move(bound).unwrap_err());
    }
    auto schedule = program::ProgramSchedule::link(batch->executable_);
    if (!schedule) {
        return failed(std::move(schedule).unwrap_err());
    }
    batch->schedule_ = std::move(schedule).unwrap();
    return Ok(std::move(batch));
}

Result<BatchStorage::Memory, std::string> BatchPhysics::allocate(const std::string &name, const std::vector<u64> &shape,
                                                                 const void *data, usize size) const {
    if (executable_->backend() == VERNON_RUNTIME_CPU) {
        auto tensor = executable_->createTensor(name, shape, data, size);
        if (!tensor) {
            return Err(std::move(tensor).unwrap_err());
        }
        return Ok(BatchStorage::Memory(std::move(tensor).unwrap()));
    }
    auto buffer = backend::DeviceBuffer::upload(data, size);
    if (!buffer) {
        return Err(std::move(buffer).unwrap_err());
    }
    return Ok(BatchStorage::Memory(std::move(buffer).unwrap()));
}

Result<Unit, std::string> BatchPhysics::bindAll() {
    bindings_ = std::make_unique<program::ProgramBindingSet>(executable_);
    for (const BatchStorage &storage : storages_) {
        auto bound = [&]() -> Result<Unit, std::string> {
            const auto *buffer = std::get_if<std::shared_ptr<backend::DeviceBuffer>>(&storage.memory);
            if (buffer == nullptr) {
                return bindings_->bind(storage.name, std::get<program::ProgramTensor>(storage.memory));
            }
            if (storage.dtype == VERNON_DATA_F64) {
                return Err(std::string("a GPU Step holds no f64 storage"));
            }
            return bindings_->bind(storage.name, backend::table(*buffer, storage.dtype, storage.shape, 0,
                                                                executable_->findParameter(storage.name)->access));
        }();
        if (!bound) {
            return Err(storage.name + ": " + std::move(bound).unwrap_err());
        }
    }
    for (const auto &[name, value] : values_) {
        if (auto bound = bindings_->bind(name, value); !bound) {
            return Err(name + ": " + std::move(bound).unwrap_err());
        }
    }
    return Ok(unit);
}

const BatchStorage *BatchPhysics::find(const std::string &name) const {
    const auto found = std::find_if(storages_.begin(), storages_.end(),
                                    [&](const BatchStorage &storage) { return storage.name == name; });
    return found == storages_.end() ? nullptr : &*found;
}

BatchStorage *BatchPhysics::findMutable(const std::string &name) {
    const auto found = std::find_if(storages_.begin(), storages_.end(),
                                    [&](const BatchStorage &storage) { return storage.name == name; });
    return found == storages_.end() ? nullptr : &*found;
}

Result<Unit, std::string> BatchPhysics::readRange(const std::string &name, void *data, usize size,
                                                  usize byte_offset) const {
    const BatchStorage *storage = find(name);
    if (storage == nullptr) {
        return Err("the batch has no storage " + name);
    }
    if (byte_offset > storage->bytes || size > storage->bytes - byte_offset) {
        return Err("a read of storage " + name + " overruns its " + std::to_string(storage->bytes) + " bytes");
    }
    if (size == 0) {
        return Ok(unit);
    }
    if (const auto *buffer = std::get_if<std::shared_ptr<backend::DeviceBuffer>>(&storage->memory)) {
        return (*buffer)->read(byte_offset, data, size);
    }
    return std::get<program::ProgramTensor>(storage->memory).download(data, size, byte_offset);
}

Result<Unit, std::string> BatchPhysics::writeRange(const std::string &name, const void *data, usize size,
                                                   usize byte_offset) {
    BatchStorage *storage = findMutable(name);
    if (storage == nullptr) {
        return Err("the batch has no storage " + name);
    }
    if (byte_offset > storage->bytes || size > storage->bytes - byte_offset) {
        return Err("a write of storage " + name + " overruns its " + std::to_string(storage->bytes) + " bytes");
    }
    if (size == 0) {
        return Ok(unit);
    }
    if (auto *buffer = std::get_if<std::shared_ptr<backend::DeviceBuffer>>(&storage->memory)) {
        return (*buffer)->write(byte_offset, data, size);
    }
    return std::get<program::ProgramTensor>(storage->memory).upload(data, size, byte_offset);
}

Result<Unit, std::string> BatchPhysics::resize(const std::string &name, std::vector<u64> shape, const void *data,
                                               usize size) {
    BatchStorage *storage = findMutable(name);
    if (storage == nullptr) {
        return Err("the batch has no storage " + name);
    }
    const bool rows = !shape.empty() && shape.size() == storage->shape.size() &&
                      std::equal(shape.begin() + 1, shape.end(), storage->shape.begin() + 1);
    if (!rows || size == 0 || size != storage->bytes / storage->shape.front() * shape.front()) {
        return Err("storage " + name + " resizes along its first axis only, to " + std::to_string(size) + " bytes");
    }
    auto memory = allocate(name, shape, data, size);
    if (!memory) {
        return Err(name + ": " + std::move(memory).unwrap_err());
    }
    storage->memory = std::move(memory).unwrap();
    storage->shape = std::move(shape);
    storage->bytes = size;
    return bindAll();
}

Result<Unit, std::string> BatchPhysics::setValue(const std::string &name, u32 value) {
    const auto found =
        std::find_if(values_.begin(), values_.end(), [&](const auto &entry) { return entry.first == name; });
    if (found == values_.end()) {
        values_.emplace_back(name, value);
        if (auto bound = bindings_->bind(name, value); !bound) {
            values_.pop_back();
            return Err(name + ": " + std::move(bound).unwrap_err());
        }
        return Ok(unit);
    }
    if (found->second == value) {
        return Ok(unit);
    }
    found->second = value;
    return bindings_->update(name, value);
}

Result<Unit, std::string> BatchPhysics::step() {
    program::ProgramInvocation invocation(*bindings_);
    auto called = invocation.call(*schedule_);
    if (!called) {
        return Err("physics step: " + std::move(called).unwrap_err());
    }
    return called.unwrap().wait();
}

Result<Unit, std::string> BatchPhysics::read(const std::string &name, void *data, usize size) const {
    const BatchStorage *storage = find(name);
    if (storage == nullptr) {
        return Err("the batch has no storage " + name);
    }
    if (size != storage->bytes) {
        return Err("storage " + name + " holds " + std::to_string(storage->bytes) + " bytes, not " +
                   std::to_string(size));
    }
    return readRange(name, data, size, 0);
}

Result<Unit, std::string> BatchPhysics::write(const std::string &name, const void *data, usize size) {
    const BatchStorage *storage = find(name);
    if (storage == nullptr) {
        return Err("the batch has no storage " + name);
    }
    if (size != storage->bytes) {
        return Err("storage " + name + " holds " + std::to_string(storage->bytes) + " bytes, not " +
                   std::to_string(size));
    }
    return writeRange(name, data, size, 0);
}

Result<std::vector<f64>, std::string> BatchPhysics::readReals(const std::string &name) const {
    const BatchStorage *storage = find(name);
    if (storage == nullptr || storage->dtype != real_) {
        return Err("the batch has no real storage " + name);
    }
    std::vector<f64> values;
    if (real_ == VERNON_DATA_F64) {
        values.resize(storage->bytes / sizeof(f64));
        if (auto copied = read(name, values.data(), storage->bytes); !copied) {
            return Err(std::move(copied).unwrap_err());
        }
        return Ok(std::move(values));
    }
    std::vector<f32> narrow(storage->bytes / sizeof(f32));
    if (auto copied = read(name, narrow.data(), storage->bytes); !copied) {
        return Err(std::move(copied).unwrap_err());
    }
    values.assign(narrow.begin(), narrow.end());
    return Ok(std::move(values));
}

Result<Unit, std::string> BatchPhysics::writeReals(const std::string &name, const std::vector<f64> &values) {
    const BatchStorage *storage = find(name);
    if (storage == nullptr || storage->dtype != real_) {
        return Err("the batch has no real storage " + name);
    }
    if (real_ == VERNON_DATA_F64) {
        return write(name, values.data(), values.size() * sizeof(f64));
    }
    std::vector<f32> narrow(values.size());
    std::transform(values.begin(), values.end(), narrow.begin(), [](f64 value) { return static_cast<f32>(value); });
    return write(name, narrow.data(), narrow.size() * sizeof(f32));
}

} // namespace vernon::physics
