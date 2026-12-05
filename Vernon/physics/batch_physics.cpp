#include "physics/batch_physics.h"

#include "asset/asset_service.h"
#include "program/core/program_invocation.h"
#include "program/core/program_provider.h"
#include "utils/file_io.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstring>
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

Option<usize> elementBytes(VernonDataType dtype) {
    switch (dtype) {
    case VERNON_DATA_F32:
    case VERNON_DATA_I32:
    case VERNON_DATA_U32:
        return Option<usize>(4);
    case VERNON_DATA_F64:
        return Option<usize>(8);
    default:
        return none;
    }
}

/// A scalar value a Program reads, bound with `ProgramBindingSet::bind(name, value)`, as opposed to a storage.
bool scalarValue(const program::ProgramParameter &parameter) {
    return parameter.kind == VERNON_PROGRAM_TENSOR && parameter.static_shape.empty();
}

std::vector<i64> rowMajorStrides(const std::vector<u64> &shape, usize element) {
    std::vector<i64> strides(shape.size());
    i64 stride = static_cast<i64>(element);
    for (usize axis = shape.size(); axis-- > 0;) {
        strides[axis] = stride;
        stride *= static_cast<i64>(shape[axis]);
    }
    return strides;
}

} // namespace

Result<std::shared_ptr<program::ProgramExecutable>, std::string> BatchPhysics::program(const std::string &program_id,
                                                                                       backend::DeviceRole role) {
    auto provider = asset::AssetService::provider<program::ProgramProvider>();
    if (!provider) {
        return Err(std::move(provider).unwrap_err());
    }
    auto asset = provider.unwrap().get().load(asset::AssetId(program_id), role);
    if (!asset) {
        return Err(std::move(asset).unwrap_err());
    }
    return asset.unwrap()->resolve();
}

Result<std::unique_ptr<BatchPhysics>, std::string>
BatchPhysics::create(std::vector<BatchProgram> programs, BatchHeader header, std::vector<BatchStorageSpec> storages,
                     std::vector<std::pair<std::string, u32>> values) {
    if (programs.empty()) {
        return Err(std::string("a batch runs at least one Program"));
    }
    std::unique_ptr<BatchPhysics> batch(new BatchPhysics());
    for (BatchProgram &program : programs) {
        if (program.executable == nullptr) {
            return Err("the batch's Program " + program.name + " has no executable");
        }
        if (!batch->programs_.empty()) {
            const Bound &first = batch->programs_.front();
            if (program.executable->backend() != first.executable->backend() ||
                program.executable->device() != first.executable->device()) {
                return Err("the batch's Program " + program.name + " runs on another device than " + first.name);
            }
        }
        if (batch->findProgram(program.name) != nullptr) {
            return Err("the batch has two Programs named " + program.name);
        }
        batch->programs_.push_back(Bound{std::move(program.name), std::move(program.executable), nullptr, nullptr});
    }
    batch->worlds_ = header.worlds;
    batch->substeps_ = header.substeps;
    batch->time_step_ = header.time_step;
    batch->real_ = header.real;
    batch->links_ = std::move(header.links);

    for (BatchStorageSpec &spec : storages) {
        bool read = false;
        for (const Bound &program : batch->programs_) {
            const program::ProgramParameter *parameter = program.executable->findParameter(spec.name);
            if (parameter == nullptr) {
                continue;
            }
            if (parameter->dtype != spec.dtype) {
                return Err(spec.name + " differs in type from the parameter of " + program.name);
            }
            read = true;
        }
        if (!read) {
            continue;
        }
        const Option<usize> element = elementBytes(spec.dtype);
        if (!element) {
            return Err(spec.name + " has no storage type");
        }
        usize bytes = *element;
        for (const u64 extent : spec.shape) {
            bytes *= extent;
        }
        if (spec.initial.empty()) {
            spec.initial.assign(bytes, 0);
        } else if (spec.initial.size() != bytes) {
            return Err(spec.name + " has " + std::to_string(spec.initial.size()) + " initial bytes, not " +
                       std::to_string(bytes));
        }
        auto memory = batch->allocate(spec.initial.data(), bytes);
        if (!memory) {
            return Err(spec.name + ": " + std::move(memory).unwrap_err());
        }
        batch->storages_.push_back(
            BatchStorage{spec.name, spec.dtype, std::move(spec.shape), bytes, std::move(memory).unwrap()});
    }
    batch->values_ = std::move(values);

    for (const Bound &program : batch->programs_) {
        std::string missing;
        for (const program::ProgramParameter &parameter : program.executable->parameters()) {
            if (parameter.kind != VERNON_PROGRAM_TENSOR) {
                continue;
            }
            const bool given = scalarValue(parameter)
                                   ? std::any_of(batch->values_.begin(), batch->values_.end(),
                                                 [&](const auto &value) { return value.first == parameter.name; })
                                   : batch->find(parameter.name) != nullptr;
            if (!given) {
                missing += (missing.empty() ? "" : ", ") + parameter.name;
            }
        }
        if (!missing.empty()) {
            return Err("the Program " + program.name + " reads " + missing + ", which the batch does not give");
        }
    }
    if (auto bound = batch->bindAll(); !bound) {
        return Err(std::move(bound).unwrap_err());
    }
    for (Bound &program : batch->programs_) {
        auto schedule = program::ProgramSchedule::link(program.executable);
        if (!schedule) {
            return Err(program.name + ": " + std::move(schedule).unwrap_err());
        }
        program.schedule = std::move(schedule).unwrap();
    }
    return Ok(std::move(batch));
}

Result<std::unique_ptr<BatchPhysics>, std::string> BatchPhysics::load(const std::filesystem::path &world_file,
                                                                      backend::DeviceRole role) {
    const auto failed = [&](const std::string &error) -> Result<std::unique_ptr<BatchPhysics>, std::string> {
        return Err(world_file.string() + ": " + error);
    };
    auto text = utils::readFile(world_file);
    if (!text) {
        return Err(std::move(text).unwrap_err());
    }
    const nlohmann::json world = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!world.is_object() || !world.contains("programs") || !world.at("programs").is_array() ||
        !world.contains("storages") || !world.at("storages").is_array() || !world.contains("data") ||
        !world.contains("worlds") || !world.contains("dt") || !world.contains("substeps") || !world.contains("real") ||
        !world.contains("links")) {
        return failed("not a physics world file");
    }
    auto data = utils::readFile(world_file.parent_path() / world.at("data").get<std::string>());
    if (!data) {
        return failed(std::move(data).unwrap_err());
    }
    const std::string &blob = data.unwrap();

    BatchHeader header;
    header.worlds = world.at("worlds").get<u32>();
    header.substeps = world.at("substeps").get<u32>();
    header.time_step = world.at("dt").get<f64>();
    auto real = dataType(world.at("real").get<std::string>());
    if (!real) {
        return failed(std::move(real).unwrap_err());
    }
    header.real = real.unwrap().first;
    header.links = world.at("links").get<std::vector<std::string>>();

    std::vector<BatchStorageSpec> storages;
    for (const nlohmann::json &entry : world.at("storages")) {
        BatchStorageSpec spec;
        spec.name = entry.value("name", std::string{});
        auto type = dataType(entry.value("dtype", std::string{}));
        if (!type) {
            return failed(spec.name + ": " + std::move(type).unwrap_err());
        }
        const auto [dtype, element_bytes] = type.unwrap();
        spec.dtype = dtype;
        spec.shape = entry.value("shape", std::vector<u64>{});
        usize bytes = element_bytes;
        for (const u64 extent : spec.shape) {
            bytes *= extent;
        }
        // A storage without an offset starts zeroed.
        if (entry.contains("offset")) {
            const usize offset = entry.at("offset").get<usize>();
            if (entry.value("bytes", usize{}) != bytes || offset + bytes > blob.size()) {
                return failed(spec.name + " overruns the world data");
            }
            const auto *begin = reinterpret_cast<const u8 *>(blob.data()) + offset;
            spec.initial.assign(begin, begin + bytes);
        }
        storages.push_back(std::move(spec));
    }
    std::vector<std::pair<std::string, u32>> values;
    if (world.contains("values")) {
        for (const auto &[name, value] : world.at("values").items()) {
            values.emplace_back(name, value.get<u32>());
        }
    }
    std::vector<BatchProgram> programs;
    for (const nlohmann::json &entry : world.at("programs")) {
        const std::string id = entry.value("id", std::string{});
        auto executable = program(id, role);
        if (!executable) {
            return failed(id + ": " + std::move(executable).unwrap_err());
        }
        programs.push_back(BatchProgram{entry.value("name", std::string{}), std::move(executable).unwrap()});
    }
    auto batch = create(std::move(programs), std::move(header), std::move(storages), std::move(values));
    if (!batch) {
        return failed(std::move(batch).unwrap_err());
    }
    return batch;
}

Result<BatchStorage::Memory, std::string> BatchPhysics::allocate(const void *data, usize size) const {
    const program::ProgramExecutable &executable = *programs_.front().executable;
    if (executable.backend() == VERNON_RUNTIME_CPU) {
        auto host = std::make_shared<std::vector<std::max_align_t>>((size + sizeof(std::max_align_t) - 1) /
                                                                    sizeof(std::max_align_t));
        if (size > 0) {
            std::memcpy(host->data(), data, size);
        }
        return Ok(BatchStorage::Memory(std::move(host)));
    }
    // A GPU kernel cannot read host memory.
    auto buffer = backend::DeviceBuffer::upload(executable.device(), data, size, VERNON_HAL_BUFFER_STORAGE,
                                                backend::hostReachableMemory(executable.device()));
    if (!buffer) {
        return Err(std::move(buffer).unwrap_err());
    }
    return Ok(BatchStorage::Memory(std::move(buffer).unwrap()));
}

Result<Unit, std::string> BatchPhysics::bindAll() {
    for (Bound &program : programs_) {
        program.bindings = std::make_unique<program::ProgramBindingSet>(program.executable);
        for (const BatchStorage &storage : storages_) {
            const program::ProgramParameter *parameter = program.executable->findParameter(storage.name);
            if (parameter == nullptr) {
                continue;
            }
            auto bound = [&]() -> Result<Unit, std::string> {
                if (const auto *host = std::get_if<std::shared_ptr<std::vector<std::max_align_t>>>(&storage.memory)) {
                    // Every Program binds the same host memory with its own access to it.
                    return program.bindings->bind(
                        storage.name, program::ProgramTensorView::host(
                                          (*host)->data(), storage.dtype, parameter->access, storage.shape,
                                          rowMajorStrides(storage.shape, *elementBytes(storage.dtype)), storage.bytes));
                }
                if (storage.dtype == VERNON_DATA_F64) {
                    return Err(std::string("a GPU Program holds no f64 storage"));
                }
                return program.bindings->bind(
                    storage.name, program::table(std::get<std::shared_ptr<backend::DeviceBuffer>>(storage.memory),
                                                 storage.dtype, storage.shape, 0, parameter->access));
            }();
            if (!bound) {
                return Err(program.name + ": " + storage.name + ": " + std::move(bound).unwrap_err());
            }
        }
        for (const auto &[name, value] : values_) {
            if (program.executable->findParameter(name) == nullptr) {
                continue;
            }
            if (auto bound = program.bindings->bind(name, value); !bound) {
                return Err(program.name + ": " + name + ": " + std::move(bound).unwrap_err());
            }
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

BatchPhysics::Bound *BatchPhysics::findProgram(const std::string &name) {
    const auto found =
        std::find_if(programs_.begin(), programs_.end(), [&](const Bound &program) { return program.name == name; });
    return found == programs_.end() ? nullptr : &*found;
}

Result<Unit, std::string> BatchPhysics::readRange(const std::string &name, void *data, usize size,
                                                  usize byte_offset) const {
    if (auto finished = finish(); !finished) {
        return finished;
    }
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
    const auto &host = std::get<std::shared_ptr<std::vector<std::max_align_t>>>(storage->memory);
    std::memcpy(data, reinterpret_cast<const u8 *>(host->data()) + byte_offset, size);
    return Ok(unit);
}

Result<Unit, std::string> BatchPhysics::writeRange(const std::string &name, const void *data, usize size,
                                                   usize byte_offset) {
    if (auto finished = finish(); !finished) {
        return finished;
    }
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
    auto &host = std::get<std::shared_ptr<std::vector<std::max_align_t>>>(storage->memory);
    std::memcpy(reinterpret_cast<u8 *>(host->data()) + byte_offset, data, size);
    return Ok(unit);
}

Result<Unit, std::string> BatchPhysics::resize(const std::string &name, std::vector<u64> shape, const void *data,
                                               usize size) {
    if (auto finished = finish(); !finished) {
        return finished;
    }
    BatchStorage *storage = findMutable(name);
    if (storage == nullptr) {
        return Err("the batch has no storage " + name);
    }
    u64 elements = 1;
    for (const u64 extent : shape) {
        elements *= extent;
    }
    if (shape.size() != storage->shape.size() || size == 0 || size != elements * *elementBytes(storage->dtype)) {
        return Err("storage " + name + " keeps its rank and holds whole elements, not " + std::to_string(size) +
                   " bytes");
    }
    // Checked before the old memory goes, so that a refused shape leaves the batch bound as it was.
    if (auto readable = checkShape(name, shape); !readable) {
        return readable;
    }
    auto memory = allocate(data, size);
    if (!memory) {
        return Err(name + ": " + std::move(memory).unwrap_err());
    }
    storage->memory = std::move(memory).unwrap();
    storage->shape = std::move(shape);
    storage->bytes = size;
    return bindAll();
}

Result<Unit, std::string> BatchPhysics::checkShape(const std::string &name, const std::vector<u64> &shape) const {
    for (const Bound &program : programs_) {
        const program::ProgramParameter *parameter = program.executable->findParameter(name);
        if (parameter == nullptr || parameter->static_shape.empty()) {
            continue;
        }
        if (parameter->static_shape.size() != shape.size()) {
            return Err(program.name + " reads storage " + name + " at another rank");
        }
        for (usize axis = 0; axis < shape.size(); ++axis) {
            const u64 fixed = parameter->static_shape[axis];
            if (fixed != 0 && fixed != shape[axis]) {
                return Err(program.name + " reads storage " + name + " at a fixed extent " + std::to_string(fixed) +
                           " along axis " + std::to_string(axis));
            }
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> BatchPhysics::share(const std::vector<BatchStorage> &shared) {
    if (auto finished = finish(); !finished) {
        return finished;
    }
    // Every storage is checked before any is bound, so that a refused one leaves the batch bound as it was.
    for (const BatchStorage &source : shared) {
        const BatchStorage *storage = find(source.name);
        if (storage == nullptr) {
            return Err("the batch has no storage " + source.name);
        }
        if (source.dtype != storage->dtype || source.shape.size() != storage->shape.size() ||
            source.memory.index() != storage->memory.index()) {
            return Err("storage " + source.name + " is shared at another cell type, rank or kind of memory");
        }
        if (auto readable = checkShape(source.name, source.shape); !readable) {
            return readable;
        }
    }
    bool changed = false;
    for (const BatchStorage &source : shared) {
        BatchStorage &storage = *findMutable(source.name);
        if (storage.memory == source.memory && storage.shape == source.shape) {
            continue;
        }
        storage.memory = source.memory;
        storage.shape = source.shape;
        storage.bytes = source.bytes;
        changed = true;
    }
    return changed ? bindAll() : Ok(unit);
}

Result<Unit, std::string> BatchPhysics::setValue(const std::string &name, u32 value) {
    if (auto finished = finish(); !finished) {
        return finished;
    }
    const bool read = std::any_of(programs_.begin(), programs_.end(), [&](const Bound &program) {
        const program::ProgramParameter *parameter = program.executable->findParameter(name);
        return parameter != nullptr && scalarValue(*parameter);
    });
    if (!read) {
        return Err("no Program of the batch reads the value " + name);
    }
    const auto found =
        std::find_if(values_.begin(), values_.end(), [&](const auto &entry) { return entry.first == name; });
    const bool fresh = found == values_.end();
    if (!fresh && found->second == value) {
        return Ok(unit);
    }
    if (fresh) {
        values_.emplace_back(name, value);
    } else {
        found->second = value;
    }
    for (Bound &program : programs_) {
        if (program.executable->findParameter(name) == nullptr) {
            continue;
        }
        auto bound = fresh ? program.bindings->bind(name, value) : program.bindings->update(name, value);
        if (!bound) {
            return Err(program.name + ": " + name + ": " + std::move(bound).unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> BatchPhysics::invoke(Bound &program) {
    if (auto finished = finish(); !finished) {
        return finished;
    }
    program::ProgramInvocation invocation(*program.bindings);
    auto called = invocation.call(*program.schedule);
    if (!called) {
        return Err(program.name + ": " + std::move(called).unwrap_err());
    }
    return called.unwrap().wait();
}

Result<Unit, std::string> BatchPhysics::step() { return invoke(programs_.front()); }

Result<Unit, std::string> BatchPhysics::submit() {
    Bound &program = programs_.front();
    program::ProgramInvocation invocation(*program.bindings);
    auto called = invocation.call(*program.schedule);
    if (!called) {
        return Err(program.name + ": " + std::move(called).unwrap_err());
    }
    // The step before is waited for only after this one is recorded, so the device never idles between them.
    Option<program::ProgramScheduleCall> before = std::move(in_flight_);
    in_flight_ = std::move(called).unwrap();
    if (before) {
        if (auto waited = before->wait(); !waited) {
            return Err(program.name + ": " + std::move(waited).unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> BatchPhysics::finish() const {
    if (!in_flight_) {
        return Ok(unit);
    }
    Option<program::ProgramScheduleCall> call = std::move(in_flight_);
    in_flight_ = none;
    return call->wait();
}

Result<Unit, std::string> BatchPhysics::run(const std::string &name) {
    Bound *program = findProgram(name);
    if (program == nullptr) {
        return Err("the batch has no Program " + name);
    }
    return invoke(*program);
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

Result<std::vector<f64>, std::string> BatchPhysics::readRealRange(const std::string &name, usize first,
                                                                  usize count) const {
    const BatchStorage *storage = find(name);
    if (storage == nullptr || storage->dtype != real_) {
        return Err("the batch has no real storage " + name);
    }
    std::vector<f64> values(count);
    if (real_ == VERNON_DATA_F64) {
        if (auto copied = readRange(name, values.data(), count * sizeof(f64), first * sizeof(f64)); !copied) {
            return Err(std::move(copied).unwrap_err());
        }
        return Ok(std::move(values));
    }
    std::vector<f32> narrow(count);
    if (auto copied = readRange(name, narrow.data(), count * sizeof(f32), first * sizeof(f32)); !copied) {
        return Err(std::move(copied).unwrap_err());
    }
    values.assign(narrow.begin(), narrow.end());
    return Ok(std::move(values));
}

Result<Unit, std::string> BatchPhysics::writeRealRange(const std::string &name, usize first,
                                                       const std::vector<f64> &values) {
    const BatchStorage *storage = find(name);
    if (storage == nullptr || storage->dtype != real_) {
        return Err("the batch has no real storage " + name);
    }
    if (real_ == VERNON_DATA_F64) {
        return writeRange(name, values.data(), values.size() * sizeof(f64), first * sizeof(f64));
    }
    std::vector<f32> narrow(values.size());
    std::transform(values.begin(), values.end(), narrow.begin(), [](f64 value) { return static_cast<f32>(value); });
    return writeRange(name, narrow.data(), narrow.size() * sizeof(f32), first * sizeof(f32));
}

} // namespace vernon::physics
