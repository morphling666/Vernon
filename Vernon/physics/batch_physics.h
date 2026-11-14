#ifndef VERNON_PHYSICS_BATCH_PHYSICS_H
#define VERNON_PHYSICS_BATCH_PHYSICS_H

#include "backends/device_buffer.h"
#include "program/core/program_asset.h"
#include "program/core/program_binding.h"
#include "program/core/program_schedule.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <filesystem>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace vernon::physics {

/// One storage of a batch, bound to its Step under `name`, its dotted leaf in the Step's arguments.
struct BatchStorage {
    /// Host memory for a CPU Step; a device buffer for a GPU Step, whose Programs bind only device resources.
    using Memory = std::variant<program::ProgramTensor, std::shared_ptr<backend::DeviceBuffer>>;

    std::string name;
    VernonDataType dtype{};
    std::vector<u64> shape;
    usize bytes{};
    Memory memory;
};

/// Worlds stepped by a cooked Step Program: one world template's batch (frontend/python/engine/physics/programs.py),
/// or the engine world's pools at a capacity tier (world_step.py). The world file names every storage the Step binds
/// and holds their initial contents, so the batch holds no physics of its own: callers read and write storages by their
/// leaf names, such as `state.q`, `control.command` and `sensors.contact_forces`, laid out as those files document.
/// A storage the Step's Program does not read is not allocated.
class BatchPhysics {
public:
    BatchPhysics(const BatchPhysics &) = delete;
    BatchPhysics &operator=(const BatchPhysics &) = delete;

    /// Loads the Step `program_id` through the asset service and allocates and binds the storages of the world file
    /// at `world_file`.
    static Result<std::unique_ptr<BatchPhysics>, std::string> load(const std::string &program_id,
                                                                   const std::filesystem::path &world_file);

    u32 worlds() const { return worlds_; }
    f64 timeStep() const { return time_step_; }
    u32 substeps() const { return substeps_; }
    /// The scalar type of every real storage, f32 or f64.
    VernonDataType real() const { return real_; }
    const std::vector<std::string> &links() const { return links_; }
    const std::vector<BatchStorage> &storages() const { return storages_; }
    const BatchStorage *find(const std::string &name) const;

    /// Advances every world by one time step of `substeps()` substeps.
    Result<Unit, std::string> step();

    /// Copies storage `name` into `data`, which holds exactly its bytes.
    Result<Unit, std::string> read(const std::string &name, void *data, usize size) const;
    /// Overwrites storage `name` with `data`, which holds exactly its bytes.
    Result<Unit, std::string> write(const std::string &name, const void *data, usize size);
    /// Copies `size` bytes of storage `name` from `byte_offset` into `data`.
    Result<Unit, std::string> readRange(const std::string &name, void *data, usize size, usize byte_offset) const;
    /// Overwrites `size` bytes of storage `name` from `byte_offset` with `data`.
    Result<Unit, std::string> writeRange(const std::string &name, const void *data, usize size, usize byte_offset);
    /// Reallocates storage `name` at `shape`, holding `data`, which has exactly its bytes, and binds it in place of the
    /// old one.
    Result<Unit, std::string> resize(const std::string &name, std::vector<u64> shape, const void *data, usize size);
    /// Sets the Step's scalar parameter `name`, as the world file's `values` do.
    Result<Unit, std::string> setValue(const std::string &name, u32 value);
    /// Real storage `name`'s values, widened from `real()`.
    Result<std::vector<f64>, std::string> readReals(const std::string &name) const;
    /// Overwrites real storage `name`, which holds exactly as many values, narrowed to `real()`.
    Result<Unit, std::string> writeReals(const std::string &name, const std::vector<f64> &values);

    template <typename T> Result<std::vector<T>, std::string> read(const std::string &name) const {
        const BatchStorage *storage = find(name);
        if (storage == nullptr) {
            return Err("the batch has no storage " + name);
        }
        std::vector<T> values(storage->bytes / sizeof(T));
        auto copied = read(name, values.data(), values.size() * sizeof(T));
        if (!copied) {
            return Err(std::move(copied).unwrap_err());
        }
        return Ok(std::move(values));
    }

private:
    BatchPhysics() = default;

    BatchStorage *findMutable(const std::string &name);
    Result<BatchStorage::Memory, std::string> allocate(const std::string &name, const std::vector<u64> &shape,
                                                       const void *data, usize size) const;
    /// Binds every storage and value afresh, since a binding set binds each parameter once.
    Result<Unit, std::string> bindAll();

    std::shared_ptr<program::ProgramExecutable> executable_;
    std::unique_ptr<program::ProgramSchedule> schedule_;
    std::unique_ptr<program::ProgramBindingSet> bindings_;
    std::vector<BatchStorage> storages_;
    std::vector<std::pair<std::string, u32>> values_;
    std::vector<std::string> links_;
    u32 worlds_{};
    u32 substeps_{};
    f64 time_step_{};
    VernonDataType real_{VERNON_DATA_F64};
};

} // namespace vernon::physics

#endif
