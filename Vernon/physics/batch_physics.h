#ifndef VERNON_PHYSICS_BATCH_PHYSICS_H
#define VERNON_PHYSICS_BATCH_PHYSICS_H

#include "backends/device_buffer.h"
#include "program/core/program_asset.h"
#include "program/core/program_binding.h"
#include "program/core/program_invocation.h"
#include "program/core/program_provider.h"
#include "program/core/program_schedule.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <cstddef>
#include <filesystem>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace vernon::physics {

/// One storage of a batch, bound under `name`, its dotted leaf in the arguments, to every Program of the batch that
/// reads it.
struct BatchStorage {
    /// Host memory, row-major, for CPU Programs; a device buffer for GPU Programs, which bind only device resources.
    using Memory = std::variant<std::shared_ptr<std::vector<std::max_align_t>>, std::shared_ptr<backend::DeviceBuffer>>;

    std::string name;
    VernonDataType dtype{};
    std::vector<u64> shape;
    usize bytes{};
    Memory memory;
};

/// A storage to allocate for a batch: its leaf name, cell type, shape and initial bytes, zeros when `initial` is empty.
struct BatchStorageSpec {
    std::string name;
    VernonDataType dtype{};
    std::vector<u64> shape;
    std::vector<u8> initial;
};

/// What a batch's storages do not say: how many worlds they hold, the substeps and time step of one step, the real
/// scalar type and the names of a world template's links.
struct BatchHeader {
    u32 worlds{1};
    u32 substeps{1};
    f64 time_step{};
    VernonDataType real{VERNON_DATA_F64};
    std::vector<std::string> links;
};

/// A Program of a batch, run by `name`.
struct BatchProgram {
    std::string name;
    std::shared_ptr<program::ProgramExecutable> executable;
};

/// Worlds stepped by cooked Programs over one set of storages: the engine world's pools at a capacity tier
/// (world_step.py), whose storages the physics System lays out, a deformable tier's (deformable_tiers.py) or an
/// authored continuum's, whose world file holds them. The first Program is the step; the others, such as a
/// deformable tier's spawn, run by name over the same storages. The batch holds no physics of its own: callers read
/// and write storages by their leaf names, such as `state.q`, `control.command` and `sensors.contact_forces`. A
/// storage no Program reads is not allocated, and every storage and scalar value a Program reads must be given.
class BatchPhysics {
public:
    BatchPhysics(const BatchPhysics &) = delete;
    BatchPhysics &operator=(const BatchPhysics &) = delete;

    /// `role`'s copy of the Program `program_id`, through the asset service.
    static Result<std::shared_ptr<program::ProgramExecutable>, std::string> program(const std::string &program_id,
                                                                                    program::DeviceRole role);
    /// Allocates `storages` on the Programs' device, which they share, and binds them and `values` by name to each
    /// Program that reads them.
    static Result<std::unique_ptr<BatchPhysics>, std::string> create(std::vector<BatchProgram> programs,
                                                                     BatchHeader header,
                                                                     std::vector<BatchStorageSpec> storages,
                                                                     std::vector<std::pair<std::string, u32>> values);
    /// `create` for the Programs, header, storages and values of the world file at `world_file`, the Programs on
    /// `role`'s device through the asset service.
    static Result<std::unique_ptr<BatchPhysics>, std::string> load(const std::filesystem::path &world_file,
                                                                   program::DeviceRole role);

    u32 worlds() const { return worlds_; }
    f64 timeStep() const { return time_step_; }
    u32 substeps() const { return substeps_; }
    /// The scalar type of every real storage, f32 or f64.
    VernonDataType real() const { return real_; }
    const std::vector<std::string> &links() const { return links_; }
    const std::vector<BatchStorage> &storages() const { return storages_; }
    const BatchStorage *find(const std::string &name) const;

    /// Advances every world by one time step of `substeps()` substeps: one run of the first Program.
    Result<Unit, std::string> step();
    /// `step` without waiting for it, so the host records the next step while the device runs this one. One step
    /// stays in flight: submitting waits for the step before it once this one is recorded. A device that orders its
    /// queue with the caller's (CUDA's legacy stream) sees writes the caller queued before the call.
    Result<Unit, std::string> submit();
    /// Waits for the step in flight, if any. Reading, writing, resizing, setting a value and running finish first.
    Result<Unit, std::string> finish() const;
    /// One run of the Program `name`.
    Result<Unit, std::string> run(const std::string &name);

    /// Copies storage `name` into `data`, which holds exactly its bytes.
    Result<Unit, std::string> read(const std::string &name, void *data, usize size) const;
    /// Overwrites storage `name` with `data`, which holds exactly its bytes.
    Result<Unit, std::string> write(const std::string &name, const void *data, usize size);
    /// Copies `size` bytes of storage `name` from `byte_offset` into `data`.
    Result<Unit, std::string> readRange(const std::string &name, void *data, usize size, usize byte_offset) const;
    /// Overwrites `size` bytes of storage `name` from `byte_offset` with `data`.
    Result<Unit, std::string> writeRange(const std::string &name, const void *data, usize size, usize byte_offset);
    /// Reallocates storage `name` at `shape`, holding `data`, which has exactly its bytes, and binds it in place of the
    /// old one. The rank stays; an axis changes only where every Program that reads the storage declares it dynamic.
    Result<Unit, std::string> resize(const std::string &name, std::vector<u64> shape, const void *data, usize size);
    /// Binds each of `shared`, another batch's storage on this batch's device, as this batch's storage of its `name`,
    /// so both batches' Programs read and write one memory. A storage keeps its cell type and rank, and changes shape
    /// as `resize` allows; one bound to that memory at that shape already stays. Neither batch orders its Programs
    /// after the other's submitted step (`submit`): the caller finishes it before the other runs.
    Result<Unit, std::string> share(const std::vector<BatchStorage> &shared);
    /// Sets the scalar parameter `name` of every Program that reads it.
    Result<Unit, std::string> setValue(const std::string &name, u32 value);
    /// Real storage `name`'s values, widened from `real()`.
    Result<std::vector<f64>, std::string> readReals(const std::string &name) const;
    /// Overwrites real storage `name`, which holds exactly as many values, narrowed to `real()`.
    Result<Unit, std::string> writeReals(const std::string &name, const std::vector<f64> &values);
    /// `count` values of real storage `name` from its value `first`, widened from `real()`.
    Result<std::vector<f64>, std::string> readRealRange(const std::string &name, usize first, usize count) const;
    /// Overwrites real storage `name`'s values from its value `first` with `values`, narrowed to `real()`.
    Result<Unit, std::string> writeRealRange(const std::string &name, usize first, const std::vector<f64> &values);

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
    struct Bound {
        std::string name;
        std::shared_ptr<program::ProgramExecutable> executable;
        std::unique_ptr<program::ProgramSchedule> schedule;
        std::unique_ptr<program::ProgramBindingSet> bindings;
    };

    BatchPhysics() = default;

    BatchStorage *findMutable(const std::string &name);
    Bound *findProgram(const std::string &name);
    Result<BatchStorage::Memory, std::string> allocate(const void *data, usize size) const;
    /// Whether every Program that reads storage `name` reads it at `shape`'s rank and fixed extents.
    Result<Unit, std::string> checkShape(const std::string &name, const std::vector<u64> &shape) const;
    /// Binds every storage and value afresh, since a binding set binds each parameter once.
    Result<Unit, std::string> bindAll();
    Result<Unit, std::string> invoke(Bound &program);

    std::vector<Bound> programs_;
    std::vector<BatchStorage> storages_;
    std::vector<std::pair<std::string, u32>> values_;
    std::vector<std::string> links_;
    u32 worlds_{};
    u32 substeps_{};
    f64 time_step_{};
    VernonDataType real_{VERNON_DATA_F64};
    // Last, so that it is destroyed first: destroying a call waits for it, before the storages it runs on go.
    mutable Option<program::ProgramScheduleCall> in_flight_;
};

} // namespace vernon::physics

#endif
