#include "render/scene/geometry_table.h"

namespace vernon::render {

Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc) {
    if (desc.kind == nullptr) {
        return Err(std::string("Geometry needs a kind"));
    }
    const std::string &name = desc.kind->name();
    const auto registered = geometryKind(name);
    if (!registered || registered.unwrap() != desc.kind) {
        return Err("geometry kind " + name + " is not registered");
    }
    if (desc.input == nullptr) {
        return Err(name + " geometry needs an input");
    }
    if (desc.usage == GeometryUsage::Dynamic && !desc.kind->dynamic()) {
        return Err(name + " geometry cannot be dynamic");
    }
    auto content = desc.kind->make(*desc.input);
    if (!content) {
        return Err(std::move(content).unwrap_err());
    }
    GeometryContent &made = content.unwrap();
    return Ok(
        Geometry{desc.kind, desc.input, std::move(made.sections), made.bounds, desc.usage, 0, std::move(made.payload)});
}

GeometryDesc describe(const Geometry &geometry) { return {geometry.kind, geometry.input, geometry.usage}; }

Result<Unit, std::string> checkWrite(const Geometry &current, const Geometry &next) {
    if (current.usage != GeometryUsage::Dynamic || next.usage != GeometryUsage::Dynamic) {
        return Err(std::string("Only a dynamic geometry can be written in place"));
    }
    if (current.kind != next.kind) {
        return Err(std::string("A geometry write must keep the kind; a new kind is a new revision"));
    }
    return current.kind->checkWrite(current, next);
}

namespace {

Result<Geometry, std::string> written(const Geometry &current, Geometry next) {
    auto writable = checkWrite(current, next);
    if (!writable) {
        return Err(std::move(writable).unwrap_err());
    }
    next.writes = current.writes + 1;
    return Ok(std::move(next));
}

} // namespace

Result<Geometry, std::string> writeGeometry(const Geometry &current, std::shared_ptr<const GeometryInput> input) {
    if (current.usage != GeometryUsage::Dynamic) {
        return Err(std::string("Only a dynamic geometry can be written in place"));
    }
    auto geometry = makeGeometry({current.kind, std::move(input), current.usage});
    if (!geometry) {
        return geometry;
    }
    return written(current, std::move(geometry).unwrap());
}

Result<Unit, std::string> validateGeometry(const Geometry &geometry) {
    auto rebuilt = makeGeometry(describe(geometry));
    if (!rebuilt) {
        return Err(std::move(rebuilt).unwrap_err());
    }
    if (geometry.usage == GeometryUsage::Static && geometry.writes != 0) {
        return Err(std::string("a static geometry was written in place"));
    }
    const Geometry &expected = rebuilt.unwrap();
    if (expected.sections != geometry.sections) {
        return Err(std::string("its sections are stale"));
    }
    if (expected.bounds != geometry.bounds) {
        return Err(std::string("its bounds are stale"));
    }
    if (!geometry.kind->samePayload(expected.payload.get(), geometry.payload.get())) {
        return Err(std::string("its payload is stale"));
    }
    return Ok(unit);
}

Result<GeometryHandle, std::string> GeometryTable::add(const GeometryDesc &desc) {
    auto geometry = makeGeometry(desc);
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.add(std::move(geometry).unwrap());
}

Result<Unit, std::string> GeometryTable::set(GeometryHandle handle, const GeometryDesc &desc) {
    if (!rows_.contains(handle)) {
        return Err(std::string("Table handle is stale or invalid"));
    }
    auto geometry = makeGeometry(desc);
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.replace(handle, std::move(geometry).unwrap());
}

Result<Unit, std::string> GeometryTable::write(GeometryHandle handle, std::shared_ptr<const GeometryInput> input) {
    const ConstOptionRef<Row> row = rows_.find(handle);
    if (!row) {
        return Err(std::string("Table handle is stale or invalid"));
    }
    auto geometry = writeGeometry(row->get().value, std::move(input));
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.overwrite(handle, std::move(geometry).unwrap());
}

Result<GeometryHandle, std::string> GeometryTable::add(Geometry made) {
    made.writes = 0;
    return rows_.add(std::move(made));
}

Result<Unit, std::string> GeometryTable::set(GeometryHandle handle, Geometry made) {
    if (!rows_.contains(handle)) {
        return Err(std::string("Table handle is stale or invalid"));
    }
    made.writes = 0;
    return rows_.replace(handle, std::move(made));
}

Result<Unit, std::string> GeometryTable::write(GeometryHandle handle, Geometry made) {
    const ConstOptionRef<Row> row = rows_.find(handle);
    if (!row) {
        return Err(std::string("Table handle is stale or invalid"));
    }
    auto geometry = written(row->get().value, std::move(made));
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return rows_.overwrite(handle, std::move(geometry).unwrap());
}

Result<Unit, std::string> GeometryTable::validate() const {
    auto table = rows_.validate();
    if (!table) {
        return table;
    }
    for (const Row &row : rows_.rows()) {
        auto valid = validateGeometry(row.value);
        if (!valid) {
            return Err("Geometry row is invalid: " + valid.unwrap_err());
        }
    }
    return Ok(unit);
}

} // namespace vernon::render
