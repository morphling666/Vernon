#ifndef VERNON_ASSET_HANDLE_H
#define VERNON_ASSET_HANDLE_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <memory>
#include <string>
#include <utility>

namespace vernon::asset {

class AssetId {
public:
    AssetId() = default;
    explicit AssetId(std::string value) : value_(std::move(value)) {}

    const std::string &string() const { return value_; }
    bool empty() const { return value_.empty(); }

    Result<Unit, std::string> validate() const {
        if (value_.empty() || value_.front() == '/' || value_.back() == '/' || value_.find('\\') != std::string::npos ||
            value_.find("..") != std::string::npos || value_.find("//") != std::string::npos) {
            return Err("Asset id must be a non-empty normalized logical path: " + value_);
        }
        return Ok(unit);
    }

    friend bool operator==(const AssetId &left, const AssetId &right) { return left.value_ == right.value_; }

private:
    std::string value_;
};

struct AssetLoadOptions {
    bool allow_compile{true};
};

template <typename T> class AssetHandle {
public:
    AssetHandle() = default;
    AssetHandle(AssetId id, std::shared_ptr<T> resource, u64 content_hash = 0, u64 revision = 1)
        : id_(std::move(id)), resource_(std::move(resource)), content_hash_(content_hash), revision_(revision) {}

    explicit operator bool() const { return resource_ != nullptr; }
    T *operator->() { return resource_.get(); }
    const T *operator->() const { return resource_.get(); }
    T &operator*() { return *resource_; }
    const T &operator*() const { return *resource_; }

    const AssetId &id() const { return id_; }
    const std::shared_ptr<T> &shared() const { return resource_; }
    u64 contentHash() const { return content_hash_; }
    u64 revision() const { return revision_; }

private:
    AssetId id_;
    std::shared_ptr<T> resource_;
    u64 content_hash_{0};
    u64 revision_{0};
};

} // namespace vernon::asset

#endif
