#include "skin.h"

namespace vernon {

SkinComponent::SkinComponent(std::vector<utils::Transform3f *> joints, utils::Transform3f *skeleton, std::string name)
    : name_(std::move(name)), joints_(std::move(joints)), skeleton_(skeleton) {
    // Use identity if not given
    inv_bind_mat_.resize(joints.size(), Eigen::Matrix4f::Identity());
}

SkinComponent::SkinComponent(std::vector<utils::Transform3f *> joints, std::vector<Eigen::Matrix4f> inv_bind,
                             utils::Transform3f *skeleton, std::string name)
    : name_(std::move(name)), joints_(std::move(joints)), inv_bind_mat_(std::move(inv_bind)), skeleton_(skeleton) {}

const std::string &SkinComponent::name() const { return name_; }

u32 SkinComponent::jointCount() const { return joints_.size(); }

const std::vector<utils::Transform3f *> &SkinComponent::joints() const { return joints_; }

const std::vector<Eigen::Matrix4f> &SkinComponent::invBindMatrix() const { return inv_bind_mat_; }

// --- JointHierarchy ---

void JointHierarchy::addJoint(const std::string &name, const std::string &parent) {
    if (name_to_index_.count(name) != 0) {
        return;
    }
    int idx = static_cast<int>(index_to_name_.size());
    index_to_name_.push_back(name);
    name_to_index_[name] = idx;
    graph_.addNode(name);
    if (!parent.empty()) {
        graph_.addEdge(parent, name);
    }
}

int JointHierarchy::jointCount() const { return static_cast<int>(index_to_name_.size()); }

int JointHierarchy::findJoint(const std::string &name) const {
    auto iter = name_to_index_.find(name);
    if (iter != name_to_index_.end()) {
        return iter->second;
    }
    return -1;
}

const std::string &JointHierarchy::jointName(int index) const {
    static const std::string empty;
    if (index < 0 || index >= static_cast<int>(index_to_name_.size())) {
        return empty;
    }
    return index_to_name_[index];
}

int JointHierarchy::parentIndex(int index) const {
    if (index < 0 || index >= static_cast<int>(index_to_name_.size())) {
        return -1;
    }
    const auto &preds = graph_.pred(index_to_name_[index]);
    if (preds.empty()) {
        return -1;
    }
    auto iter = name_to_index_.find(preds.begin()->first);
    if (iter != name_to_index_.end()) {
        return iter->second;
    }
    return -1;
}

std::vector<std::string> JointHierarchy::roots() const {
    std::vector<std::string> result;
    for (const auto &[name, node] : graph_.nodes()) {
        if (node->in_degree == 0) {
            result.push_back(name);
        }
    }
    return result;
}

// --- JointNameResolver ---

int JointNameResolver::resolve(const std::string &source_name, const JointHierarchy &target) const {
    // 1. Explicit remap (highest priority)
    auto remap_it = remap_table_.find(source_name);
    if (remap_it != remap_table_.end()) {
        int idx = target.findJoint(remap_it->second);
        if (idx >= 0) {
            return idx;
        }
    }

    // 2. Exact match
    int idx = target.findJoint(source_name);
    if (idx >= 0) {
        return idx;
    }

    // 3. Prefix-stripped match on the source name
    std::string stripped_source = stripPrefixes(source_name);
    if (stripped_source != source_name) {
        idx = target.findJoint(stripped_source);
        if (idx >= 0) {
            return idx;
        }
    }

    // 4. Try stripping prefixes on each target joint and compare
    for (int joint = 0; joint < target.jointCount(); ++joint) {
        std::string stripped_target = stripPrefixes(target.jointName(joint));
        if (stripped_target == stripped_source) {
            return joint;
        }
    }

    return -1;
}

void JointNameResolver::addRemap(const std::string &from, const std::string &target_name) {
    remap_table_[from] = target_name;
}

void JointNameResolver::addPrefixStrip(const std::string &prefix) { strip_prefixes_.push_back(prefix); }

std::string JointNameResolver::stripPrefixes(const std::string &name) const {
    std::string result = name;
    for (const auto &prefix : strip_prefixes_) {
        if (result.size() > prefix.size() && result.compare(0, prefix.size(), prefix) == 0) {
            result = result.substr(prefix.size());
        }
    }
    return result;
}

} // namespace vernon
