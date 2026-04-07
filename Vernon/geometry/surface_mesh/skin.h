#ifndef VERNON_SKIN_H
#define VERNON_SKIN_H

#include "utils/event.h"
#include "utils/graph.h"
#include "utils/transform.hpp"
#include "utils/types.h"
#include <Eigen/Eigen>
#include <string>

namespace vernon {

enum class TransformChannel : u8 { Translation, Scale, Rotation };

struct SkinJointsUpdate {};

class SkinComponent : public utils::EventBundle {
public:
    SkinComponent(std::vector<utils::Transform3f *> joints, utils::Transform3f *skeleton = nullptr,
                  std::string name = "");
    SkinComponent(std::vector<utils::Transform3f *> joints, std::vector<Eigen::Matrix4f> inv_bind,
                  utils::Transform3f *skeleton = nullptr, std::string name = "");

    const std::string &name() const;

    u32 jointCount() const;

    const std::vector<utils::Transform3f *> &joints() const;

    const std::vector<Eigen::Matrix4f> &invBindMatrix() const;

private:
    std::string name_;
    // global node id
    utils::Transform3f *skeleton_{nullptr};
    std::vector<utils::Transform3f *> joints_;
    std::vector<Eigen::Matrix4f> inv_bind_mat_;
};

/// Pure joint hierarchy: names, parent-child relationships (via DirectedGraph),
/// and an index layer for O(1) joint_index lookup during animation evaluation.
/// No dependencies on Scene, SkinComponent, or physics types.
class JointHierarchy {
public:
    JointHierarchy() = default;

    /// Add a joint. If parent is non-empty, an edge parent -> name is created.
    void addJoint(const std::string &name, const std::string &parent = "");

    int jointCount() const;
    int findJoint(const std::string &name) const;
    const std::string &jointName(int index) const;
    int parentIndex(int index) const;

    utils::DirectedGraph<std::string> &graph() { return graph_; }
    const utils::DirectedGraph<std::string> &graph() const { return graph_; }

    template <typename Func> void dfs(const std::string &root, Func &&func) {
        graph_.DFS(root, std::forward<Func>(func));
    }

    /// Return names of all root joints (in_degree == 0).
    std::vector<std::string> roots() const;

private:
    utils::DirectedGraph<std::string> graph_;
    std::vector<std::string> index_to_name_;
    std::unordered_map<std::string, int> name_to_index_;
};

/// Resolves joint names between different hierarchies (for retargeting),
/// supporting exact match, prefix stripping, and explicit remapping.
class JointNameResolver {
public:
    /// Resolve a source joint name to an index in the target hierarchy.
    /// Returns -1 if no match is found.
    /// Priority: explicit remap -> exact match -> prefix-stripped match.
    int resolve(const std::string &source_name, const JointHierarchy &target) const;

    void addRemap(const std::string &from, const std::string &target_name);
    void addPrefixStrip(const std::string &prefix);

private:
    std::string stripPrefixes(const std::string &name) const;

    std::unordered_map<std::string, std::string> remap_table_;
    std::vector<std::string> strip_prefixes_;
};

} // namespace vernon

#endif // SKIN_H
