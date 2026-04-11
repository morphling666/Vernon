#include "mesh_preprocessor.h"
#include "render/camera.h"

namespace vernon {
namespace render {

void MeshPreProcessor::collectFromRenderer(Renderer *renderer) {
    if (renderer->category() != DataCategory::Mesh)
        return;

    utils::EventBundle::connect<BatchAdded>(
        renderer, this, [this](const BatchAdded &event) { addComponent(event.comp, event.key, event.draw_mode); });
    utils::EventBundle::connect<BatchRemoved>(
        renderer, this, [this](const BatchRemoved &event) { removeComponent(event.comp, event.key); });
    utils::EventBundle::connect<BatchRemovedAll>(
        renderer, this, [this](const BatchRemovedAll &event) { removeComponentAll(event.comp); });
    utils::EventBundle::connect<BuffersInvalidated>(
        renderer, this, [this](const BuffersInvalidated &event) { rebuildEmitter(event.key); });

    auto view = renderer->collect();
    auto *batches = static_cast<const MeshRenderBatch *>(view.data);
    for (usize i = 0; i < view.count; ++i) {
        for (const auto *comp : batches[i].components) {
            addComponent(comp, batches[i].key, batches[i].draw_mode);
        }
    }
}

void MeshPreProcessor::addComponent(const Primitive3f *comp, const InstanceKey &key, DrawMode draw_mode) {
    auto &keys = comp_to_keys_[comp];
    if (std::find(keys.begin(), keys.end(), key) != keys.end())
        return;
    bool first_key = keys.empty();
    keys.push_back(key);
    auto &group = groups_[key];
    group.key = key;
    group.draw_mode = draw_mode;
    group.all_components.insert(comp);

    if (group.emitter.empty()) {
        for (const auto &[tag, sbo] : *key.stream_buffers) {
            group.emitter.addStreamBuffer(sbo);
        }
        group.emitter.setIndexBuffer(*key.index_buffer);
    }

    if (first_key) {
        auto *mutable_comp = const_cast<Primitive3f *>(comp);
        utils::EventBundle::connect<Primitive3f::TransformUpdate>(
            mutable_comp, this, [this, comp](const Primitive3f::TransformUpdate &) { onTransformUpdate(comp); },
            utils::DeferMode::Coalesce);
    }
}

void MeshPreProcessor::eraseGroupIfEmpty(const InstanceKey &key) {
    auto git = groups_.find(key);
    if (git != groups_.end() && git->second.all_components.empty()) {
        git->second.emitter.clear();
        groups_.erase(git);
    }
}

void MeshPreProcessor::rebuildEmitter(const InstanceKey &key) {
    auto git = groups_.find(key);
    if (git == groups_.end()) {
        return;
    }
    auto &group = git->second;
    group.emitter.clear();
    for (const auto &[tag, sbo] : *key.stream_buffers) {
        group.emitter.addStreamBuffer(sbo);
    }
    group.instance_handles.clear();
    for (const auto &bo : group.instance_bos) {
        group.instance_handles.emplace_back(group.emitter.addStreamBuffer(bo));
    }
    group.emitter.setIndexBuffer(*key.index_buffer);
}

void MeshPreProcessor::removeVisibleInGroup(const Primitive3f *comp, const InstanceKey &key) {
    auto git = groups_.find(key);
    if (git != groups_.end() && git->second.comp_visible_index.count(comp)) {
        InstanceGroup &group = git->second;
        usize index = group.comp_visible_index[comp];
        // swap and pop
        usize visible_size = group.visible_components.size();
        const Primitive3f *last_comp = group.visible_components.back();
        if (index < visible_size - 1) {
            std::swap(group.visible_components[index], group.visible_components.back());
            std::swap(group.transforms[index], group.transforms.back());
            std::swap(group.instance_bos[index], group.instance_bos.back());
            std::swap(group.instance_handles[index], group.instance_handles.back());
            group.comp_visible_index[last_comp] = index;
        }
        group.visible_components.pop_back();
        group.transforms.pop_back();
        group.instance_bos.pop_back();
        group.instance_handles.pop_back();
        group.comp_visible_index.erase(comp);
        // rebuild draw list
        rebuildDrawLists();
    }
}

void MeshPreProcessor::removeComponent(const Primitive3f *comp, const InstanceKey &key) {
    auto git = groups_.find(key);
    if (git != groups_.end()) {
        git->second.all_components.erase(comp);
        eraseGroupIfEmpty(key);
    }

    auto it = comp_to_keys_.find(comp);
    if (it == comp_to_keys_.end())
        return;
    auto &keys = it->second;
    keys.erase(std::remove(keys.begin(), keys.end(), key), keys.end());
    if (keys.empty()) {
        visible_set_.erase(comp);
        comp_to_keys_.erase(it);
        auto *mutable_comp = const_cast<Primitive3f *>(comp);
        utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(mutable_comp, this);
    }
    // remove instance data if contain component
    removeVisibleInGroup(comp, key);
}

void MeshPreProcessor::removeComponentAll(const Primitive3f *comp) {
    auto iter = comp_to_keys_.find(comp);
    if (iter == comp_to_keys_.end())
        return;

    for (const auto &key : iter->second) {
        auto git = groups_.find(key);
        if (git != groups_.end()) {
            git->second.all_components.erase(comp);
            eraseGroupIfEmpty(key);
        }
    }
    visible_set_.erase(comp);
    auto *mutable_comp = const_cast<Primitive3f *>(comp);
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(mutable_comp, this);
    // remove instance data if contain component
    for (const auto &key : iter->second) {
        removeVisibleInGroup(comp, key);
    }

    comp_to_keys_.erase(iter);
}

void MeshPreProcessor::setVisibleComponents(const std::vector<const Primitive3f *> &visible) {
    visible_set_.clear();
    for (const auto *comp : visible) {
        if (comp_to_keys_.count(comp)) {
            visible_set_.insert(comp);
        }
    }
}

void MeshPreProcessor::buildInstanceBuffers() {
    for (auto &[key, group] : groups_) {
        group.visible_components.clear();
        group.transforms.clear();
        group.comp_visible_index.clear();
        for (auto &handle : group.instance_handles) {
            group.emitter.removeStreamBuffer(handle);
        }
        group.instance_handles.clear();
        group.instance_bos.clear();
    }

    for (const auto *comp : visible_set_) {
        auto it = comp_to_keys_.find(comp);
        if (it == comp_to_keys_.end())
            continue;
        for (const auto &key : it->second) {
            auto &group = groups_[key];
            group.comp_visible_index[comp] = group.visible_components.size();
            group.visible_components.push_back(comp);
            group.transforms.push_back(comp->model());
        }
    }

    bool is_transparent = false;
    for (auto &[key, group] : groups_) {
        if (group.visible_components.empty())
            continue;

        is_transparent = (key.material && key.material->queue() == RenderQueue::Transparent);

        if (is_transparent) {
            // transparent: one instance buffer per component (instance_count=1)
            for (usize i = 0; i < group.visible_components.size(); ++i) {
                VertexAttrTag tag(VertexAttrTag::Transform, static_cast<u32>(i));
                AttributeLayout layout{sizeof(Eigen::Matrix4f), 1, {}};
                layout.attr_offset[tag] = 0;
                AttributeStream stream{layout, group.transforms[i].data(), 1, true};
                StreamBufferObject bo;
                bo.createStreamBuffer(stream);
                group.instance_bos.push_back(std::move(bo));
                auto handle = group.emitter.addStreamBuffer(group.instance_bos.back());
                group.instance_handles.emplace_back(handle);
            }
        } else {
            // opaque: single instance buffer with all transforms
            if (group.transforms.empty())
                continue;
            VertexAttrTag tag(VertexAttrTag::Transform);
            AttributeLayout layout{sizeof(Eigen::Matrix4f), static_cast<u32>(group.transforms.size()), {}};
            layout.attr_offset[tag] = 0;
            AttributeStream stream{layout, group.transforms.data(), 1, true};
            StreamBufferObject bo;
            bo.createStreamBuffer(stream);
            group.instance_bos.push_back(std::move(bo));
            auto handle = group.emitter.addStreamBuffer(group.instance_bos.back());
            group.instance_handles.emplace_back(handle);
        }
    }

    rebuildDrawLists();
}

void MeshPreProcessor::sortTransparent(const Camera *camera) {
    if (!camera || transparent_draw_list_.empty())
        return;

    std::sort(transparent_draw_list_.begin(), transparent_draw_list_.end(), [](const DrawBatch &a, const DrawBatch &b) {
        // back-to-front: higher depth first
        // depth sorting deferred to when we have per-batch center info
        return false;
    });
}

void MeshPreProcessor::rebuildDrawLists() {
    opaque_draw_list_.clear();
    transparent_draw_list_.clear();

    for (auto &[key, group] : groups_) {
        if (group.visible_components.empty())
            continue;

        bool is_transparent = (key.material && key.material->queue() == RenderQueue::Transparent);

        if (is_transparent) {
            for (usize i = 0; i < group.visible_components.size(); ++i) {
                DrawBatch batch;
                batch.key = key;
                batch.draw_mode = group.draw_mode;
                batch.emitter = &group.emitter;
                batch.instance_bos = &group.instance_bos;
                batch.instance_count = 1;
                transparent_draw_list_.push_back(batch);
            }
        } else {
            DrawBatch batch;
            batch.key = key;
            batch.draw_mode = group.draw_mode;
            batch.emitter = &group.emitter;
            batch.instance_bos = &group.instance_bos;
            batch.instance_count = static_cast<u32>(group.visible_components.size());
            opaque_draw_list_.push_back(batch);
        }
    }
}

void MeshPreProcessor::onTransformUpdate(const Primitive3f *comp) {
    if (!visible_set_.count(comp))
        return;

    auto kit = comp_to_keys_.find(comp);
    if (kit == comp_to_keys_.end())
        return;

    for (const auto &key : kit->second) {
        auto git = groups_.find(key);
        if (git == groups_.end())
            continue;
        auto &group = git->second;

        auto idx_it = group.comp_visible_index.find(comp);
        if (idx_it == group.comp_visible_index.end())
            continue;
        usize idx = idx_it->second;

        group.transforms[idx] = comp->model();

        bool transparent = key.material && key.material->queue() == RenderQueue::Transparent;
        if (transparent) {
            if (idx < group.instance_bos.size()) {
                group.instance_bos[idx].updateStreamBuffer(group.transforms[idx].data(), sizeof(Eigen::Matrix4f));
            }
        } else {
            if (!group.instance_bos.empty()) {
                group.instance_bos[0].updateStreamBuffer(group.transforms.data(),
                                                         sizeof(Eigen::Matrix4f) * group.transforms.size());
            }
        }
    }
}

void MeshPreProcessor::clear() {
    for (auto &[comp, keys] : comp_to_keys_) {
        auto *mutable_comp = const_cast<Primitive3f *>(comp);
        utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(mutable_comp, this);
    }
    for (auto &[key, group] : groups_) {
        group.emitter.clear();
        for (auto &bo : group.instance_bos) {
            bo.releaseStreamBuffer();
        }
    }
    groups_.clear();
    comp_to_keys_.clear();
    visible_set_.clear();
    opaque_draw_list_.clear();
    transparent_draw_list_.clear();
}

} // namespace render
} // namespace vernon
