#include "job.h"
#include "utils/utils.h"

namespace vernon {

void JobSystem::commitJob(JobHandle handle, Job *job) {
    job_dependency.addNode(handle);
    for (auto &node : job_dependency.pred(handle)) {
        futures[node.first].wait();
        erase(node.first);
    }
    futures[handle] = thread_pool.submit([job]() {
        job->execute();
        return true;
    });
}

void JobSystem::wait(JobHandle handle) {
    if (futures.find(handle) != futures.end()) {
        futures[handle].wait();
        erase(handle);
    }
}

void JobSystem::erase(JobHandle handle) {
    job_dependency.deleteNode(handle);
    futures.erase(handle);
    handles.erase(handle);
}

JobHandle JobSystem::allocateHandle() {
    JobHandle handle = utils::firstMissingNonNegative(handles);
    handles.insert(handle);
    return handle;
}

} // namespace vernon