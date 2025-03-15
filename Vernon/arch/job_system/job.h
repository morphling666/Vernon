#ifndef JOB_H
#define JOB_H
#include "utils/graph.h"
#include "utils/thread_pool.h"
#include <unordered_set>

namespace vernon {

typedef int JobHandle;
class Job;

class JobSystem {
public:
    JobSystem() : thread_pool() {}
    void commitJob(JobHandle handle, Job *job);
    void addDependency(JobHandle depender, JobHandle dependee) { job_dependency.addEdge(depender, dependee); }
    JobHandle allocateHandle();
    void wait(JobHandle handle);
    void erase(JobHandle handle);
    static JobSystem &instance() {
        static JobSystem job_system;
        return job_system;
    }

protected:
    std::unordered_set<JobHandle> handles;
    std::unordered_map<JobHandle, std::future<bool>> futures;
    ThreadPool thread_pool;
    utils::DirectedGraph<JobHandle> job_dependency;
};

class Job {
public:
    Job() : handle(-1) {}
    JobHandle schedule(JobHandle dep_handle) {
        handle = JobSystem::instance().allocateHandle();
        JobSystem::instance().addDependency(dep_handle, handle);
        JobSystem::instance().commitJob(handle, this);
        return handle;
    }
    JobHandle schedule() {
        handle = JobSystem::instance().allocateHandle();
        JobSystem::instance().commitJob(handle, this);
        return handle;
    }
    virtual void execute() {}
    void complete() { JobSystem::instance().wait(handle); }

protected:
    JobHandle handle;
};

} // namespace vernon

#endif