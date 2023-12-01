#include "arch/job_system/job.h"

class CalcJob : public Vernon::Job {
public:
    CalcJob(std::vector<int> &num) : number(num) {}
    void execute() override {
        for (int i = 0; i < number.size(); ++i) {
            number[i] *= number[i];
        }
    }

protected:
    std::vector<int> &number;
};

int main() {
    std::vector<int> num{1, 2, 3, 4, 5};
    CalcJob *job = new CalcJob(num);
    Vernon::JobHandle handle = job->schedule();
    CalcJob *other_job = new CalcJob(num);
    Vernon::JobHandle other_handle = other_job->schedule(handle);
    job->complete();
    other_job->complete();
    for (auto &n : num) {
        std::cout << n << std::endl;
    }
    return 0;
}