#include "utils/base64.h"
#include <any>
#include <functional>
#include <iostream>
#include <typeindex>
#include <unordered_map>
using namespace std;

class SharedResource {
public:
    SharedResource() : counter(NULL) {}
    bool valid() const { return counter != NULL; }
    ~SharedResource() { std::cout << "base dtor" << std::endl; }

protected:
    virtual void releaseResource() = 0;
    void increaseReference() {
        if (counter)
            *counter += 1;
        else {
            counter = new uint32_t(1);
        }
    }
    void decreaseReference() {
        if (counter) {
            *counter -= 1;
            std::cout << "count=" << *counter << std::endl;
            if (!(*counter)) {
                releaseResource();
                std::cout << "valid, destroy" << std::endl;
                delete counter;
            }
        } else {
            std::cout << "not valid, destroy" << std::endl;
        }
    }
    uint32_t *counter;
};

class TestEvent : SharedResource {
public:
    TestEvent() : SharedResource() {}
    TestEvent(int _a, int _b) : SharedResource(), a(_a), b(_b) { increaseReference(); }
    void setVal(int _a, int _b) {
        decreaseReference();
        a = _a;
        b = _b;
        increaseReference();
    }
    TestEvent(const TestEvent &e) { *this = e; }
    TestEvent &operator=(const TestEvent &e) {
        decreaseReference();
        counter = e.counter;
        a = e.a;
        b = e.b;
        increaseReference();
        return *this;
    }
    void print() {
        if (valid())
            std::cout << "ref=" << *counter << ",a=" << a << ",b=" << b << std::endl;
        else {
            std::cout << "not valid" << std::endl;
        }
    }
    ~TestEvent() {
        std::cout << "derive dtor" << std::endl;
        decreaseReference();
    }

protected:
    void releaseResource() override { std::cout << "derive release" << std::endl; }
    int a;
    int b;
};

int main() {
    Vernon::Utils::Base64 b;
    vector<uint8_t> plain = {'A', 'B'};
    unique_ptr<vector<uint8_t>> enc = b.encode(plain);
    cout << "enc:" << endl;
    for (size_t i = 0; i < enc->size(); ++i) {
        cout << enc->at(i) << " ";
    }
    cout << endl;
    cout << "dec: " << endl;
    unique_ptr<vector<uint8_t>> dec = b.decode(*enc);
    for (size_t i = 0; i < dec->size(); ++i) {
        cout << dec->at(i) << " ";
    }
    cout << endl;
    TestEvent e0;
    // e0.setVal(0, 1);
    TestEvent e1(1, 2);
    TestEvent e2(2, 3);
    e0 = e1;
    e1 = e2;
    e0.print();
    e1.print();
    e2.print();
    return 0;
}
