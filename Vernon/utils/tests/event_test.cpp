#include "utils/event.h"
#include <gtest/gtest.h>
using namespace vernon;

struct Event1 {
    int val;
};

class Object1 : public utils::EventBundle {
public:
    Object1(int v = 0) : v1(v) {}
    Object1(const Object1 &obj) : v1(obj.v1) {}
    Object1(Object1 &&obj) noexcept : v1(obj.v1) {}
    Object1 &operator=(const Object1 &obj) {
        v1 = obj.v1;
        return *this;
    }
    Object1 &operator=(Object1 &&obj) noexcept {
        v1 = obj.v1;
        return *this;
    }
    int &value() { return v1; }

private:
    int v1;
};

struct Event2 {
    float val;
};

class Object2 : public utils::EventBundle {
public:
    Object2(float v = 0.f) : v2(v) {}
    Object2(const Object2 &obj) : v2(obj.v2) {}
    Object2(Object2 &&obj) noexcept : v2(obj.v2) {}
    Object2 &operator=(const Object2 &obj) {
        v2 = obj.v2;
        return *this;
    }
    Object2 &operator=(Object2 &&obj) noexcept {
        v2 = obj.v2;
        return *this;
    }
    float &value() { return v2; }

private:
    float v2;
};

class DeriveObject1 : public Object1 {
public:
    DeriveObject1(int v = 0) : Object1(v), val(std::make_unique<int>(v)) {}
    int ptrVal() const { return *val; }

private:
    std::unique_ptr<int> val;
};

/// \brief similar with llvm::TypeSwitch, to be refined
template <typename BaseT> class TypeSwitch {
public:
    template <typename T> TypeSwitch(T *val) : value(val) {}
    template <typename DeriveT, typename Func> TypeSwitch &Case(Func &&func) {
        if (auto dv = dynamic_cast<DeriveT *>(value)) {
            std::forward<Func>(func)(dv);
            _match = true;
        }
        return *this;
    }
    template <typename Func> TypeSwitch &Default(Func &&func) {
        if (!_match) {
            std::forward<Func>(func)(value);
        }
        return *this;
    }

private:
    BaseT *value;
    bool _match{false};
};

TEST(EventTest, Communication) {
    Object1 obj1;
    Object2 obj2;
    obj1.subscribe<Event1>([&](const Event1 &event) { obj1.value() += event.val; });
    obj2.subscribe<Event2>([&](const Event2 &event) { obj2.value() += event.val; });
    obj1.publish(Event1{1});
    // expect
    EXPECT_EQ(obj1.value(), 1);

    obj2.publish(Event2{2.5});
    EXPECT_FLOAT_EQ(obj2.value(), 2.5);

    utils::EventBundle::connect<Event1>(&obj1, &obj2, [&](const Event1 &event) { obj2.value() += event.val; });
    obj1.publish(Event1{3});
    EXPECT_EQ(obj1.value(), 4);
    EXPECT_FLOAT_EQ(obj2.value(), 5.5);

    Object1 obj1_copy = obj1;
    Object2 obj2_copy = obj2;
    EXPECT_EQ(obj1_copy.value(), 4);
    EXPECT_FLOAT_EQ(obj2_copy.value(), 5.5);

    obj1_copy.publish(Event1{3});
    obj2_copy.publish(Event2{2.5});
    // ecpect no impact
    EXPECT_EQ(obj1_copy.value(), 4);
    EXPECT_FLOAT_EQ(obj2_copy.value(), 5.5);

    DeriveObject1 dv1(2);
    DeriveObject1 dv2 = std::move(dv1);
    std::cout << "dv2= " << dv2.ptrVal() << std::endl;

    TypeSwitch<utils::EventBundle>(&obj1_copy)
        .Case<Object1>([](Object1 *obj) { std::cout << "obj1" << std::endl; })
        .Case<Object2>([](Object2 *obj) { std::cout << "obj2" << std::endl; })
        .Default([](utils::EventBundle *event) { std::cout << "default" << std::endl; });
}

// ---------------------------------------------------------------------------
// DeferMode tests (mode is per-subscriber, not per-publish)
// ---------------------------------------------------------------------------

TEST(EventTest, QueueDefersUntilFlush) {
    Object1 sender;
    Object1 receiver;
    int count = 0;
    utils::EventBundle::connect<Event1>(
        &sender, &receiver, [&](const Event1 &e) { count += e.val; }, utils::DeferMode::Queue);

    sender.publish(Event1{10});
    sender.publish(Event1{20});
    EXPECT_EQ(count, 0);

    receiver.flush<Event1>();
    EXPECT_EQ(count, 30);

    receiver.flush<Event1>();
    EXPECT_EQ(count, 30);
}

TEST(EventTest, QueuePreservesOrder) {
    Object1 sender;
    Object1 receiver;
    std::vector<int> order;
    utils::EventBundle::connect<Event1>(
        &sender, &receiver, [&](const Event1 &e) { order.push_back(e.val); }, utils::DeferMode::Queue);

    sender.publish(Event1{1});
    sender.publish(Event1{2});
    sender.publish(Event1{3});
    receiver.flush<Event1>();

    ASSERT_EQ(order.size(), 3u);
    EXPECT_EQ(order[0], 1);
    EXPECT_EQ(order[1], 2);
    EXPECT_EQ(order[2], 3);
}

TEST(EventTest, QueueNoDedupSameSender) {
    Object1 sender;
    Object1 receiver;
    int count = 0;
    utils::EventBundle::connect<Event1>(&sender, &receiver, [&](const Event1 &) { ++count; }, utils::DeferMode::Queue);

    sender.publish(Event1{0});
    sender.publish(Event1{0});
    sender.publish(Event1{0});
    receiver.flush<Event1>();
    EXPECT_EQ(count, 3);
}

TEST(EventTest, CoalesceDeduplicatesSameSender) {
    Object1 sender;
    Object1 receiver;
    int count = 0;
    utils::EventBundle::connect<Event1>(
        &sender, &receiver, [&](const Event1 &) { ++count; }, utils::DeferMode::Coalesce);

    sender.publish(Event1{0});
    sender.publish(Event1{0});
    sender.publish(Event1{0});
    receiver.flush<Event1>();
    EXPECT_EQ(count, 1);
}

TEST(EventTest, CoalesceDistinctSendersNotDeduped) {
    Object1 senderA;
    Object1 senderB;
    Object1 receiver;
    int count = 0;
    auto handler = [&](const Event1 &) { ++count; };
    utils::EventBundle::connect<Event1>(&senderA, &receiver, handler, utils::DeferMode::Coalesce);
    utils::EventBundle::connect<Event1>(&senderB, &receiver, handler, utils::DeferMode::Coalesce);

    senderA.publish(Event1{0});
    senderB.publish(Event1{0});
    receiver.flush<Event1>();
    EXPECT_EQ(count, 2);
}

TEST(EventTest, CoalesceDedupResetsAfterFlush) {
    Object1 sender;
    Object1 receiver;
    int count = 0;
    utils::EventBundle::connect<Event1>(
        &sender, &receiver, [&](const Event1 &) { ++count; }, utils::DeferMode::Coalesce);

    sender.publish(Event1{0});
    sender.publish(Event1{0});
    receiver.flush<Event1>();
    EXPECT_EQ(count, 1);

    sender.publish(Event1{0});
    sender.publish(Event1{0});
    receiver.flush<Event1>();
    EXPECT_EQ(count, 2);
}

TEST(EventTest, FlushAllDrainsAllTypes) {
    Object1 sender;
    Object1 receiver;
    int int_count = 0;
    float float_sum = 0.f;
    utils::EventBundle::connect<Event1>(
        &sender, &receiver, [&](const Event1 &e) { int_count += e.val; }, utils::DeferMode::Queue);
    utils::EventBundle::connect<Event2>(
        &sender, &receiver, [&](const Event2 &e) { float_sum += e.val; }, utils::DeferMode::Coalesce);

    sender.publish(Event1{5});
    sender.publish(Event2{1.5f});
    EXPECT_EQ(int_count, 0);
    EXPECT_FLOAT_EQ(float_sum, 0.f);

    receiver.flushAll();
    EXPECT_EQ(int_count, 5);
    EXPECT_FLOAT_EQ(float_sum, 1.5f);
}

TEST(EventTest, FlushTypedDoesNotAffectOtherTypes) {
    Object1 sender;
    Object1 receiver;
    int int_count = 0;
    float float_sum = 0.f;
    utils::EventBundle::connect<Event1>(
        &sender, &receiver, [&](const Event1 &e) { int_count += e.val; }, utils::DeferMode::Queue);
    utils::EventBundle::connect<Event2>(
        &sender, &receiver, [&](const Event2 &e) { float_sum += e.val; }, utils::DeferMode::Queue);

    sender.publish(Event1{5});
    sender.publish(Event2{1.5f});

    receiver.flush<Event1>();
    EXPECT_EQ(int_count, 5);
    EXPECT_FLOAT_EQ(float_sum, 0.f);

    receiver.flush<Event2>();
    EXPECT_FLOAT_EQ(float_sum, 1.5f);
}

TEST(EventTest, EnqueueRunsOnFlushAll) {
    Object1 obj;
    int value = 0;
    obj.enqueue([&]() { value = 42; });
    EXPECT_EQ(value, 0);

    obj.flushAll();
    EXPECT_EQ(value, 42);

    obj.flushAll();
    EXPECT_EQ(value, 42);
}

TEST(EventTest, ImmediateModeFiresSynchronously) {
    Object1 sender;
    Object1 receiver;
    int count = 0;
    utils::EventBundle::connect<Event1>(&sender, &receiver, [&](const Event1 &e) { count += e.val; });

    sender.publish(Event1{7});
    EXPECT_EQ(count, 7);
}

TEST(EventTest, MultipleReceiversCoalesce) {
    Object1 sender;
    Object1 recvA, recvB;
    int countA = 0, countB = 0;
    utils::EventBundle::connect<Event1>(&sender, &recvA, [&](const Event1 &) { ++countA; }, utils::DeferMode::Coalesce);
    utils::EventBundle::connect<Event1>(&sender, &recvB, [&](const Event1 &) { ++countB; }, utils::DeferMode::Coalesce);

    sender.publish(Event1{0});
    sender.publish(Event1{0});
    sender.publish(Event1{0});

    recvA.flush<Event1>();
    recvB.flush<Event1>();
    EXPECT_EQ(countA, 1);
    EXPECT_EQ(countB, 1);
}

TEST(EventTest, SenderDestroyedBeforeFlush) {
    Object1 receiver;
    int count = 0;
    {
        Object1 sender;
        utils::EventBundle::connect<Event1>(
            &sender, &receiver, [&](const Event1 &) { ++count; }, utils::DeferMode::Coalesce);
        sender.publish(Event1{0});
    }
    receiver.flushAll();
    EXPECT_GE(count, 0); // no crash, no UB
}

TEST(EventTest, UnsubscribePreventsDeferred) {
    Object1 sender;
    Object1 receiver;
    int count = 0;
    utils::EventBundle::connect<Event1>(&sender, &receiver, [&](const Event1 &) { ++count; }, utils::DeferMode::Queue);

    utils::EventBundle::disconnect<Event1>(&sender, &receiver);

    sender.publish(Event1{0});
    receiver.flush<Event1>();
    EXPECT_EQ(count, 0);
}

TEST(EventTest, MixedModeSameEventType) {
    Object1 sender;
    Object1 immediateRecv, coalescedRecv;
    int immediateCount = 0, coalescedCount = 0;

    utils::EventBundle::connect<Event1>(&sender, &immediateRecv, [&](const Event1 &) { ++immediateCount; });
    utils::EventBundle::connect<Event1>(
        &sender, &coalescedRecv, [&](const Event1 &) { ++coalescedCount; }, utils::DeferMode::Coalesce);

    sender.publish(Event1{0});
    sender.publish(Event1{0});
    sender.publish(Event1{0});

    // Immediate receiver fired 3 times inline
    EXPECT_EQ(immediateCount, 3);
    // Coalesced receiver has not fired yet
    EXPECT_EQ(coalescedCount, 0);

    coalescedRecv.flush<Event1>();
    // Coalesced receiver fired once (deduped)
    EXPECT_EQ(coalescedCount, 1);
}
