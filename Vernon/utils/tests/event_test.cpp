#include <any>
#include <functional>
#include <gtest/gtest.h>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
// using namespace Vernon;

class MessageBundle {
public:
    /// \brief register event handler for self, if event happen, handler will be called
    template <typename MessageT> void subscribe(std::function<void(const MessageT &)> handler) {
        subscribeFrom(this, std::move(handler));
    }
    /// \brief register event handler for target, if event happen, handler will be called
    template <typename MessageT>
    void subscribeFrom(MessageBundle *source, std::function<void(const MessageT &)> handler) {
        source->subscribe_handler[std::type_index(typeid(MessageT))][this] =
            [handler = std::move(handler)](const std::any &event) { handler(std::any_cast<const MessageT &>(event)); };
        // target_handler[std::type_index(typeid(MessageT))][target] = [handler = std::move(handler)](const std::any
        // &event) {
        //     handler(std::any_cast<const MessageT &>(event));
        // };
    }
    /// \brief emit event, any target registered handler will be called
    template <typename MessageT> void publish(const MessageT &event) {
        auto tid = std::type_index(typeid(MessageT));
        auto it = subscribe_handler.find(tid);
        if (it != subscribe_handler.end()) {
            for (auto &handler : it->second) {
                handler.second(event);
            }
        }
    }
    template <typename MessageT> void cancelSubscribe() {
        auto tid = std::type_index(typeid(MessageT));
        auto it = subscribe_handler.find(tid);
        if (it != subscribe_handler.end()) {
            it->second.erase(this);
        }
    }
    template <typename MessageT> void cancelSubscribe(MessageBundle *source) {
        auto tid = std::type_index(typeid(MessageT));
        auto it = source->subscribe_handler.find(tid);
        if (it != source->subscribe_handler.end()) {
            it->second.erase(this);
        }
    }
    /// \brief register event for source, when event happen in source, target handler will be called
    template <typename MessageT>
    static void connect(MessageBundle *source, MessageBundle *target, std::function<void(const MessageT &)> handler) {
        target->subscribeFrom(source, std::move(handler));
    }
    virtual ~MessageBundle() {}

protected:
    std::unordered_map<std::type_index, std::unordered_map<MessageBundle *, std::function<void(const std::any &)>>>
        subscribe_handler;
};

struct Event1 {
    int val;
};

class Object1 : public MessageBundle {
public:
    Object1() : MessageBundle() {}
};

struct Event2 {
    float val;
};

class Object2 : public MessageBundle {
public:
    Object2() : MessageBundle() {}
};

TEST(EventTest, Communication) {
    Object1 obj1;
    Object2 obj2;
    obj1.subscribe<Event1>([](const Event1 &event) { std::cout << "event1 val=" << event.val << std::endl; });
    obj2.subscribe<Event2>([](const Event2 &event) { std::cout << "event2 val=" << event.val << std::endl; });
    obj1.publish(Event1{1});
    obj2.publish(Event2{2.5});
    MessageBundle::connect<Event1>(&obj1, &obj2, [](const Event1 &event) {
        std::cout << "recieve from obj1, event1 val=" << event.val << std::endl;
    });
    obj1.publish(Event1{3});
}
