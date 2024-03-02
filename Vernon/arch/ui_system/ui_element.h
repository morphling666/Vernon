#ifndef VERNON_WIDGET_H
#define VERNON_WIDGET_H

#include <eigen3/Eigen/Eigen>
#include <functional>
#include <string>
#include <vector>

namespace Vernon {

class Application;
typedef int UIElementHandle;

enum class SizePolicy { Fixed, Relative, Expand };

class UIElement {
public:
    UIElement();
    int width() const;
    int height() const;

    UIElementHandle &handle() { return _handle; }
    const UIElementHandle &handle() const { return _handle; }
    Eigen::Vector2f globalPosition() const { return global_pos; }
    Eigen::Vector2f localPosition() const { return local_pos; }
    void setTopApplication(Application *app) { top_application = app; }
    Application *topApplication() { return top_application; }
    SizePolicy &sizePolicy() { return size_policy; }
    const SizePolicy &sizePolicy() const { return size_policy; }
    virtual void update() {}
    virtual void updateWindowPos() {}
    virtual void updateWindowSize() {}
    virtual void end() {}
    virtual void destroy() {}
    virtual ~UIElement() {}

protected:
    Application *top_application;
    UIElementHandle _handle;
    SizePolicy size_policy;

    Eigen::Vector2f size;
    Eigen::Vector2f global_pos;
    Eigen::Vector2f local_pos;
};

} // namespace Vernon

#endif