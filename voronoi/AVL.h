#ifndef AVL_H
#define AVL_H
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <limits>
#include <vector>
#define LEFT_CHILD 0
#define RIGHT_CHILD 1

namespace Vernon {

struct Parabola {
    Parabola() {}
    Parabola(Eigen::Vector3f &f, int i)
        : focus(f), lbreakpoint(f), rbreakpoint(f), guideline(f.y()), index(i) {
    }
    Parabola(const Parabola &p) {
        focus = p.focus;
        guideline = p.guideline;
        lbreakpoint = p.lbreakpoint;
        rbreakpoint = p.rbreakpoint;
        index = p.index;
    }
    Parabola &operator=(const Parabola &p) {
        focus = p.focus;
        guideline = p.guideline;
        lbreakpoint = p.lbreakpoint;
        rbreakpoint = p.rbreakpoint;
        index = p.index;
        return *this;
    }
    bool operator==(Parabola &p) { return (focus - p.focus).norm() < 1e-6; }
    bool operator<(Parabola &p) { return rbreakpoint.x() < p.lbreakpoint.x(); }
    // bool operator>(Parabola &p){
    //     return lbreakpoint.x() > p.rbreakpoint.x();
    // }
    // bool operator!=(Parabola &p){
    //     return !(*this == p);
    // }
    Eigen::Vector3f focus;
    Eigen::Vector3f lbreakpoint;
    Eigen::Vector3f rbreakpoint;
    float guideline;
    int index;
};

struct AVLNode {
    AVLNode(Parabola &v, AVLNode *p = nullptr, AVLNode *l = nullptr,
            AVLNode *r = nullptr) {
        value = v;
        rnode = r;
        lnode = l;
        parent = p;
        prev_node = nullptr;
        succ_node = nullptr;
    }
    int depth(AVLNode *node) {
        if (node == nullptr)
            return 0;
        return 1 + std::max(depth(node->lnode), depth(node->rnode));
    }
    int ldepth() { return 1 + depth(lnode); }
    int rdepth() { return 1 + depth(rnode); }
    int diff() { return ldepth() - rdepth(); }
    AVLNode *succ() {
        if (rnode) {
            AVLNode *tmp = rnode;
            while (tmp) {
                if (tmp->lnode)
                    tmp = tmp->lnode;
                else {
                    break;
                }
            }
            return tmp;
        } else {
            if (!parent)
                return NULL;
            else {
                AVLNode *tmp = parent;
                AVLNode *child = this;
                while (tmp->rnode == child) {
                    child = tmp;
                    tmp = tmp->parent;
                    if (!tmp)
                        return NULL;
                }
                return tmp;
            }
        }
    }
    AVLNode *prev() {
        if (lnode) {
            AVLNode *tmp = lnode;
            while (tmp) {
                if (tmp->rnode)
                    tmp = tmp->rnode;
                else {
                    break;
                }
            }
            return tmp;
        } else {
            if (!parent)
                return NULL;
            else {
                AVLNode *tmp = parent;
                AVLNode *child = this;
                while (tmp->lnode == child) {
                    child = tmp;
                    tmp = tmp->parent;
                    if (!tmp)
                        return NULL;
                }
                return tmp;
            }
        }
    }
    void updateBreakpoints(float guideline) {
        if (succ_node && prev_node) {
            if (prev_node->value.focus == succ_node->value.focus) {
                Eigen::Vector3f f = succ_node->value.focus;
                float tmp1 = value.focus.y() - guideline;
                float tmp2 = f.y() - guideline;
                if (abs(tmp1) > 1e-6 && abs(tmp2) > 1e-6) {
                    float a = value.focus.y() - f.y();
                    float b = -2.0 * (f.x() * tmp1 - value.focus.x() * tmp2);
                    float c = f.x() * f.x() * tmp1 -
                              value.focus.x() * value.focus.x() * tmp2 -
                              a * tmp1 * tmp2;
                    float delta = sqrt(b * b - 4.0 * a * c);
                    // std::cout<<"this y="<<value.focus.y()<<", f
                    // y="<<f.y()<<std::endl; std::cout<<"delta
                    // ="<<b*b-4.0*a*c<<", a="<<a<<",
                    // guide="<<guideline<<std::endl;
                    float ans1 = (-b - delta) / (2.0 * a);
                    float ans2 = (-b + delta) / (2.0 * a);

                    value.lbreakpoint.x() = (ans1 < ans2) ? ans1 : ans2;
                    value.rbreakpoint.x() = (ans1 < ans2) ? ans2 : ans1;
                }
                // std::cout<<"l="<<value.lbreakpoint.x()<<std::endl;
                // std::cout<<"r="<<value.rbreakpoint.x()<<std::endl;
            } else {
                Eigen::Vector3f f = prev_node->value.focus;
                float tmp1 = value.focus.y() - guideline;
                float tmp2 = f.y() - guideline;
                if (abs(tmp1) > 1e-6 && abs(tmp2) > 1e-6) {
                    float a = value.focus.y() - f.y();
                    float b = -2.0 * (f.x() * tmp1 - value.focus.x() * tmp2);
                    float c = f.x() * f.x() * tmp1 -
                              value.focus.x() * value.focus.x() * tmp2 -
                              a * tmp1 * tmp2;
                    if (abs(a) < 1e-6)
                        value.lbreakpoint.x() = -c / b;
                    else {
                        float delta = sqrt(b * b - 4.0 * a * c);
                        // std::cout<<"this y="<<value.focus.y()<<", f
                        // y="<<f.y()<<std::endl; std::cout<<"prev delta
                        // ="<<b*b-4.0*a*c<<", a="<<a<<",
                        // guide="<<guideline<<std::endl;
                        float ans1 = (-b - delta) / (2.0 * a);
                        float ans2 = (-b + delta) / (2.0 * a);
                        if (value.focus.y() > f.y())
                            value.lbreakpoint.x() = (ans1 < ans2) ? ans2 : ans1;
                        else
                            value.lbreakpoint.x() = (ans1 < ans2) ? ans1 : ans2;
                    }
                }
                f = succ_node->value.focus;
                tmp2 = f.y() - guideline;
                if (abs(tmp1) > 1e-6 && abs(tmp2) > 1e-6) {
                    float a = value.focus.y() - f.y();
                    float b = -2.0 * (f.x() * tmp1 - value.focus.x() * tmp2);
                    float c = f.x() * f.x() * tmp1 -
                              value.focus.x() * value.focus.x() * tmp2 -
                              a * tmp1 * tmp2;
                    if (abs(a) < 1e-6)
                        value.rbreakpoint.x() = -c / b;
                    else {
                        float delta = sqrt(b * b - 4.0 * a * c);
                        // std::cout<<"this y="<<value.focus.y()<<", f
                        // y="<<f.y()<<std::endl; std::cout<<"succ delta
                        // ="<<b*b-4.0*a*c<<", a="<<a<<",
                        // guide="<<guideline<<std::endl;
                        float ans1 = (-b - delta) / (2.0 * a);
                        float ans2 = (-b + delta) / (2.0 * a);
                        if (value.focus.y() > f.y())
                            value.rbreakpoint.x() = (ans1 < ans2) ? ans1 : ans2;
                        else
                            value.rbreakpoint.x() = (ans1 < ans2) ? ans2 : ans1;
                    }
                }
                // std::cout<<"focus diff l="<<value.lbreakpoint.x()<<std::endl;
                // std::cout<<"focus diff r="<<value.rbreakpoint.x()<<std::endl;
            }
        } else if (!succ_node && prev_node) {
            Eigen::Vector3f f = prev_node->value.focus;
            float tmp1 = value.focus.y() - guideline;
            float tmp2 = f.y() - guideline;
            if (abs(tmp1) > 1e-6 && abs(tmp2) > 1e-6) {
                float a = value.focus.y() - f.y();
                float b = -2.0 * (f.x() * tmp1 - value.focus.x() * tmp2);
                float c = f.x() * f.x() * tmp1 -
                          value.focus.x() * value.focus.x() * tmp2 -
                          a * tmp1 * tmp2;
                if (abs(a) < 1e-6)
                    value.lbreakpoint.x() = -c / b;
                else {
                    float delta = sqrt(b * b - 4.0 * a * c);
                    // std::cout<<"this y="<<value.focus.y()<<", f
                    // y="<<f.y()<<std::endl; std::cout<<"no_succ delta
                    // ="<<b*b-4.0*a*c<<", a="<<a<<",
                    // guide="<<guideline<<std::endl;
                    float ans1 = (-b - delta) / (2.0 * a);
                    float ans2 = (-b + delta) / (2.0 * a);
                    value.lbreakpoint.x() = (ans1 < ans2) ? ans2 : ans1;
                }
            }
            value.rbreakpoint.x() =
                std::numeric_limits<float>::max(); // FLT_MAX;
            // std::cout<<"no_succ_l="<<value.lbreakpoint.x()<<std::endl;
        } else if (succ_node && !prev_node) {
            Eigen::Vector3f f = succ_node->value.focus;
            float tmp1 = value.focus.y() - guideline;
            float tmp2 = f.y() - guideline;
            if (abs(tmp1) > 1e-6 && abs(tmp2) > 1e-6) {
                float a = value.focus.y() - f.y();
                float b = -2.0 * (f.x() * tmp1 - value.focus.x() * tmp2);
                float c = f.x() * f.x() * tmp1 -
                          value.focus.x() * value.focus.x() * tmp2 -
                          a * tmp1 * tmp2;
                if (abs(a) < 1e-6)
                    value.rbreakpoint.x() = -c / b;
                else {
                    float delta = sqrt(b * b - 4.0 * a * c);
                    // std::cout<<"this y="<<value.focus.y()<<", f
                    // y="<<f.y()<<std::endl; std::cout<<"no_prev delta
                    // ="<<b*b-4.0*a*c<<", a="<<a<<",
                    // guide="<<guideline<<std::endl;
                    float ans1 = (-b - delta) / (2.0 * a);
                    float ans2 = (-b + delta) / (2.0 * a);
                    value.rbreakpoint.x() = (ans1 < ans2) ? ans1 : ans2;
                }
            }
            value.lbreakpoint.x() =
                -std::numeric_limits<float>::max(); //-FLT_MAX;
            // std::cout<<"no_prev_r="<<value.rbreakpoint.x()<<std::endl;
        } else {
            value.lbreakpoint.x() =
                -std::numeric_limits<float>::max(); //-FLT_MAX;
            value.rbreakpoint.x() =
                std::numeric_limits<float>::max(); // FLT_MAX;
            // std::cout<<"no_prev_no_succ"<<std::endl;
        }
    }
    Parabola value;
    AVLNode *rnode;
    AVLNode *lnode;
    AVLNode *parent;
    AVLNode *prev_node;
    AVLNode *succ_node;
};

class AVL {
public:
    AVL() { root = nullptr; }
    AVL(Parabola &v) { root = new AVLNode(v); }
    AVLNode *insertNode(Parabola &p);
    AVLNode *insertParabola(Parabola &v);
    AVLNode *searchParabola(Parabola &v);
    void deleteNode(Parabola &p);
    std::pair<AVLNode *, AVLNode *> deleteParabola(AVLNode *node);
    AVLNode *searchNode(Parabola &v);
    void printTree(AVLNode *node);
    void printTree();
    void InorderTraverse(AVLNode *node);
    void InorderTraverse();
    void InorderTraverse(AVLNode *node, std::vector<AVLNode *> *node_list);
    std::vector<AVLNode *> &updateBeachLine(float BeachLine);
    ~AVL() {
        while (root) {
            deleteNode(root);
        }
    }

private:
    AVLNode *llRotate(AVLNode *node);
    AVLNode *rrRotate(AVLNode *node);
    AVLNode *lrRotate(AVLNode *node);
    AVLNode *rlRotate(AVLNode *node);
    void rotateTree(AVLNode *p);
    void deleteNode(AVLNode *node);
    AVLNode *root;
};

}

#endif
