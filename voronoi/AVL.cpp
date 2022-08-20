#include "AVL.h"
#include <iostream>
#include <queue>
using namespace std;
using namespace Eigen;

namespace Vernon {

AVLNode *AVL::insertNode(Parabola &v) {
    if (!root) {
        root = new AVLNode(v);
        return root;
    }
    AVLNode *tmp = root;
    AVLNode *parent = NULL;
    int whichChild = LEFT_CHILD;
    while (tmp) {
        parent = tmp;
        if (v < tmp->value) {
            tmp = tmp->lnode;
            whichChild = LEFT_CHILD;
        } else {
            tmp = tmp->rnode;
            whichChild = RIGHT_CHILD;
        }
    }
    AVLNode *node = new AVLNode(v, parent);
    if (whichChild == LEFT_CHILD) {
        parent->lnode = node;
    } else {
        parent->rnode = node;
    }
    rotateTree(parent);
    printTree();
    cout << "..." << endl;
    return node;
}

AVLNode *AVL::insertParabola(Parabola &v) {
    if (!root) {
        root = new AVLNode(v);
        return root;
    }
    AVLNode *tmp = root;
    AVLNode *parent = NULL;
    int whichChild = LEFT_CHILD;
    while (tmp) {
        parent = tmp;
        tmp->updateBreakpoints(v.guideline);
        if (v < tmp->value) {
            tmp = tmp->lnode;
            whichChild = LEFT_CHILD;
        } else {
            tmp = tmp->rnode;
            whichChild = RIGHT_CHILD;
        }
    }
    AVLNode *node = new AVLNode(v, parent);
    AVLNode *split_para = NULL;
    if (whichChild == LEFT_CHILD) {
        split_para = new AVLNode(parent->prev_node->value, node);
        parent->lnode = node;
        node->rnode = split_para;
    } else {
        if (abs(v.focus.y() - parent->value.focus.y()) > 1e-6) {
            split_para = new AVLNode(parent->value, node);
            node->rnode = split_para;
        }
        parent->rnode = node;
    }
    if (split_para) {
        split_para->succ_node = split_para->succ();
        split_para->prev_node = split_para->prev();
        if (split_para->succ_node)
            split_para->succ_node->prev_node = split_para;
        if (split_para->prev_node)
            split_para->prev_node->succ_node = split_para;
    }
    node->succ_node = node->succ();
    node->prev_node = node->prev();
    if (node->succ_node)
        node->succ_node->prev_node = node;
    if (node->prev_node)
        node->prev_node->succ_node = node;
    // cout<<"node="<<node->value.focus<<endl;
    // if(node->prev_node)
    //     cout<<"prev_node="<<node->prev_node->value.focus<<endl;
    // if(node->succ_node)
    //     cout<<"succ_node="<<node->succ_node->value.focus<<endl;

    // cout<<"sp_node="<<split_para->value.focus<<endl;
    // if(split_para->prev_node)
    //     cout<<"prev_sp_node="<<split_para->prev_node->value.focus<<endl;
    // if(split_para->succ())
    //     cout<<"succ_sp_node="<<split_para->succ()->value.focus<<endl;
    rotateTree(parent);
    // InorderTraverse(root);
    // cout<<"..."<<endl;
    return node;
}

AVLNode *AVL::llRotate(AVLNode *node) {
    AVLNode *lnode = node->lnode;
    lnode->parent = node->parent;
    AVLNode *lrnode = lnode->rnode;
    node->lnode = lrnode;
    if (lrnode) {
        lrnode->parent = node;
    }
    lnode->rnode = node;
    node->parent = lnode;
    return lnode;
}

AVLNode *AVL::rrRotate(AVLNode *node) {
    AVLNode *rnode = node->rnode;
    rnode->parent = node->parent;
    AVLNode *rlnode = rnode->lnode;
    node->rnode = rlnode;
    if (rlnode) {
        rlnode->parent = node;
    }
    rnode->lnode = node;
    node->parent = rnode;
    return rnode;
}

AVLNode *AVL::lrRotate(AVLNode *node) {
    node->lnode = rrRotate(node->lnode);
    return llRotate(node);
}

AVLNode *AVL::rlRotate(AVLNode *node) {
    node->rnode = llRotate(node->rnode);
    return rrRotate(node);
}

void AVL::rotateTree(AVLNode *p) {
    if (!p)
        return;
    int balanceFactor = p->diff();
    AVLNode *parent = p->parent;
    int flag = -2;
    if (parent == nullptr)
        flag = -1;
    else if (parent->rnode == p)
        flag = 1;
    else
        flag = 0;
    AVLNode *rotate = NULL;
    if (abs(balanceFactor) < 2)
        rotateTree(p->parent);
    else if (balanceFactor > 1) {
        if (p->lnode->diff() > 0) {
            rotate = llRotate(p);
        } else
            rotate = lrRotate(p);
    } else if (balanceFactor < -1) {
        if (p->rnode->diff() > 0) {
            rotate = rlRotate(p);
        } else
            rotate = rrRotate(p);
    }
    if (rotate) {
        if (flag == -1) {
            root = rotate;
        } else if (flag == 1)
            parent->rnode = rotate;
        else if (flag == 0)
            parent->lnode = rotate;
    }
}

void AVL::deleteNode(AVLNode *node) {
    if (!node)
        return;
    if (!node->lnode && !node->rnode) {
        if (!node->parent) {
            root = NULL;
        } else if (node->parent->lnode == node) {
            node->parent->lnode = NULL;
        } else {
            node->parent->rnode = NULL;
        }
    } else if (!node->lnode && node->rnode) {
        if (!node->parent) {
            root = node->rnode;
            root->parent = NULL;
        } else if (node->parent->lnode == node) {
            node->parent->lnode = node->rnode;
            node->rnode->parent = node->parent;
        } else {
            node->parent->rnode = node->rnode;
            node->rnode->parent = node->parent;
        }
    } else if (node->lnode && !node->rnode) {
        if (!node->parent) {
            root = node->lnode;
            root->parent = NULL;
        } else if (node->parent->lnode == node) {
            node->parent->lnode = node->lnode;
            node->lnode->parent = node->parent;
        } else {
            node->parent->rnode = node->lnode;
            node->lnode->parent = node->parent;
        }
    } else {
        int balanceFactor = node->diff();
        if (balanceFactor >= 0) {
            AVLNode *prev = node->prev();
            Parabola value = prev->value;
            // cout<<"prev val "<<value.x()<<endl;
            deleteNode(prev);
            node->value = value;
            return;
        } else {
            AVLNode *succ = node->succ();
            Parabola value = succ->value;
            // cout<<"succ val "<<value.x()<<endl;
            deleteNode(succ);
            node->value = value;
            return;
        }
    }
    rotateTree(node->parent);
    delete node;
}

pair<AVLNode *, AVLNode *> AVL::deleteParabola(AVLNode *node) {
    if (!node)
        return {NULL, NULL};
    AVLNode *succ = node->succ_node;
    AVLNode *prev = node->prev_node;
    if (!node->lnode && !node->rnode) {
        if (!node->parent) {
            root = NULL;
        } else if (node->parent->lnode == node) {
            node->parent->lnode = NULL;
        } else {
            node->parent->rnode = NULL;
        }
    } else if (!node->lnode && node->rnode) {
        if (!node->parent) {
            root = node->rnode;
            root->parent = NULL;
        } else if (node->parent->lnode == node) {
            node->parent->lnode = node->rnode;
            node->rnode->parent = node->parent;
        } else {
            node->parent->rnode = node->rnode;
            node->rnode->parent = node->parent;
        }
    } else if (node->lnode && !node->rnode) {
        if (!node->parent) {
            root = node->lnode;
            root->parent = NULL;
        } else if (node->parent->lnode == node) {
            node->parent->lnode = node->lnode;
            node->lnode->parent = node->parent;
        } else {
            node->parent->rnode = node->lnode;
            node->lnode->parent = node->parent;
        }
    } else {
        int balanceFactor = node->diff();
        if (balanceFactor >= 0) {
            // AVLNode *prev = node->prev();
            Parabola value = prev->value;
            // cout<<"prev val "<<value.x()<<endl;
            deleteParabola(prev);
            node->value = value;
            if (node) {
                node->succ_node = succ;
            }
            if (succ)
                succ->prev_node = node;
            return {node, succ};
        } else {
            // AVLNode *succ = node->succ();
            Parabola value = succ->value;
            // cout<<"succ val "<<value.x()<<endl;
            deleteParabola(succ);
            node->value = value;
            if (prev) {
                prev->succ_node = node;
            }
            if (node)
                node->prev_node = prev;
            return {prev, node};
        }
    }
    rotateTree(node->parent);
    delete node;
    if (prev) {
        prev->succ_node = succ;
    }
    if (succ)
        succ->prev_node = prev;
    return {prev, succ};
}

void AVL::deleteNode(Parabola &v) {
    AVLNode *tmp = searchNode(v);
    // cout<<tmp->value.x()<<endl;
    deleteNode(tmp);
}

AVLNode *AVL::searchNode(Parabola &v) {
    // AVLNode *tmp = root;
    // AVLNode *parent = NULL;
    // while(tmp){
    //     parent = tmp;
    //     if(v == tmp->value){
    //         break;
    //     }
    //     else if(v < tmp->value){
    //         tmp = tmp->lnode;
    //     }else{
    //         tmp = tmp->rnode;
    //     }
    // }
    // if(tmp){
    //     return tmp;
    // }
    // return parent;
    return NULL;
}

AVLNode *AVL::searchParabola(Parabola &v) {
    if (!root)
        return NULL;
    AVLNode *tmp = root;
    AVLNode *parent = NULL;
    int whichChild = LEFT_CHILD;
    while (tmp) {
        parent = tmp;
        tmp->updateBreakpoints(v.guideline);
        if (v < tmp->value) {
            tmp = tmp->lnode;
            whichChild = LEFT_CHILD;
        } else if (v == tmp->value) {
            return tmp;
        } else {
            tmp = tmp->rnode;
            whichChild = RIGHT_CHILD;
        }
    }
    if (whichChild == LEFT_CHILD)
        return parent->prev_node;
    else
        return parent;
}

void AVL::printTree(AVLNode *node) {
    if (!node)
        return;
    queue<AVLNode *> q;
    q.push(node);
    int prev_size = q.size();
    int next_size = 0;
    while (!q.empty()) {
        next_size = 0;
        for (int i = 0; i < prev_size; ++i) {
            AVLNode *t = q.front();
            if (t->lnode) {
                q.push(t->lnode);
                ++next_size;
            }
            if (t->rnode) {
                q.push(t->rnode);
                ++next_size;
            }
            cout << "(" << t->value.focus.x() << "," << t->value.focus.y()
                 << ") ";
            q.pop();
        }
        prev_size = next_size;
        cout << endl;
    }
}
void AVL::InorderTraverse(AVLNode *node) {
    if (!node)
        return;
    InorderTraverse(node->lnode);
    cout << "(" << node->value.focus.x() << "," << node->value.focus.y()
         << ") ";
    InorderTraverse(node->rnode);
}

void AVL::printTree() { printTree(root); }

void AVL::InorderTraverse() { InorderTraverse(root); }

void AVL::InorderTraverse(AVLNode *node, vector<AVLNode *> *node_list) {
    if (!node)
        return;
    InorderTraverse(node->lnode, node_list);
    node_list->emplace_back(node);
    InorderTraverse(node->rnode, node_list);
}

vector<AVLNode *> &AVL::updateBeachLine(float BeachLine) {
    vector<AVLNode *> *node_list = new vector<AVLNode *>();
    // InorderTraverse(root, node_list);
    AVLNode *head_node = NULL;
    AVLNode *head = NULL;
    if (root) {
        head_node = root->prev_node;
    }
    while (head_node) {
        head = head_node;
        head_node = head_node->prev_node;
    }
    while (head) {
        node_list->emplace_back(head);
        head = head->succ_node;
    }
    for (int i = 0; i < node_list->size(); ++i) {
        AVLNode *tmp = node_list->at(i);
        tmp->updateBreakpoints(BeachLine);
    }
    return *node_list;
}

}
