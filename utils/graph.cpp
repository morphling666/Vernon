#include "graph.h"
#include <queue>
#include <unordered_set>
#include <iostream>
using namespace std;

Graph::Graph()
{

}

void Graph::addEdge(EdgeNode &node){
    int out_node = node.out_node;
    int in_node = node.in_node;
    if(adjacent_table.find(out_node) == adjacent_table.end()){
        EdgeNode *newEdge = new EdgeNode(node.out_node, node.in_node, node.cost);
        adjacent_table[out_node][in_node] = newEdge;
    }else{
        if(adjacent_table[out_node].find(in_node) == adjacent_table[out_node].end()){
            EdgeNode *newEdge = new EdgeNode(node.out_node, node.in_node, node.cost);
            adjacent_table[out_node][in_node] = newEdge;
        }
    }
//    EdgeNode *newEdge = new EdgeNode(node.out_node, node.in_node, node.cost);
//    adjacent_table[out_node][in_node] = newEdge;
}

vector<EdgeNode *> *Graph::MST(){
    vector<EdgeNode *> *edge = new vector<EdgeNode *>();
    int id = adjacent_table.begin()->first;
    unordered_set<int> V_new;
    V_new.insert(id);
    int node_idx = id;
    priority_queue<EdgeNode,vector<EdgeNode>, greater<EdgeNode>> cost_queue;
    while(V_new.size() != adjacent_table.size()){
        //cout<<node_idx<<endl;
        for(auto it = adjacent_table[node_idx].begin(); it!=adjacent_table[node_idx].end(); ++it){
            if(V_new.find(it->first) == V_new.end()){
                EdgeNode e = *it->second;
                cost_queue.push(e);
            }
            //cout<<"size="<<cost_queue.size()<<endl;
        }
        //EdgeNode minEdge = cost_queue.top();
        while(!cost_queue.empty() && V_new.find(cost_queue.top().in_node) != V_new.end()){
            cost_queue.pop();
        }
        if(cost_queue.size()){
            EdgeNode minEdge = cost_queue.top();
            edge->emplace_back(new EdgeNode(minEdge));
            V_new.insert(minEdge.in_node);
            node_idx = minEdge.in_node;
        }else{
            for(auto it = adjacent_table.begin(); it!=adjacent_table.end(); ++it){
                if(V_new.find(it->first) == V_new.end()){
                    node_idx = it->first;
                    break;
                }
            }
        }
    }
    for(int i =0;i<edge->size();++i){
        cout<<edge->at(i)->in_node<<","<<edge->at(i)->out_node<<",cost="<<edge->at(i)->cost<<endl;
    }
    return edge;
}

vector<EdgeNode *> *Graph::MST(int node_idx){
    //cout<<node_idx<<endl;
    vector<EdgeNode *> *edge = new vector<EdgeNode *>();
    unordered_set<int> V_new;
    V_new.insert(node_idx);
    priority_queue<EdgeNode,vector<EdgeNode>, greater<EdgeNode>> cost_queue;
    while(V_new.size() != adjacent_table.size()){
        //cout<<node_idx<<endl;
        for(auto it = adjacent_table[node_idx].begin(); it!=adjacent_table[node_idx].end(); ++it){
            if(V_new.find(it->first) == V_new.end()){
                EdgeNode e = *it->second;
                cost_queue.push(e);
            }
            //cout<<"size="<<cost_queue.size()<<endl;
        }
        //EdgeNode minEdge = cost_queue.top();
        while(!cost_queue.empty() && V_new.find(cost_queue.top().in_node) != V_new.end()){
            cost_queue.pop();
        }
        if(cost_queue.size()){
            EdgeNode minEdge = cost_queue.top();
            edge->emplace_back(new EdgeNode(minEdge));
            V_new.insert(minEdge.in_node);
            node_idx = minEdge.in_node;
        }else{
            for(auto it = adjacent_table.begin(); it!=adjacent_table.end(); ++it){
                if(V_new.find(it->first) == V_new.end()){
                    node_idx = it->first;
                    break;
                }
            }
        }
    }
//    for(int i =0;i<edge->size();++i){
//        cout<<edge->at(i)->in_node<<","<<edge->at(i)->out_node<<",cost="<<edge->at(i)->cost<<endl;
//    }
    return edge;
}

void Graph::updateCost(int u, int v, float cost){
    adjacent_table[u][v]->cost = cost;
}

void Graph::printGraph(){
    size_t size = 0;
    for(auto it = adjacent_table.begin(); it != adjacent_table.end(); ++it){
        cout<<it->first<<": ";
        size+= it->second.size();
        for(auto edge_it = it->second.begin(); edge_it != it->second.end(); ++edge_it){
            assert(it->first == edge_it->second->out_node);
            assert(edge_it->second->out_node != edge_it->second->in_node);
            assert(adjacent_table.find(edge_it->second->in_node) != adjacent_table.end());
            cout<<"("<<edge_it->second->out_node<<", "<<edge_it->second->in_node<<"), ";
        }
        cout<<endl;
    }
    cout<<"total edge size="<<size<<endl;
}
