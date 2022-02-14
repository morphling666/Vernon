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
        for(auto &node : adjacent_table[node_idx]){
            if(V_new.find(node.second->in_node) == V_new.end())
                cost_queue.push(*node.second);
        }
        EdgeNode minEdge = cost_queue.top();
        while(V_new.find(minEdge.in_node)!=V_new.end()){
            cost_queue.pop();
            minEdge = cost_queue.top();
        }
        //cout<<"min cost="<<minEdge.cost<<endl;
        //EdgeNode *e = new EdgeNode(minEdge);
        edge->emplace_back(new EdgeNode(minEdge));
        V_new.insert(minEdge.in_node);
        node_idx = minEdge.in_node;
    }
    for(int i =0;i<edge->size();++i){
        cout<<edge->at(i)->in_node<<","<<edge->at(i)->out_node<<",cost="<<edge->at(i)->cost<<endl;
    }
    return edge;
}

vector<EdgeNode *> *Graph::MST(int node_idx){
    vector<EdgeNode *> *edge = new vector<EdgeNode *>();
    unordered_set<int> V_new;
    V_new.insert(node_idx);
    priority_queue<EdgeNode,vector<EdgeNode>, greater<EdgeNode>> cost_queue;
    while(V_new.size() != adjacent_table.size()){
        for(auto &node : adjacent_table[node_idx]){
            if(V_new.find(node.second->in_node) == V_new.end())
                cost_queue.push(*node.second);
        }
        EdgeNode minEdge = cost_queue.top();
        while(V_new.find(minEdge.in_node)!=V_new.end()){
            cost_queue.pop();
            minEdge = cost_queue.top();
        }
        //cout<<"min cost="<<minEdge.cost<<endl;
        //EdgeNode *e = new EdgeNode(minEdge);
        edge->emplace_back(new EdgeNode(minEdge));
        V_new.insert(minEdge.in_node);
        node_idx = minEdge.in_node;
    }
//    for(int i =0;i<edge->size();++i){
//        cout<<edge->at(i)->in_node<<","<<edge->at(i)->out_node<<",cost="<<edge->at(i)->cost<<endl;
//    }
    return edge;
}

void Graph::updateCost(int u, int v, float cost){
    adjacent_table[u][v]->cost = cost;
}
