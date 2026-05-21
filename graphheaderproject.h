#ifndef UNTITLED_GRAPHHEADERPROJECT_H
#define UNTITLED_GRAPHHEADERPROJECT_H

#include <iostream>
#include <list>
#include <queue>
#include <vector>
#include <limits>
#include <algorithm>
#include <math.h>
using namespace std;

struct Road {
    int index;               // destination vertex index
    double length;           // road length
    double maxspeed;         // speed limit
    int capacity;            // max vehicles road can handle
    int flow;                // current vehicles on road
    int queueLength;         // waiting vehicles
    double travelTime;       // current travel time

    bool operator==(const Road& r) const {
        return index == r.index;
    }
};

template <class T>
struct Gnode {
    T vertex;
    list<Road> neighbors;

    bool operator==(T v) const {
        return vertex == v;
    }
};

template <class T>
class graph {
private:
    vector<Gnode<T>> nodes;

    int getindex(T value) const {
        for (int i = 0; i < nodes.size(); i++) {
            if (nodes[i] == value) {
                return i;
            }
        }
        return -1;
    }

    void DFShelper(int idx, vector<bool>& visited) {
        visited[idx] = true;
        cout << nodes[idx].vertex << " ";

        for (Road r : nodes[idx].neighbors) {
            if (!visited[r.index]) {
                DFShelper(r.index, visited);
            }
        }
    }

public:
    graph() {}

    ~graph() {
        nodes.clear();
    }

    bool isempty() const {
        return nodes.empty();
    }

    int vertexcount() const {
        return nodes.size();
    }
    int getvertexindex(T value) const {
        return getindex(value);
    }

    T getvertexbyindex(int idx) const {
        return nodes[idx].vertex;
    }

    int edgecount() const {
        int count = 0;
        for (auto& n : nodes) {
            count += n.neighbors.size();
        }
        return count;
    }

    bool searchvertex(T value) const {
        return getindex(value) != -1;
    }

    void addvertex(T value) {
        if (getindex(value) == -1) {
            Gnode<T> newnode;
            newnode.vertex = value;
            nodes.push_back(newnode);
        }
    }

    void deletevertex(T value) {
        int idx = getindex(value);
        if (idx == -1) {
            return;
        }

        for (auto& n : nodes) {
            for (auto it = n.neighbors.begin(); it != n.neighbors.end();) {
                if (it->index == idx) {
                    it = n.neighbors.erase(it);
                } else {
                    if (it->index > idx) {
                        it->index--;
                    }
                    ++it;
                }
            }
        }

        nodes.erase(nodes.begin() + idx);
    }

    bool edgeexists(T u, T v) const {
        int ui = getindex(u);
        int vi = getindex(v);

        if (ui == -1 || vi == -1) {
            return false;
        }

        for (Road r : nodes[ui].neighbors) {
            if (r.index == vi) {
                return true;
            }
        }
        return false;
    }

    void addedge(T u, T v, double length, double maxspeed, int capacity, int flow = 0, int queueLength = 0) {
        int ui = getindex(u);
        int vi = getindex(v);

        if (ui == -1 || vi == -1) {
            return;
        }

        if (edgeexists(u, v)) {
            return;
        }

        Road r;
        r.index = vi;
        r.length = length;
        r.maxspeed = maxspeed;
        r.capacity = capacity;
        r.flow = flow;
        r.queueLength = queueLength;
//Travel time = distance ÷ speed
        if (maxspeed > 0) {
            r.travelTime = length / maxspeed;   // free-flow travel time for now
        } else {
            r.travelTime = numeric_limits<double>::infinity();
        }

        nodes[ui].neighbors.push_back(r);
    }

    void deleteedge(T u, T v) {
        int ui = getindex(u);
        int vi = getindex(v);

        if (ui == -1 || vi == -1) {
            return;
        }

        for (auto it = nodes[ui].neighbors.begin(); it != nodes[ui].neighbors.end(); ++it) {
            if (it->index == vi) {
                nodes[ui].neighbors.erase(it);
                break;
            }
        }
    }

    void display() const {
        for (auto& n : nodes) {
            cout << n.vertex << " : ";

            for (Road r : n.neighbors) {
                cout << nodes[r.index].vertex
                     << "(len=" << r.length
                     << ", speed=" << r.maxspeed
                     << ", cap=" << r.capacity
                     << ", flow=" << r.flow
                     << ", queue=" << r.queueLength
                     << ", time=" << r.travelTime
                     << ") ";
            }
            cout << endl;
        }
    }

    void BFS(T start) const {
        int s = getindex(start);
        if (s == -1) {
            cout << "Vertex not found" << endl;
            return;
        }

        vector<bool> visited(nodes.size(), false);
        queue<int> q;

        visited[s] = true;
        q.push(s);

        while (!q.empty()) {
            int cur = q.front();
            q.pop();

            cout << nodes[cur].vertex << " ";

            for (Road r : nodes[cur].neighbors) {
                if (!visited[r.index]) {
                    visited[r.index] = true;
                    q.push(r.index);
                }
            }
        }
        cout << endl;
    }

    void startDFS(T start) {
        int s = getindex(start);
        if (s == -1) {
            cout << "Vertex not found" << endl;
            return;
        }

        vector<bool> visited(nodes.size(), false);
        DFShelper(s, visited);
        cout << endl;
    }

    vector<T> getshortestpath(T start, T destination) const { //dijakstras
        int src = getindex(start);  //cost=Travel time
        int dest = getindex(destination);

        vector<T> finalPath;

        if (src == -1 || dest == -1) {
            return finalPath;
        }

        int v = nodes.size();
        vector<double> dist(v, numeric_limits<double>::infinity());
        vector<int> parent(v, -1);

        dist[src] = 0.0;

        priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
        pq.push(make_pair(0.0, src));

        while (!pq.empty()) {
            double d = pq.top().first;
            int u = pq.top().second;
            pq.pop();

            if (d > dist[u]) {
                continue;
            }

            for (Road r : nodes[u].neighbors) {
                int neighbour = r.index;
                double cost = r.travelTime;

                if (dist[u] != numeric_limits<double>::infinity() && dist[neighbour] > dist[u] + cost) {
                    dist[neighbour] = dist[u] + cost;
                    parent[neighbour] = u;
                    pq.push(make_pair(dist[neighbour], neighbour));
                }
            }
        }

        if (dist[dest] == numeric_limits<double>::infinity()) {
            return finalPath;
        }

        vector<int> pathIndexes;
        int current = dest;

        while (current != -1) {
            pathIndexes.push_back(current);
            current = parent[current];
        }

        reverse(pathIndexes.begin(), pathIndexes.end());

        for (int idx : pathIndexes) {
            finalPath.push_back(nodes[idx].vertex);
        }

        return finalPath;
    }
double getcongestion(T start, T destination) {   //congestion = flow / capacity
    int startindex = getindex(start);
    int destinationindex = getindex(destination);

    if (startindex == -1 || destinationindex == -1) {
        cout << "Source or destination not found" << endl;
        return 0;
    }

    for (Road r : nodes[startindex].neighbors) {
        if (r.index == destinationindex) {
            if (r.capacity == 0) {
                return 0;
            }
            return (double)r.flow / r.capacity;
        }
    }
    return -1;
}

void updateflow(T start, T destination, int newflow) {  //To manually set the number of vehicles on a road.
    int startindex = getindex(start);
    int destinationindex = getindex(destination);

    if (startindex == -1 || destinationindex == -1) {
        cout << "Source or destination not found" << endl;
        return;
    }

    for (Road& r : nodes[startindex].neighbors) {
        if (r.index == destinationindex) {
            r.flow = newflow;
            return;
        }
    }
}

void updatequeue(T start, T destination, int newqueuelength) {
    int startindex = getindex(start);
    int destinationindex = getindex(destination);

    if (startindex == -1 || destinationindex == -1) {
        cout << "Source or destination not found" << endl;
        return;
    }

    for (Road& r : nodes[startindex].neighbors) {
        if (r.index == destinationindex) {
            r.queueLength = newqueuelength;
            return;
        }
    }
}

void updatetraveltime(T start, T destination, double alpha = 0.15, double beta = 4.0) {
    int startindex = getindex(start);
    int destinationindex = getindex(destination);

    if (startindex == -1 || destinationindex == -1) {
        cout << "Source or destination not found" << endl;
        return;
    }

    for (Road& r : nodes[startindex].neighbors) {
        if (r.index == destinationindex) {
            if (r.maxspeed <= 0) {
                r.travelTime = numeric_limits<double>::infinity();
                return;
            }

            double freetime = r.length / r.maxspeed;
            double congestion = 0;

            if (r.capacity > 0) {
                congestion = (double)r.flow / r.capacity;
            }
            //alpha controls how strongly congestion affects time.
            //beta controls how sharply travel time increases when congestion gets high.
            r.travelTime = freetime * (1 + alpha * pow(congestion, beta));
            //If road is full, congestion is high, travel time becomes larger
            return;

        }
    }
}

void updatetraveltimeall(double alpha = 0.15, double beta = 4.0) {
    for (Gnode<T>& n : nodes) {
        for (Road& r : n.neighbors) {
            if (r.maxspeed <= 0) {
                r.travelTime = numeric_limits<double>::infinity();
                continue;
            }

            double freeTime = r.length / r.maxspeed;  //
            double congestion = 0.0;

            if (r.capacity > 0) {
                congestion = (double)r.flow / r.capacity;
            }

            r.travelTime = freeTime * (1 + alpha * pow(congestion, beta));
        }
    }
}
    void increaseflow(T start, T destination) {
        //Used when a vehicle moves onto a road.
        int startindex = getindex(start);
        int destinationindex = getindex(destination);

        if (startindex == -1 || destinationindex == -1) {
            return;
        }

        for (Road& r : nodes[startindex].neighbors) {
            if (r.index == destinationindex) {
                r.flow++;
                return;
            }
        }
    }

    void decreaseflow(T start, T destination) { //“One vehicle has left this road.
        int startindex = getindex(start);
        int destinationindex = getindex(destination);

        if (startindex == -1 || destinationindex == -1) {
            return;
        }

        for (Road& r : nodes[startindex].neighbors) {
            if (r.index == destinationindex) {
                if (r.flow > 0) {
                    r.flow--;
                }
                return;
            }
        }
    }
    double getaveragecongestion() const {
        double totalCongestion = 0.0;
        int edgeCounter = 0;

        for (const Gnode<T>& n : nodes) {
            for (Road r : n.neighbors) {
                if (r.capacity > 0) {
                    totalCongestion += (double)r.flow / r.capacity;
                    edgeCounter++;
                }
            }
        }

        if (edgeCounter == 0) {
            return 0;
        }

        return totalCongestion / edgeCounter;
    }
    double getobjectivevalue(double alpha = 1.0, double beta = 1.0) const {
        double total = 0.0;

        for (const Gnode<T>& n : nodes) {
            for (Road r : n.neighbors) {
                double congestion = 0.0;

                if (r.capacity > 0) {
                    congestion = (double)r.flow / r.capacity;
                }

                total += alpha * r.queueLength + beta * pow(congestion, 2);
            }
        }

        return total;
    }
};

#endif