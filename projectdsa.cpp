#include <iostream>
#include <vector>
#include "graphheaderproject.h"
using namespace std;

struct Vehicle {
    int id;
    char source;
    char destination;
    char currentNode;
    vector<char> path;
    int pathIndex;
    bool arrived;
    bool started;
    int stepstaken;  //used for performance metrices
};

class TrafficSignal {
private:
    graph<char>& city;
    vector<int> greenSignal;

public:
    TrafficSignal(graph<char>& g) : city(g) {
        greenSignal.resize(city.vertexcount(), -1);
    }

    void resetSignals() {
        for (int i = 0; i < greenSignal.size(); i++) {
            greenSignal[i] = -1;
        }
    }

    void setGreenSignal(char intersection, char fromRoad) {
        int intersectionIndex = city.getvertexindex(intersection);
        int fromIndex = city.getvertexindex(fromRoad);

        if (intersectionIndex == -1 || fromIndex == -1) {
            return;
        }

        greenSignal[intersectionIndex] = fromIndex;  //giving green signal for the vehciles coming from road to intersection
    }

    bool canMove(char from, char to) const { //whether a vehicle is allowed to move from one node to another.
        int toIndex = city.getvertexindex(to);
        int fromIndex = city.getvertexindex(from);

        if (toIndex == -1 || fromIndex == -1) {
            return false;
        }

        if (greenSignal[toIndex] == -1) {
            return true;
        }
//If signal is set, then only allow movement
        return greenSignal[toIndex] == fromIndex;
    }

    void updateSignalsByQueue(const vector<Vehicle>& vehicles) {  //Outer loop selects one vehicle’s next road.
        //Inner loop counts how many vehicles want to use that same next road.
        //The road with more waiting vehicles gets green signal.”
        resetSignals();
        //This stores the highest waiting count for each intersection.
        vector<int> bestCount(city.vertexcount(), -1);

        for (int i = 0; i < vehicles.size(); i++) {
            if (!vehicles[i].arrived && !vehicles[i].path.empty()) {
                //This means the vehicle has not reached the last node of its path.
                if (vehicles[i].pathIndex < vehicles[i].path.size() - 1) {
                    char from = vehicles[i].path[vehicles[i].pathIndex];
                    char to = vehicles[i].path[vehicles[i].pathIndex + 1];

                    int fromIndex = city.getvertexindex(from);
                    int toIndex = city.getvertexindex(to);

                    if (fromIndex == -1 || toIndex == -1) {
                        continue;
                    }

                    int waitingCount = 0;

                    for (int j = 0; j < vehicles.size(); j++) {
                        if (!vehicles[j].arrived && !vehicles[j].path.empty()) {
                            if (vehicles[j].pathIndex < vehicles[j].path.size() - 1) {
                                char otherFrom = vehicles[j].path[vehicles[j].pathIndex];
                                char otherTo = vehicles[j].path[vehicles[j].pathIndex + 1];

                                int otherFromIndex = city.getvertexindex(otherFrom);
                                int otherToIndex = city.getvertexindex(otherTo);

                                if (otherFromIndex == fromIndex && otherToIndex == toIndex) {
                                    waitingCount++;
                                }
                            }
                        }
                    }

                    if (waitingCount > bestCount[toIndex]) {
                        bestCount[toIndex] = waitingCount;
                        greenSignal[toIndex] = fromIndex;
                    }
                }
            }
        }
    }

    void displaySignals() const {
        cout << "Current Green Signals:\n";

        for (int i = 0; i < greenSignal.size(); i++) {
            if (greenSignal[i] != -1) {
                cout << city.getvertexbyindex(greenSignal[i])
                     << " -> "
                     << city.getvertexbyindex(i)
                     << " is GREEN" << endl;
            }
        }

        cout << "------------------------" << endl;
    }
};

class TrafficSystem {
private:
    graph<char>& city;
    vector<Vehicle> vehicles;
    TrafficSignal signalController;

public:
    TrafficSystem(graph<char>& g)
        : city(g), signalController(g) {
    }

    void addVehicle(int id, char source, char destination) {
        Vehicle v;
        v.id = id;
        v.source = source;
        v.destination = destination;
        v.currentNode = source;
        v.path = city.getshortestpath(source, destination);
        v.pathIndex = 0;
        v.arrived = false;
        v.started = false;
        v.stepstaken = 0;

        if (v.path.empty()) {
            cout << "No path found for vehicle " << id << endl;
        }

        vehicles.push_back(v);
    }

    void displayOneVehicle(const Vehicle& v) const {
        cout << "Vehicle ID: " << v.id << endl;
        cout << "Source: " << v.source << endl;
        cout << "Destination: " << v.destination << endl;
        cout << "Current Node: " << v.currentNode << endl;

        cout << "Path: ";
        if (v.path.empty()) {
            cout << "No Path";
        } else {
            for (int i = 0; i < v.path.size(); i++) {
                cout << v.path[i];
                if (i != v.path.size() - 1) {
                    cout << " -> ";
                }
            }
        }
        cout << endl;

        cout << "Path Index: " << v.pathIndex << endl;
        cout << "Started: " << (v.started ? "Yes" : "No") << endl;
        cout << "Arrived: " << (v.arrived ? "Yes" : "No") << endl;
        cout << "Steps Taken: " << v.stepstaken << endl;
        cout << "------------------------" << endl;
    }

    void displayAllVehicles() const {
        if (vehicles.empty()) {
            cout << "No vehicles in system" << endl;
            return;
        }

        for (int i = 0; i < vehicles.size(); i++) {
            displayOneVehicle(vehicles[i]);
        }
    }

    void moveVehicleOneStep(int id) {
        signalController.updateSignalsByQueue(vehicles);

        for (int i = 0; i < vehicles.size(); i++) {
            if (vehicles[i].id == id) {
                if (vehicles[i].arrived) {
                    cout << "Vehicle " << id << " already arrived" << endl;
                    return;
                }

                if (vehicles[i].path.empty()) {
                    cout << "Vehicle " << id << " has no valid path" << endl;
                    return;
                }

                if (vehicles[i].pathIndex < vehicles[i].path.size() - 1) {
                    char from = vehicles[i].path[vehicles[i].pathIndex];
                    char to = vehicles[i].path[vehicles[i].pathIndex + 1];

                    if (!signalController.canMove(from, to)) {
                        cout << "Vehicle " << id << " cannot move because signal is red" << endl;
                        return;
                    }

                    if (vehicles[i].started && vehicles[i].pathIndex > 0) {
                        char oldFrom = vehicles[i].path[vehicles[i].pathIndex - 1];
                        char oldTo = vehicles[i].path[vehicles[i].pathIndex];
                        city.decreaseflow(oldFrom, oldTo);
                    }

                    city.increaseflow(from, to);

                    vehicles[i].started = true;
                    vehicles[i].pathIndex++;
                    vehicles[i].currentNode = vehicles[i].path[vehicles[i].pathIndex];
                    vehicles[i].stepstaken++;
                }

                if (vehicles[i].currentNode == vehicles[i].destination) {
                    if (vehicles[i].pathIndex > 0) {
                        char lastFrom = vehicles[i].path[vehicles[i].pathIndex - 1];
                        char lastTo = vehicles[i].path[vehicles[i].pathIndex];
                        city.decreaseflow(lastFrom, lastTo);
                    }

                    vehicles[i].arrived = true;
                }

                city.updatetraveltimeall();
                return;
            }
        }

        cout << "Vehicle ID not found" << endl;
    }

    void moveAllVehiclesOneStep() {
        signalController.updateSignalsByQueue(vehicles);

        for (int i = 0; i < vehicles.size(); i++) {
            if (!vehicles[i].arrived && !vehicles[i].path.empty()) {
                if (vehicles[i].pathIndex < vehicles[i].path.size() - 1) {
                    char from = vehicles[i].path[vehicles[i].pathIndex];
                    char to = vehicles[i].path[vehicles[i].pathIndex + 1];

                    if (!signalController.canMove(from, to)) {
                        continue;
                    }

                    if (vehicles[i].started && vehicles[i].pathIndex > 0) {
                        char oldFrom = vehicles[i].path[vehicles[i].pathIndex - 1];
                        char oldTo = vehicles[i].path[vehicles[i].pathIndex];
                        city.decreaseflow(oldFrom, oldTo);
                    }

                    city.increaseflow(from, to);

                    vehicles[i].started = true;
                    vehicles[i].pathIndex++;
                    vehicles[i].currentNode = vehicles[i].path[vehicles[i].pathIndex];
                    vehicles[i].stepstaken++;
                }

                if (vehicles[i].currentNode == vehicles[i].destination) {
                    if (vehicles[i].pathIndex > 0) {
                        char lastFrom = vehicles[i].path[vehicles[i].pathIndex - 1];
                        char lastTo = vehicles[i].path[vehicles[i].pathIndex];
                        city.decreaseflow(lastFrom, lastTo);
                    }

                    vehicles[i].arrived = true;
                }
            }
        }

        city.updatetraveltimeall();
    }

    void rerouteVehicle(int id) {
        for (int i = 0; i < vehicles.size(); i++) {
            if (vehicles[i].id == id) {
                if (vehicles[i].arrived) {
                    cout << "Vehicle " << id << " already arrived, no rerouting needed" << endl;
                    return;
                }

                vector<char> newPath = city.getshortestpath(vehicles[i].currentNode, vehicles[i].destination);

                if (newPath.empty()) {
                    cout << "No new path found for vehicle " << id << endl;
                    return;
                }

                vehicles[i].path = newPath;
                vehicles[i].pathIndex = 0;

                cout << "Vehicle " << id << " rerouted successfully" << endl;
                return;
            }
        }

        cout << "Vehicle ID not found" << endl;
    }

    void rerouteAllVehicles() {
        for (int i = 0; i < vehicles.size(); i++) {
            if (!vehicles[i].arrived) {
                vector<char> newPath = city.getshortestpath(vehicles[i].currentNode, vehicles[i].destination);

                if (!newPath.empty()) {
                    vehicles[i].path = newPath;
                    vehicles[i].pathIndex = 0;
                }
            }
        }

        cout << "All active vehicles rerouted" << endl;
    }
    void displaySignals() const {
        signalController.displaySignals();
    }
    const vector<Vehicle>& getVehicles() const {
        return vehicles;
    }

};
class PerformanceMetrics {
public:
    int getArrivedVehicleCount(const vector<Vehicle>& vehicles) const {
        int count = 0;
        for (int i = 0; i < vehicles.size(); i++) {
            if (vehicles[i].arrived) {
                count++;
            }
        }
        return count;
    }

    int getActiveVehicleCount(const vector<Vehicle>& vehicles) const {
        int count = 0;
        for (int i = 0; i < vehicles.size(); i++) {
            if (!vehicles[i].arrived) {
                count++;
            }
        }
        return count;
    }

    int getThroughput(const vector<Vehicle>& vehicles) const {
        return getArrivedVehicleCount(vehicles);
    }

    double getAverageTravelSteps(const vector<Vehicle>& vehicles) const {
        int arrivedCount = 0;
        int totalSteps = 0;

        for (int i = 0; i < vehicles.size(); i++) {
            if (vehicles[i].arrived) {
                arrivedCount++;
                totalSteps += vehicles[i].stepstaken;
            }
        }

        if (arrivedCount == 0) {
            return 0;
        }

        return (double) totalSteps / arrivedCount;
    }

    void displayMetrics(const vector<Vehicle>& vehicles,const graph<char>& city) const {
        cout << "Performance Metrics:\n";
        cout << "Total Vehicles: " << vehicles.size() << endl;
        cout << "Arrived Vehicles: " << getArrivedVehicleCount(vehicles) << endl;
        cout << "Active Vehicles: " << getActiveVehicleCount(vehicles) << endl;
        cout << "Throughput: " << getThroughput(vehicles) << endl;
        cout << "Average Travel Steps: " << getAverageTravelSteps(vehicles) << endl;
        cout << "Objective Value: " << city.getobjectivevalue() << endl;
        cout << "Average Congestion Level: " << city.getaveragecongestion() << endl;
        cout  << endl;
    }

};
int main() {
    graph<char> city;
    city.addvertex('A');
    city.addvertex('B');
    city.addvertex('C');
    city.addvertex('D');
    city.addvertex('E');
    city.addedge('A', 'D', 10, 5, 20, 0, 5);
    city.addedge('B', 'D', 10, 5, 20, 0, 6);
    city.addedge('C', 'D', 10, 5, 20, 0, 8);
    city.addedge('D', 'E', 10, 5, 20, 0, 6);
    city.updatetraveltimeall();
    TrafficSystem system(city);
    PerformanceMetrics metrics;
    system.addVehicle(1, 'A', 'E');
    system.addVehicle(2, 'A', 'E');
    system.addVehicle(3, 'B', 'E');
    system.addVehicle(4, 'C', 'E');

    cout << "Initial Road Network:\n";
    city.display();
    cout << endl;
    cout << "Initial Vehicles:\n";
    system.displayAllVehicles();
    metrics.displayMetrics(system.getVehicles(),city);
    for (int round = 1; round <= 10; round++) {
        cout << "\n========== ROUND " << round << " ==========\n";
        system.moveAllVehiclesOneStep();
        cout << "\nSignals:\n";
        system.displaySignals();
        cout << "\nVehicles:\n";
        system.displayAllVehicles();
        cout << "\nRoad Network:\n";
        city.display();
        cout << endl;
        metrics.displayMetrics(system.getVehicles(),city);
        if (metrics.getActiveVehicleCount(system.getVehicles()) == 0) {
            cout << "All vehicles have reached their destinations.\n";
            break;
        }
    }

    return 0;
}



