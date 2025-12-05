#include "editor.h"
#include "env.h"
#include <stdio.h>

int main() {
    vernon::World::createWorld("robot");
    vernon::RobotSim simulator;
    simulator.run();
    return 0;
}