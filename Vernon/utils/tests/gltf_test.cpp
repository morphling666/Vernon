#include "utils/gltf.h"
using namespace std;

int main() {
    GLTF gltf;
    string name = "../models/cave/cave.gltf";
    gltf.loadGLTF(name);
    return 0;
}
