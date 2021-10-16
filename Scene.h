#include "basic_shape/object.h"
#include <vector>

class Scene{
public:
    Scene(){}
    Scene(int scr_width, int scr_height){
        screenWidth = scr_width;
        screenHeight = scr_height;
        curPos = {0.0, 0.0};
        prevPos = {0.0, 0.0};
    }
    Scene &operator=(const Scene &scene){
        screenWidth = scene.screenWidth;
        screenHeight = scene.screenHeight;
        curPos = scene.curPos;
        prevPos = scene.prevPos;
        return *this;
    }
    void SceneButtonCallback(GLFWwindow *window, int button, int action, int mods);
    void AddObject(Object *obj){
        objVec.push_back(obj);
    }
    // void AddLight(Light &l){
    //     light.push_back(l);
    // }
    void RayTracing(){}
private:
    std::vector<Object *> objVec;
    //std::vector<Light> light;
    std::pair<double,double> curPos;
    std::pair<double,double> prevPos;
    int screenWidth;
    int screenHeight;
    void (*callbackfunc)(GLFWwindow*,int,int,int);
};