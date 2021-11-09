#include "Scene.h"

void Scene::SceneButtonCallback(GLFWwindow *window, int button, int action, int mods){
    double clickPointX, clickPointY;
    glfwGetCursorPos(window, &clickPointX, &clickPointY);
    // curPos.first = 2 * (clickPointX / screenWidth) - 1.0;
	// curPos.second = 1.0 - 2 * (clickPointY / screenHeight);
    curPos.first = 2 * clickPointX - screenWidth;
	curPos.second = screenHeight - 2 * clickPointY;
    for(int i=0;i<objVec.size();++i){
        objVec[i]->MouseCallback(window, button, action, mods, curPos, prevPos);
    }
    prevPos = curPos;
}