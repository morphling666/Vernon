#include "object.h"
#include <string>
#include <vector>


class Triangle: public Object{
public:
	Triangle(std::string objectFilePath){
        scale = 1.0;
        angleY = 0.0;
        angleX = 0.0;
        loadObjectFile(objectFilePath);
	}
	void draw(GLFWwindow *window, GLuint programID, const char *shader_var, int screenWidth, int screenHeight,int mode);
	void MouseCallback(GLFWwindow *window, int button, int action, int mods,
						std::pair<double,double> &curPos,std::pair<double,double> &prevPos);
private:
    glm::mat4 getTransformMatrix(GLFWwindow *window, int screenWidth, int screenHeight);
    void loadObjectFile(std::string objectFilePath);
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::Vector3f> normal;
    std::vector<Eigen::VectorXf> texture;
    std::vector<Eigen::Vector3i> face_index;
    float angleY;
    float angleX;
    float scale;
};