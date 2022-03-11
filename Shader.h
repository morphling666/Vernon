
//#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <glad/glad.h>
#include <opencv2/opencv.hpp>

class Shader {
public:
  Shader(std::string vertex_file_path, std::string fragment_file_path) {
    vertexFilePath = vertex_file_path;
    fragmentFilePath = fragment_file_path;
  }
  GLuint LoadShaders();
  GLuint LoadTexture(GLuint shaderProgramID, std::string textureFileName);
  void ActiveTexture(GLuint textureID);

private:
  const char *getShaderContent(std::string &shaderFileName);
  std::string vertexFilePath;
  std::string fragmentFilePath;
};
