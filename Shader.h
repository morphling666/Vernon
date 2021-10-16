
//#include <GL/glew.h>
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <opencv2/opencv.hpp>

class Shader{
public:
	Shader(const char *vertex_file_path,const char *fragment_file_path){
		vertexFilePath = vertex_file_path;
		fragmentFilePath = fragment_file_path;
	}
	GLuint LoadShaders();
	GLuint LoadTexture(GLuint shaderProgramID, const char *textureFileName);
	void ActiveTexture(GLuint textureID);
private:
	const char *getShaderContent(const char *shaderFileName);
	const char *vertexFilePath;
	const char *fragmentFilePath;
};
