#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include "Shader.h"
using namespace std;

const char *Shader::getShaderContent(const char *shaderFileName){
	ifstream ShaderFile;
	ShaderFile.open(shaderFileName);
	ShaderFile.seekg(0, ios::end);
	size_t len = ShaderFile.tellg();
	ShaderFile.seekg(0, std::ios::beg);
	char *ShaderSoucre = new char[len+1];
	ShaderFile.read(ShaderSoucre,len);
	ShaderSoucre[len] = '\0';
	return (const char *)ShaderSoucre;
}

GLuint Shader::LoadShaders(){
	const char *vertexShaderSoucre = getShaderContent(vertexFilePath);

    int vertexShader = glCreateShader(GL_VERTEX_SHADER);//创建顶点着色器
    glShaderSource(vertexShader,1,&vertexShaderSoucre,NULL);
    glCompileShader(vertexShader);
    int success;
    char infoLog[512];
    glGetShaderiv(vertexShader,GL_COMPILE_STATUS,&success);
    if(!success){
        glGetShaderInfoLog(vertexShader,512,NULL,infoLog);//获取出错log
        cout << "ERROR::SHADER::VERTEX::COMPILATION_FAILED\n" << infoLog << endl;
    }

	const char *fragmentShaderSource = getShaderContent(fragmentFilePath);
    
    int fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);//片段着色器
    glShaderSource(fragmentShader,1,&fragmentShaderSource,NULL);
    glCompileShader(fragmentShader);
    glGetShaderiv(fragmentShader,GL_COMPILE_STATUS,&success);
    if(!success){
        glGetShaderInfoLog(fragmentShader, 512, NULL, infoLog);//获取出错log
        cout << "ERROR::SHADER::FRAGMENT::COMPILATION_FAILED\n" << infoLog << endl;
    }
    //把两个着色器关联上一个着色器program
    int shaderProgram = glCreateProgram();
    glAttachShader(shaderProgram,vertexShader);//顶点着色器和片段着色器都关联上着色器程序
    glAttachShader(shaderProgram,fragmentShader);
    glLinkProgram(shaderProgram);
    glGetProgramiv(shaderProgram,GL_LINK_STATUS,&success);
    if(!success){
        glGetProgramInfoLog(shaderProgram, 512, NULL, infoLog);//出错log
        cout << "ERROR::SHADER::PROGRAM::LINKING_FAILED\n" << infoLog << endl;
    }
	glDetachShader(shaderProgram,vertexShader);
	glDetachShader(shaderProgram,fragmentShader);
    glDeleteShader(vertexShader);//删除，顶点着色器和片段着色器都不需要再使用，数据都在着色器程序内
    glDeleteShader(fragmentShader);

    return shaderProgram;
}

GLuint Shader::LoadTexture(GLuint shaderProgramID, const char *textureFileName){
	cv::Mat image_data = cv::imread(textureFileName);
	cv::cvtColor(image_data, image_data, cv::COLOR_RGB2BGR);
	int width = image_data.cols;
	int height = image_data.rows;
    GLuint texture1;
    glGenTextures(1, &texture1);
    glBindTexture(GL_TEXTURE_2D, texture1);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, image_data.ptr());
    glGenerateMipmap(GL_TEXTURE_2D);
    glUniform1i(glGetUniformLocation(shaderProgramID, "texture1"), 0);
    return texture1;
}

void Shader::ActiveTexture(GLuint textureID){
	glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, textureID);
}