#include "arch/ui_system/application.h"

#include <stdio.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#define GL_SILENCE_DEPRECATION
#if defined(IMGUI_IMPL_OPENGL_ES2)
#include <GLES2/gl2.h>
#endif
#define GLFW_INCLUDE_GLCOREARB
#include <GLFW/glfw3.h> // Will drag system OpenGL headers

class Shader {
public:
    Shader(): shader_program_id(-1) {}
    void shaderInit(const std::string &vertexPath, const std::string &fragmentPath) {
            // 1. retrieve the vertex/fragment source code from filePath
        std::string vertexCode;
        std::string fragmentCode;
        std::ifstream vShaderFile;
        std::ifstream fShaderFile;
        // ensure ifstream objects can throw exceptions:
        vShaderFile.exceptions (std::ifstream::failbit | std::ifstream::badbit);
        fShaderFile.exceptions (std::ifstream::failbit | std::ifstream::badbit);
        try 
        {
            // open files
            vShaderFile.open(vertexPath);
            fShaderFile.open(fragmentPath);
            std::stringstream vShaderStream, fShaderStream;
            // read file's buffer contents into streams
            vShaderStream << vShaderFile.rdbuf();
            fShaderStream << fShaderFile.rdbuf();
            // close file handlers
            vShaderFile.close();
            fShaderFile.close();
            // convert stream into string
            vertexCode   = vShaderStream.str();
            fragmentCode = fShaderStream.str();
        }
        catch (std::ifstream::failure& e)
        {
            std::cout << "ERROR::SHADER::FILE_NOT_SUCCESSFULLY_READ: " << e.what() << std::endl;
        }
        const char* vShaderCode = vertexCode.c_str();
        const char * fShaderCode = fragmentCode.c_str();
        // 2. compile shaders
        unsigned int vertex, fragment;
        // vertex shader
        vertex = glCreateShader(GL_VERTEX_SHADER);
        glShaderSource(vertex, 1, &vShaderCode, NULL);
        glCompileShader(vertex);
        int success;
        char infoLog[1024];
        glGetShaderiv(vertex, GL_COMPILE_STATUS, &success);
        if (!success)
        {
            glGetShaderInfoLog(vertex, 1024, NULL, infoLog);
            std::cout << "ERROR::SHADER::VERTEX::COMPILATION_FAILED\n" << infoLog << std::endl;
        }
        // checkCompileErrors(vertex, "VERTEX");
        // fragment Shader
        fragment = glCreateShader(GL_FRAGMENT_SHADER);
        glShaderSource(fragment, 1, &fShaderCode, NULL);
        glCompileShader(fragment);
        // check for shader compile errors
        glGetShaderiv(fragment, GL_COMPILE_STATUS, &success);
        if (!success)
        {
            glGetShaderInfoLog(fragment, 1024, NULL, infoLog);
            std::cout << "ERROR::SHADER::FRAGMENT::COMPILATION_FAILED\n" << infoLog << std::endl;
        }
        // checkCompileErrors(fragment, "FRAGMENT");
        // shader Program
        shader_program_id = glCreateProgram();
        glAttachShader(shader_program_id, vertex);
        glAttachShader(shader_program_id, fragment);
        glLinkProgram(shader_program_id);
        // check for linking errors
        glGetProgramiv(shader_program_id, GL_LINK_STATUS, &success);
        if (!success) {
            glGetProgramInfoLog(shader_program_id, 1024, NULL, infoLog);
            std::cout << "ERROR::SHADER::PROGRAM::LINKING_FAILED\n" << infoLog << std::endl;
        }
        // checkCompileErrors(ID, "PROGRAM");
        // delete the shaders as they're linked into our program now and no longer necessary
        glDeleteShader(vertex);
        glDeleteShader(fragment);
    }
    inline void shaderBind() {
        glUseProgram(shader_program_id);
    }
    inline void shaderRelease() {}
    inline void shaderDelete() {
        glDeleteProgram(shader_program_id);
    }
    inline GLuint getProgramID() {
        return shader_program_id;
    }
    ~Shader() { shaderDelete(); }
protected:
    unsigned int shader_program_id;
};

class OpenGLFunction {
public:
    OpenGLFunction() {}
    void glGenBuffers(GLsizei n, GLuint *buffers) {
        return ::glGenBuffers(n, buffers);
    }
    void glBufferData(GLenum target, GLsizeiptr size, void *data, GLenum usage) {
        return ::glBufferData(target, size, data, usage);
    }
    void glBindBuffer(GLenum target, GLuint buffer) {
        return ::glBindBuffer(target, buffer);
    }
    void glDeleteBuffers(GLsizei n, const GLuint *buffers) {
        return ::glDeleteBuffers(n, buffers);
    }
    void glGenVertexArrays(GLsizei n, GLuint *arrays) {
        return ::glGenVertexArrays(n, arrays);
    }
    void glBindVertexArray(GLuint array) {
        return ::glBindVertexArray(array);
    }
    void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const GLvoid *pointer) {
        return ::glVertexAttribPointer(index, size, type, normalized, stride, pointer);
    }
    void glEnableVertexAttribArray(GLuint index) {
        return ::glEnableVertexAttribArray(index);
    }
    void glDeleteVertexArrays(GLsizei n, const GLuint *arrays) {
        return ::glDeleteVertexArrays(n, arrays);
    }
    void glDrawBuffers(GLsizei n, const GLenum *bufs) {
        return ::glDrawBuffers(n, bufs); 
    }
    void glDrawArrays(GLenum mode, GLint first, GLsizei count) {
        return ::glDrawArrays(mode, first, count);
    }
    void glDrawElements(GLenum mode, GLsizei count, GLenum type, const GLvoid *indices) {
        return ::glDrawElements(mode, count, type, indices);
    }
    void glGenFramebuffers(GLsizei n, GLuint *framebuffers) {
        return ::glGenFramebuffers(n, framebuffers);
    }
    void glBindFramebuffer(GLenum target, GLuint framebuffer) {
        return ::glBindFramebuffer(target, framebuffer);
    }
    void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level) {
        return ::glFramebufferTexture(target, attachment, texture, level);
    }
    GLenum glCheckFramebufferStatus(GLenum target) {
        return ::glCheckFramebufferStatus(target);
    }
    void glDeleteFramebuffers(GLsizei n, const GLuint *framebuffers) {
        return ::glDeleteFramebuffers(n, framebuffers);
    }
    void glGenRenderbuffers(GLsizei n, GLuint *renderbuffers) {
        return ::glGenRenderbuffers(n, renderbuffers);
    }
    void glBindRenderbuffer(GLenum target, GLuint renderbuffer) {
        return ::glBindRenderbuffer(target, renderbuffer);
    }
    void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) {
        return ::glRenderbufferStorage(target, internalformat, width, height);
    }
    void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer) {
        return ::glFramebufferRenderbuffer(target, attachment, renderbuffertarget, renderbuffer);
    }
    void glDeleteRenderbuffers(GLsizei n, const GLuint *renderbuffers) {
        return ::glDeleteRenderbuffers(n, renderbuffers);
    }
    void glGenerateMipmap(GLenum target) {
        return ::glGenerateMipmap(target);
    }
    void glGenTextures(GLsizei n, GLuint *textures) {
        return ::glGenTextures(n ,textures);
    }
    void glDeleteTextures(GLsizei n, const GLuint *textures) {
        return ::glDeleteTextures(n ,textures);
    }
    void glActiveTexture(GLenum texture) {
        return ::glActiveTexture(texture);
    }
    void glBindTexture(GLenum target, GLuint texture) {
        return ::glBindTexture(target, texture);
    }
    void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
#if defined (VERNON_OPENGL_ES3)
        return ::glTexImage2D(target, level, internalformat, width, 1, border, format, type, pixels);
#else
        return ::glTexImage1D(target, level, internalformat, width, border, format, type, pixels);
#endif
    }
    void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return ::glTexImage2D(target, level, internalformat, width, height, border, format, type, pixels);
    }
    void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth, GLint border, GLenum format, GLenum type, const GLvoid *pixels) {
        return ::glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, pixels);
    }
    void glTexParameteri(GLenum target, GLenum pname, GLint param) {
        return ::glTexParameteri(target, pname, param);
    }
    void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) {
        return ::glViewport(x, y, width, height);
    }
    GLint glGetUniformLocation(GLuint program, const GLchar *name) {
        return ::glGetUniformLocation(program, name);
    }
    void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat *value) {
        return ::glUniformMatrix4fv(location, count, transpose, value);
    }
    GLuint glGetUniformBlockIndex(GLuint program, const GLchar *uniformBlockName) {
        return ::glGetUniformBlockIndex(program, uniformBlockName);
    }
    void glUniformBlockBinding(GLuint program, GLuint uniformBlockIndex, GLuint uniformBlockBinding) {
        return ::glUniformBlockBinding(program, uniformBlockIndex, uniformBlockBinding);
    }
    void glUniform4fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform4fv(location, count, value);
    }
    void glUniform3fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform3fv(location, count, value);
    }
    void glUniform2fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform2fv(location, count, value);
    }
    void glUniform1fv(GLint location, GLsizei count, const GLfloat *value) {
        return ::glUniform1fv(location, count, value);
    }
    void glUniform1iv(GLint location, GLsizei count, const GLint *value) {
        return ::glUniform1iv(location, count, value);
    }
    void glBlendFunc(GLenum sfactor, GLenum dfactor) {
        return ::glBlendFunc(sfactor, dfactor);
    }
    void glDepthFunc(GLenum func) {
        return ::glDepthFunc(func);
    }
    void glClearColor(GLfloat red, GLfloat green, GLfloat blue, GLfloat alpha) {
        return ::glClearColor(red, green, blue, alpha);
    }
    void glClear(GLbitfield mask) {
        return ::glClear(mask);
    }
    void glEnable(GLenum cap) {
        return ::glEnable(cap);
    }
};

void exampleWindow() {
    // ImGui::Begin("Hello, world!");
    // ImGui::ColorEdit3("clear color", (float*)&clear_color);
    // ImGui::PushStyleColor(0, clear_color);
    // if (ImGui::Button("Button")) {
    //     // Buttons return true when clicked (most widgets return true when edited/activated)
    //     counter++;
    // }
    // ImGui::PopStyleColor();
    // ImGui::SameLine();
    // ImGui::Text("counter = %d", counter);
    // ImGui::Text("Application average %.3f ms/frame (%.1f FPS)", 1000.0f / io.Framerate, io.Framerate);
    // ImGui::End();
}

int main() {
    Vernon::Application app;
    Vernon::WindowHandle glw = app.buildWindow<Vernon::OpenGLWindow>(-1, "Robot Simulator", 1280, 720);
    Vernon::WindowHandle dock = app.buildWindow<Vernon::DockWindow>(glw);
    // first window
    Vernon::WindowHandle wd = app.buildWindow<Vernon::Window>(dock, "Hello World");
    Vernon::WindowHandle btn = app.buildWindow<Vernon::Button>(wd, "Test Button");
    // second window
    Vernon::WindowHandle wd2 = app.buildWindow<Vernon::Window>(dock, "Window2");
    Vernon::WindowHandle text2 = app.buildWindow<Vernon::Text>(wd2, "Window2 content");
    // third window
    Vernon::WindowHandle wd3 = app.buildWindow<Vernon::Window>(dock, "Window3");
    Vernon::WindowHandle text3 = app.buildWindow<Vernon::Text>(wd3, "Window3 content");
    // fourth window
    Vernon::WindowHandle wd4 = app.buildWindow<Vernon::Window>(dock, "Window4");
    Vernon::WindowHandle text4 = app.buildWindow<Vernon::Text>(wd4, "Window4 content");
    app.finalize(glw);
    // Our state
    Shader shader;
    shader.shaderInit("vert.glsl", "frag.glsl");
    float vertices[] = {
        -0.5f, -0.5f, 0.0f, // left  
         0.5f, -0.5f, 0.0f, // right 
         0.0f,  0.5f, 0.0f  // top   
    }; 
    OpenGLFunction func;
    unsigned int VBO, VAO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    // bind the Vertex Array Object first, then bind and set vertex buffer(s), and then configure vertex attributes(s).
    glBindVertexArray(VAO);

    func.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // note that this is allowed, the call to glVertexAttribPointer registered VBO as the vertex attribute's bound vertex buffer object so afterwards we can safely unbind
    glBindBuffer(GL_ARRAY_BUFFER, 0); 

    // You can unbind the VAO afterwards so other VAO calls won't accidentally modify this VAO, but this rarely happens. Modifying other
    // VAOs requires a call to glBindVertexArray anyways so we generally don't unbind VAOs (nor VBOs) when it's not directly necessary.
    glBindVertexArray(0);
    std::shared_ptr<Vernon::OpenGLWindow> gl_win = std::dynamic_pointer_cast<Vernon::OpenGLWindow>(app.getWindow(glw));
    ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
    gl_win->render_pass = [&]() {
        ImVec2 currentCurPos = ImGui::GetMousePos();
        std::dynamic_pointer_cast<Vernon::Text>(app.getWindow(text2))->content() = 
            "pos x=" + std::to_string(currentCurPos.x) + ",pos y=" + std::to_string(currentCurPos.y);
        // std::cout<<"pos x="<<currentCurPos.x<<",pos y="<<currentCurPos.y<<std::endl;
        int display_w, display_h;
        glfwGetFramebufferSize(gl_win->window(), &display_w, &display_h);
        std::shared_ptr<Vernon::DockWindow> dock_win = std::dynamic_pointer_cast<Vernon::DockWindow>(app.getWindow(dock));
        ImVec2 size = ImGui::GetMainViewport()->Size;
        ImVec2 pos = ImGui::GetMainViewport()->Pos;
        ImGuiDockNode* node = dock_win->getCentralNode();
        // glViewport(0, 0, display_w, display_h);
        glViewport(2 * node->Pos.x - 2 * pos.x, display_h - 2 * node->Pos.y + 2 * pos.y - 2 * node->Size.y, 2 * node->Size.x, 2 * node->Size.y);
        // printf("pos x=%f,y=%f, size x=%f, y=%f\n", node->Pos.x, node->Pos.y, node->Size.x, node->Size.y);
        glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        // draw our first triangle
        shader.shaderBind();
        glBindVertexArray(VAO); // seeing as we only have a single VAO there's no need to bind it every time, but we'll do so to keep things a bit more organized
        glDrawArrays(GL_TRIANGLES, 0, 3);
    };
    app.run();
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    return 0;
}