// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#ifndef ARAP_VISUALIZER_BASESHADER_H
#define ARAP_VISUALIZER_BASESHADER_H


#include <stdio.h>
#ifdef WIN32
#include <GL/glew.h>
#include <GLFW/glfw3.h>
#else
#define GLFW_INCLUDE_GLCOREARB
#define GLFW_INCLUDE_GLEXT
#include <GLFW/glfw3.h>
#endif
#include <iostream>
#include <assert.h>
#include "../Color.h"
#include "../Vector.h"
#include "../Matrix.h"
#include "../Camera.h"

class BaseShader
{
public:
    BaseShader();
    virtual ~BaseShader() {}
    virtual void modelTransform(const Engine::Matrix& m) { ModelTransform = m; }
    virtual const Engine::Matrix& modelTransform() const { return ModelTransform; }

    virtual void activate(const BaseCamera& Cam) const;
    virtual void deactivate() const;

    GLuint load(const char* VertexShaderFile, const char* FragmentShaderFile);
    GLint getParameterID(const char* ParamenterName) const;
    GLuint getProgramID() const { return ShaderProgram; }
    void setParameter(GLint ID, float Param) const;
    void setParameter(GLint ID, int Param) const;
    void setParameter(GLint ID, const Vector& Param) const;
    void setParameter(GLint ID, const Color& Param) const;
    void setParameter(GLint ID, const Engine::Matrix& Param) const;
protected:
    char* loadFile(const char* File, unsigned int& Filesize);
    GLuint createShaderProgram(const char* VScode, const char* FScode);
    Engine::Matrix ModelTransform;
    GLuint ShaderProgram;

    static const BaseShader* ShaderInPipe;
};


#endif //ARAP_VISUALIZER_BASESHADER_H