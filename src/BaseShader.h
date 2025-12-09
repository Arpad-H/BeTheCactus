//
// Created by Arpad on 12/4/2025.
//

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
#include "Color.h"
#include "Vector.h"
#include "Matrix.h"
#include "Camera.h"

class BaseShader
{
public:
    BaseShader();
    virtual ~BaseShader() {}
    virtual void modelTransform(const Matrix& m) { ModelTransform = m; }
    virtual const Matrix& modelTransform() const { return ModelTransform; }

    virtual void activate(const BaseCamera& Cam) const;
    virtual void deactivate() const;

    bool load(const char* VertexShaderFile, const char* FragmentShaderFile);
    GLint getParameterID(const char* ParamenterName) const;
    GLuint getProgramID() const { return ShaderProgram; }
    void setParameter(GLint ID, float Param) const;
    void setParameter(GLint ID, int Param) const;
    void setParameter(GLint ID, const Vector& Param) const;
    void setParameter(GLint ID, const Color& Param) const;
    void setParameter(GLint ID, const Matrix& Param) const;
protected:
    char* loadFile(const char* File, unsigned int& Filesize);
    GLuint createShaderProgram(const char* VScode, const char* FScode);
    Matrix ModelTransform;
    GLuint ShaderProgram;

    static const BaseShader* ShaderInPipe;
};


#endif //ARAP_VISUALIZER_BASESHADER_H