//
// Created by quint on 1/8/2026.
//
#include <GL/glew.h>
#include "VertexColorShader.h"

static const char *CFragmentShaderCode =
"#version 400\n"
"uniform vec3 Color;"
"out vec4 FragColor;"
"void main()"
"{"
   " FragColor = vec4(Color, 1.0);"
"}";
static const char *CVertexShaderCode =
"#version 400\n"
"in vec4 VertexPos;"
"uniform mat4 ModelViewProjMat;"
"void main()"
"{"
"    gl_Position = ModelViewProjMat * VertexPos;"
"}";

VertexColorShader::VertexColorShader()
{
    ShaderProgram = createShaderProgram( CVertexShaderCode, CFragmentShaderCode );

    ColorLoc = glGetUniformLocation(ShaderProgram, "Color");
    assert(ColorLoc>=0);
    ModelViewProjLoc  = glGetUniformLocation(ShaderProgram, "ModelViewProjMat");
    assert(ModelViewProjLoc>=0);

}
void VertexColorShader::activate(const BaseCamera& Cam) const
{
    BaseShader::activate(Cam);

    // always update matrices
    Engine::Matrix ModelView = Cam.getViewMatrix() * ModelTransform;
    Engine::Matrix ModelViewProj = Cam.getProjectionMatrix() * ModelView;
    glUniformMatrix4fv(ModelViewProjLoc, 1, GL_FALSE, ModelViewProj.m);
}