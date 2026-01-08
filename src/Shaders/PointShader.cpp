//
// Created by quint on 12/17/2025.
//
#define ASSET_DIRECTORY "../assets/"
#include <GL/glew.h>
#include "PointShader.h"

PointShader::PointShader() : Col(1.0f,0.0f,0.0f),PointSize(5.0f) {
    ShaderProgram = load( ASSET_DIRECTORY "pointShader.vert", ASSET_DIRECTORY "constantFragmentShader.frag" );

    ColorLoc = glGetUniformLocation(ShaderProgram, "Color");
    assert(ColorLoc>=0);
    ModelViewProjLoc  = glGetUniformLocation(ShaderProgram, "ModelViewProjMat");
    assert(ModelViewProjLoc>=0);
    PointLoc = glGetUniformLocation(ShaderProgram, "PointSize");
    assert(PointLoc>=0);

}
void PointShader::activate(const BaseCamera& Cam) const
{
    BaseShader::activate(Cam);

    glUniform3f(ColorLoc, Col.R, Col.G, Col.B);
    glUniform1f(PointLoc, PointSize);
    // always update matrices
    Engine::Matrix ModelView = Cam.getViewMatrix() * ModelTransform;
    Engine::Matrix ModelViewProj = Cam.getProjectionMatrix() * ModelView;
    glUniformMatrix4fv(ModelViewProjLoc, 1, GL_FALSE, ModelViewProj.m);
}
void PointShader::color( const Color& c)
{
    Col = c;
}

void PointShader::pointSize(float size) {
    PointSize = size;
}
