// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#include <GL/glew.h>
#include "ConstantShader.h"

const char *CVertexShaderCode =
"#version 400\n"
"in vec4 VertexPos;"
"uniform mat4 ModelViewProjMat;"
"void main()"
"{"
"    gl_Position = ModelViewProjMat * VertexPos;"
"}";

const char *CFragmentShaderCode =
"#version 400\n"
"uniform vec3 Color;"
"out vec4 FragColor;"
"void main()"
"{"
"    FragColor = vec4(Color,1);"
"}";

ConstantShader::ConstantShader() : Col(1.0f,0.0f,0.0f)
{
    ShaderProgram = createShaderProgram( CVertexShaderCode, CFragmentShaderCode );
    
    ColorLoc = glGetUniformLocation(ShaderProgram, "Color");
    assert(ColorLoc>=0);
    ModelViewProjLoc  = glGetUniformLocation(ShaderProgram, "ModelViewProjMat");
    assert(ModelViewProjLoc>=0);
    
}
void ConstantShader::activate(const BaseCamera& Cam) const
{
    BaseShader::activate(Cam);
    if (UpdateState & COLOR_CHANGED)
        glUniform3f(ColorLoc, Col.R, Col.G, Col.B);
    // always update matrices
    Engine::Matrix ModelView = Cam.getViewMatrix() * ModelTransform;
    Engine::Matrix ModelViewProj = Cam.getProjectionMatrix() * ModelView;
    glUniformMatrix4fv(ModelViewProjLoc, 1, GL_FALSE, ModelViewProj.m);
}
void ConstantShader::color( const Color& c)
{
    Col = c;
    UpdateState |= COLOR_CHANGED;
}