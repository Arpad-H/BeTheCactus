// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#include <GL/glew.h>

#include "PhongShader.h"



const char* VertexShaderCode =
"#version 400\n"
"layout(location=0) in vec4 VertexPos;\n"
"layout(location=1) in vec4 VertexNormal;\n"
"layout(location=2) in vec2 VertexTexcoord;\n"
"layout(location=3) in float Selected;\n"
"out vec3 Position;\n"
"out vec3 Normal;\n"
"out vec2 Texcoord;\n"
"out float vSelected;\n"
"uniform mat4 ModelMat;\n"
"uniform mat4 ModelViewProjMat;\n"
"void main()\n"
"{\n"
"    Position  = (ModelMat * VertexPos).xyz;\n"
"    Normal    = normalize((ModelMat * VertexNormal).xyz);\n"
"    Texcoord  = VertexTexcoord;\n"
"    vSelected = Selected;\n"
"    gl_Position = ModelViewProjMat * VertexPos;\n"
"}";


const char* FragmentShaderCode =
"#version 400\n"
"uniform vec3 EyePos;\n"
"uniform vec3 LightPos;\n"
"uniform vec3 LightColor;\n"
"uniform vec3 DiffuseColor;\n"
"uniform vec3 SpecularColor;\n"
"uniform vec3 AmbientColor;\n"
"uniform float SpecularExp;\n"
"uniform sampler2D DiffuseTexture;\n"
"uniform vec3 HighlightColor;\n"
"uniform float HighlightStrength;\n"
"in vec3 Position;\n"
"in vec3 Normal;\n"
"in vec2 Texcoord;\n"
"in float vSelected;\n"
"out vec4 FragColor;\n"
"float sat(float a)\n"
"{ return clamp(a, 0.0, 1.0); }\n"
"void main()\n"
"{\n"
"    vec4 DiffTex = texture(DiffuseTexture, Texcoord);\n"
"    if (DiffTex.a < 0.3) discard;\n"
"    vec3 N = normalize(Normal);\n"
"    vec3 L = normalize(LightPos - Position);\n"
"    vec3 E = normalize(EyePos - Position);\n"
"    vec3 R = reflect(-L, N);\n"
"    vec3 diffuse  = LightColor * DiffuseColor * sat(dot(N, L));\n"
"    vec3 specular = LightColor * SpecularColor * pow(sat(dot(R, E)), SpecularExp);\n"
"    vec3 phong = (diffuse + AmbientColor) * DiffTex.rgb + specular;\n"
"    float h = vSelected * HighlightStrength;\n"
"    vec3 finalColor = mix(phong, HighlightColor, h);\n"
"    FragColor = vec4(finalColor, DiffTex.a);\n"
"}";

PhongShader::PhongShader(bool LoadStaticShaderCode) :
    DiffuseColor(0.8f, 0.8f, 0.8f),
    SpecularColor(0.5f, 0.5f, 0.5f),
    AmbientColor(0.5f, 0.5f, 0.5f),
    SpecularExp(20.0f),
    LightPos(20.0f, 20.0f, 20.0f),
    LightColor(1, 1, 1),
    DiffuseTexture(Texture::defaultTex()),
    UpdateState(0xFFFFFFFF),
    HighlightColor(1.0f, 1.0f, 0.0f),
    HighlightStrength(1.0f)
{
    if (!LoadStaticShaderCode)
        return;
    ShaderProgram = createShaderProgram(VertexShaderCode, FragmentShaderCode);
    assignLocations();
}
void PhongShader::assignLocations()
{
    DiffuseColorLoc = glGetUniformLocation(ShaderProgram, "DiffuseColor");
    AmbientColorLoc = glGetUniformLocation(ShaderProgram, "AmbientColor");
    SpecularColorLoc = glGetUniformLocation(ShaderProgram, "SpecularColor");
    SpecularExpLoc = glGetUniformLocation(ShaderProgram, "SpecularExp");
    DiffuseTexLoc = glGetUniformLocation(ShaderProgram, "DiffuseTexture");
    LightPosLoc = glGetUniformLocation(ShaderProgram, "LightPos");
    LightColorLoc = glGetUniformLocation(ShaderProgram, "LightColor");
    EyePosLoc = glGetUniformLocation(ShaderProgram, "EyePos");
    ModelMatLoc = glGetUniformLocation(ShaderProgram, "ModelMat");
    ModelViewProjLoc = glGetUniformLocation(ShaderProgram, "ModelViewProjMat");
    HighlightColorLoc =
        glGetUniformLocation(ShaderProgram, "HighlightColor");
    HighlightStrengthLoc =
        glGetUniformLocation(ShaderProgram, "HighlightStrength");

    assert(HighlightColorLoc >= 0);
    assert(HighlightStrengthLoc >= 0);
}
void PhongShader::activate(const BaseCamera& Cam) const
{
    BaseShader::activate(Cam);

    // update uniforms if necessary
    if (UpdateState & DIFF_COLOR_CHANGED)
        glUniform3f(DiffuseColorLoc, DiffuseColor.R, DiffuseColor.G, DiffuseColor.B);
    if (UpdateState & AMB_COLOR_CHANGED)
        glUniform3f(AmbientColorLoc, AmbientColor.R, AmbientColor.G, AmbientColor.B);
    if (UpdateState & SPEC_COLOR_CHANGED)
        glUniform3f(SpecularColorLoc, SpecularColor.R, SpecularColor.G, SpecularColor.B);
    if (UpdateState & SPEC_EXP_CHANGED)
        glUniform1f(SpecularExpLoc, SpecularExp);

    DiffuseTexture->activate(0);
    if (UpdateState & DIFF_TEX_CHANGED && DiffuseTexture)
        glUniform1i(DiffuseTexLoc, 0);

    if (UpdateState & LIGHT_COLOR_CHANGED)
        glUniform3f(LightColorLoc, LightColor.R, LightColor.G, LightColor.B);
    if (UpdateState & LIGHT_POS_CHANGED)
        glUniform3f(LightPosLoc, LightPos.X, LightPos.Y, LightPos.Z);

    // always update matrices
    Engine::Matrix ModelViewProj = Cam.getProjectionMatrix() * Cam.getViewMatrix() * modelTransform();
    glUniformMatrix4fv(ModelMatLoc, 1, GL_FALSE, modelTransform().m);
    glUniformMatrix4fv(ModelViewProjLoc, 1, GL_FALSE, ModelViewProj.m);

    Vector EyePos = Cam.position();
    glUniform3f(EyePosLoc, EyePos.X, EyePos.Y, EyePos.Z);

    UpdateState = 0x0;

    glUniform3f(
        HighlightColorLoc,
        HighlightColor.R,
        HighlightColor.G,
        HighlightColor.B
    );
    glUniform1f(HighlightStrengthLoc, HighlightStrength);
}
void PhongShader::diffuseColor(const Color& c)
{
    DiffuseColor = c;
    UpdateState |= DIFF_COLOR_CHANGED;
}
void PhongShader::ambientColor(const Color& c)
{
    if(c.B<0.1){
        AmbientColor.B = c.B+0.2;
    }
    AmbientColor.R = c.R;
    AmbientColor.G = c.G;
    UpdateState |= AMB_COLOR_CHANGED;
}
void PhongShader::specularColor(const Color& c)
{
    SpecularColor = c;
    UpdateState |= SPEC_COLOR_CHANGED;
}
void PhongShader::specularExp(float exp)
{
    SpecularExp = exp;
    UpdateState |= SPEC_EXP_CHANGED;
}
void PhongShader::lightPos(const Vector& pos)
{
    LightPos = pos;
    UpdateState |= LIGHT_POS_CHANGED;
}
void PhongShader::lightColor(const Color& c)
{
    LightColor = c;
    UpdateState |= LIGHT_COLOR_CHANGED;
}

void PhongShader::diffuseTexture(const Texture* pTex)
{
    DiffuseTexture = pTex;
    if (!DiffuseTexture)
        DiffuseTexture = Texture::defaultTex();

    UpdateState |= DIFF_TEX_CHANGED;
}

void PhongShader::highlightColor(const Color& c)
{
    HighlightColor = c;
}

void PhongShader::highlightStrength(float s)
{
    HighlightStrength = std::clamp(s, 0.0f, 1.0f);
}