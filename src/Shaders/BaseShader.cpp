// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#include <GL/glew.h>

#include "BaseShader.h"
#include "../AssetPath.h"
#include <fstream>

const BaseShader* BaseShader::ShaderInPipe = NULL;

BaseShader::BaseShader()
{
    ModelTransform.identity();
}

GLuint BaseShader::load(const char* VertexShaderFile, const char* FragmentShaderFile)
{
    unsigned int VSFileSize = 0;
    unsigned int FSFileSize = 0;
    char* VSFileData = NULL;
    char* FSFileData = NULL;

    VSFileData = loadFile(VertexShaderFile, VSFileSize);
    if (!VSFileData)
    {
        std::cout << "Unable to load shader file " << VertexShaderFile << std::endl;
        return false;
    }

    FSFileData = loadFile(FragmentShaderFile, FSFileSize);
    if (!FSFileData)
    {
        std::cout << "Unable to load shader file " << FragmentShaderFile << std::endl;
        return false;
    }

    ShaderProgram = createShaderProgram(VSFileData, FSFileData);

    delete[] VSFileData;
    delete[] FSFileData;

    return ShaderProgram;
}

GLuint BaseShader::createShaderProgram(const char* VScode, const char* FScode)
{
    ModelTransform.identity();
    const unsigned int LogSize = 64 * 1024;
    char ShaderLog[LogSize];
    GLsizei WrittenToLog = 0;
    GLint Success = 0;

    GLuint VS = glCreateShader(GL_VERTEX_SHADER);
    GLuint FS = glCreateShader(GL_FRAGMENT_SHADER);

    GLenum Error = glGetError();
    if (Error != 0)
    {
        std::cout << "Unable to create shader objects. Please ensure that the Shader is used for the first time AFTER successful creation of an OpenGL context!";
        exit(0);
    }

    glShaderSource(VS, 1, &VScode, NULL);
    glShaderSource(FS, 1, &FScode, NULL);

    glCompileShader(VS);
    glGetShaderiv(VS, GL_COMPILE_STATUS, &Success);
    if (Success == GL_FALSE)
    {

        sprintf(ShaderLog, "VS:");
        WrittenToLog += 3;
        GLsizei Written = 0;
        glGetShaderInfoLog(VS, LogSize - WrittenToLog, &Written, &ShaderLog[WrittenToLog]);
        WrittenToLog += Written;
    }

    glCompileShader(FS);
    glGetShaderiv(FS, GL_COMPILE_STATUS, &Success);
    if (Success == GL_FALSE)
    {
        sprintf(&ShaderLog[WrittenToLog], "FS:");
        WrittenToLog += 3;
        GLsizei Written = 0;
        glGetShaderInfoLog(FS, LogSize - WrittenToLog, &Written, &ShaderLog[WrittenToLog]);
        WrittenToLog += Written;
    }

    if (WrittenToLog > 0)
    {
        // compilation failed
        std::cout << ShaderLog;
        exit(0);
    }

    ShaderProgram = glCreateProgram();
    assert(ShaderProgram);

    glAttachShader(ShaderProgram, VS);
    glDeleteShader(VS);
    glAttachShader(ShaderProgram, FS);
    glDeleteShader(FS);
    glLinkProgram(ShaderProgram);

    glGetProgramiv(ShaderProgram, GL_LINK_STATUS, &Success);
    if (Success == GL_FALSE)
        glGetShaderInfoLog(ShaderProgram, LogSize - WrittenToLog, NULL, &ShaderLog[WrittenToLog]);

    if (WrittenToLog > 0)
    {
        // compilation failed
        std::cout << ShaderLog;
        exit(0);
    }
    return ShaderProgram;
}

char* BaseShader::loadFile(const char* File, unsigned int& Filesize)
{
    std::ifstream in(utf8ToPath(File), std::ios::binary | std::ios::ate);  // opened at the end: tellg() is the size
    if (!in)
    {
        printf("Unable to open file %s", File);
        return NULL;
    }

    Filesize = (unsigned int)in.tellg();
    in.seekg(0);

    if (Filesize <= 0)
        return NULL;

    char* pBuf = new char[Filesize + 1];
    in.read(pBuf, Filesize);
    pBuf[Filesize] = 0;
    return pBuf;

}

void BaseShader::activate(const BaseCamera& Cam) const
{
    if (ShaderInPipe != this)
        glUseProgram(ShaderProgram);
    ShaderInPipe = this;
}


void BaseShader::deactivate() const
{
    glUseProgram(0);
}

GLint BaseShader::getParameterID(const char* ParamenterName) const
{
    return glGetUniformLocation(ShaderProgram, ParamenterName);
}

void BaseShader::setParameter(GLint ID, float Param) const
{
    glUniform1f(ID, Param);
}
void BaseShader::setParameter(GLint ID, int Param) const
{
    glUniform1i(ID, Param);
}
void BaseShader::setParameter(GLint ID, const Vector& Param) const
{
    glUniform3f(ID, Param.X, Param.Y, Param.Z);
}
void BaseShader::setParameter(GLint ID, const Color& Param) const
{
    glUniform3f(ID, Param.R, Param.G, Param.B);
}

void BaseShader::setParameter(GLint ID, const Engine::Matrix& Param) const
{
    glUniformMatrix4fv(ID, 1, GL_FALSE, Param.m);
}