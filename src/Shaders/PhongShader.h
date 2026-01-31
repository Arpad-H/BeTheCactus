// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#ifndef ARAP_VISUALIZER_PHONGSHADER_H
#define ARAP_VISUALIZER_PHONGSHADER_H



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
#include "../Camera.h"
#include "BaseShader.h"
#include "../Texture.h"

class PhongShader : public BaseShader
{
public:
    PhongShader(bool LoadStaticShaderCode = true);
    // setter
    void diffuseColor(const Color& c);
    void ambientColor(const Color& c);
    void specularColor(const Color& c);
    void specularExp(float exp);
    void diffuseTexture(const Texture* pTex);
    void lightPos(const Vector& pos);
    void lightColor(const Color& c);
    void highlightColor(const Color& c);
    void highlightStrength(float s);
    //getter
    const Color& diffuseColor() const { return DiffuseColor; }
    const Color& ambientColor() const { return AmbientColor; }
    const Color& specularColor() const { return SpecularColor; }
    float specularExp() const { return SpecularExp; }
    const Texture* diffuseTexture() const { return DiffuseTexture; }
    const Vector& lightPos() const { return LightPos; }
    const Color& lightColor() const { return LightColor; }

    virtual void activate(const BaseCamera& Cam) const;
protected:
    void assignLocations();
private:
    Color DiffuseColor;
    Color SpecularColor;
    Color AmbientColor;
    float SpecularExp;
    Vector LightPos;
    Color LightColor;
    const Texture* DiffuseTexture;

    Color HighlightColor;
    float HighlightStrength;
    GLint HighlightColorLoc;
    GLint HighlightStrengthLoc;

    GLint DiffuseColorLoc;
    GLint SpecularColorLoc;
    GLint AmbientColorLoc;
    GLint SpecularExpLoc;
    GLint LightPosLoc;
    GLint LightColorLoc;
    GLint ModelMatLoc;
    GLint ModelViewProjLoc;
    GLint EyePosLoc;
    GLint DiffuseTexLoc;

    mutable unsigned int UpdateState;

    enum UPDATESTATES
    {
        DIFF_COLOR_CHANGED = 1 << 0,
        AMB_COLOR_CHANGED = 1 << 1,
        SPEC_COLOR_CHANGED = 1 << 2,
        SPEC_EXP_CHANGED = 1 << 3,
        LIGHT_POS_CHANGED = 1 << 4,
        LIGHT_COLOR_CHANGED = 1 << 5,
        DIFF_TEX_CHANGED = 1 << 6
    };

};


#endif //ARAP_VISUALIZER_PHONGSHADER_H