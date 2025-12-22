//
// Created by quint on 12/17/2025.
//

#ifndef ARAP_VISUALIZER_CONSTANTSHADER_H
#define ARAP_VISUALIZER_CONSTANTSHADER_H
#include "BaseShader.h"


class ConstantShader : public BaseShader
{
public:
    ConstantShader();
    void color( const Color& c);
    const Color& color() const { return Col; }
    virtual void activate(const BaseCamera& Cam) const;
private:
    Color Col;
    GLuint ShaderProgram;
    GLint ColorLoc;
    GLint ModelViewProjLoc;

};

#endif //ARAP_VISUALIZER_CONSTANTSHADER_H