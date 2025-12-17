//
// Created by quint on 12/17/2025.
//

#ifndef ARAP_VISUALIZER_POINTSHADER_H
#define ARAP_VISUALIZER_POINTSHADER_H
#include "BaseShader.h"


class PointShader: public BaseShader
{
public:
    PointShader();
    void color( const Color& c);
    void pointSize( float size ) { PointSize = size; }
    const Color& color() const { return Col; }
    virtual void activate(const BaseCamera& Cam) const;
private:
    Color Col;
    float PointSize;
    GLuint PointLoc;
    GLuint ShaderProgram;
    GLint ColorLoc;
    GLint ModelViewProjLoc;

};


#endif //ARAP_VISUALIZER_POINTSHADER_H