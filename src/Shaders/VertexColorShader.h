//
// Created by quint on 1/8/2026.
//

#ifndef ARAP_VISUALIZER_VERTECCOLORSHADER_H
#define ARAP_VISUALIZER_VERTECCOLORSHADER_H
#include "BaseShader.h"


class VertexColorShader : public BaseShader {
public:
    VertexColorShader();
    virtual void activate(const BaseCamera& Cam) const;
private:
    GLuint ShaderProgram;
    GLint ColorLoc;
    GLint ModelViewProjLoc;
};


#endif //ARAP_VISUALIZER_VERTECCOLORSHADER_H