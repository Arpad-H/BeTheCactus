//
// Created by quint on 12/9/2025.
//

#ifndef ARAP_VISUALIZER_LINEPLANEMODEL_H
#define ARAP_VISUALIZER_LINEPLANEMODEL_H


#include <stdio.h>
#include "BaseModel.h"
#include "VertexBuffer.h"

class LinePlaneModel : public BaseModel
{
public:
    LinePlaneModel( float DimX, float DimZ, int NumSegX, int NumSegZ );
    virtual ~LinePlaneModel() {}
    virtual void draw(const BaseCamera& Cam);
protected:
    VertexBuffer VB;
};

#endif //ARAP_VISUALIZER_LINEPLANEMODEL_H