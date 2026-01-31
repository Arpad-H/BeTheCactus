// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#ifndef ARAP_VISUALIZER_BASEMODEL_H
#define ARAP_VISUALIZER_BASEMODEL_H

#include <stdio.h>
#include "Camera.h"
#include "Matrix.h"
#include "Shaders/BaseShader.h"

class BaseModel
{
public:
    BaseModel();
    virtual ~BaseModel();
    virtual void draw(const BaseCamera& Cam,GLenum mode = GL_TRIANGLES);
    virtual void update(float dt) {}
    const Engine::Matrix& transform() const { return Transform; }
    void transform( const Engine::Matrix& m) { Transform = m; }
    virtual void shader( BaseShader* shader, bool deleteOnDestruction=false );
    virtual BaseShader* shader() const { return pShader; }
    virtual bool pickVertex(const Ray& ray, float maxDistance, int& outVertexIndex, Vector& outWorldPos)
    {
        std::cout << "pickVertex called on BaseModel object" << std::endl;
        return false; 
    }
protected:
    Engine::Matrix Transform;
    BaseShader* pShader;
    bool DeleteShader;

};


#endif //ARAP_VISUALIZER_BASEMODEL_H