// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.

#ifndef ARAP_VISUALIZER_VERTEXBUFFER_H
#define ARAP_VISUALIZER_VERTEXBUFFER_H

#ifdef WIN32
#include <GL/glew.h>
#include <GLFW/glfw3.h>
#else
#define GLFW_INCLUDE_GLCOREARB
#define GLFW_INCLUDE_GLEXT
#include <GLFW/glfw3.h>
#endif
#include <iostream>
#include <vector>
#include <stdio.h>
#include "Vector.h"
#include "Color.h"
#include "Matrix.h"

class VertexBuffer
{
public:
    struct Texcoord
    {
        Texcoord() {}
        Texcoord(float _s, float _t, float _u=0) : s(_s), t(_t), u(_u) {}
        float s;
        float t;
        float u;
    };

    VertexBuffer();
    ~VertexBuffer();

    void begin();
    void addNormal( float x, float y, float z);
    void addNormal( const Vector& v);
    void addInstancePosition(const Vector& Position);
    void addInstanceRotation(const Engine::Matrix& Rotation);
    void addColor( const Color& c);
    void addTexcoord0( float s, float t, float u=0.0f );
    void addTexcoord1( float s, float t, float u=0.0f );
    void addTexcoord2( float s, float t, float u=0.0f );
    void addTexcoord3( float s, float t, float u=0.0f );
    void addVertex( float x, float y, float z);
    void addVertex( const Vector& v);
    void addHighlight(float value = 1.0f);
    void end();

    // Rewrites the positions (and the normals, if given and the buffer has them) of a buffer built
    // with begin()/end() in place: one glBufferSubData, no new VBO/VAO. Sizes must equal vertexCount().
    bool updatePositions(const std::vector<Vector>& positions, const std::vector<Vector>* normals);

    void activate();
    void deactivate();

    unsigned int vertexCount() { return VertexCount; }

    const std::vector<Vector>& vertices() { return Vertices; }
    const std::vector<Vector>& normals() { return Normals; }
    const std::vector<Color>& colors() { return Colors; }
    const std::vector<Vector>& texcoord0() { return Texcoord0; }
    const std::vector<Vector>& texcoord1() { return Texcoord1; }
    const std::vector<Vector>& texcoord2() { return Texcoord2; }
    const std::vector<Vector>& texcoord3() { return Texcoord3; }
    const std::vector<Vector>& instancePositions() { return InstancePositions; }
  //  const std::vector<Matrix>& instanceRotations() { return InstanceRotations; }

private:


    enum ATTRIBUTES
    {
        VERTEX  = 1<<0,
        NORMAL  = 1<<1,
        COLOR   = 1<<2,
        TEXCOORD0 = 1<<3,
        TEXCOORD1 = 1<<4,
        TEXCOORD2 = 1<<5,
        TEXCOORD3 = 1<<6,
        INSTANCEPOS = 1<<7,
        HIGHLIGHT = 1<<8,
      //  INSTANCEROT = 1<<8,
    };
    std::vector<Vector> Vertices;
    std::vector<Vector> Normals;
    std::vector<Color> Colors;
    std::vector<Vector> Texcoord0;
    std::vector<Vector> Texcoord1;
    std::vector<Vector> Texcoord2;
    std::vector<Vector> Texcoord3;
    std::vector<Vector> InstancePositions;
    std::vector<float> Highlights;
 //   std::vector<Matrix> InstanceRotations;
    std::vector<float> Data;          // interleaved copy of the GPU buffer
    unsigned int FloatsPerVertex = 0;
    int NormalOffset = -1;            // offset of the normal within a vertex (floats), -1 if none
    unsigned int ActiveAttributes;
    bool WithinBeginBlock;
    GLuint VBO;
    GLuint VAO;
    bool BuffersInitialized;
    unsigned int VertexCount;


};


#endif //ARAP_VISUALIZER_VERTEXBUFFER_H