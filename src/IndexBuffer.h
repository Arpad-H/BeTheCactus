// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.

#ifndef ARAP_VISUALIZER_INDEXBUFFER_H
#define ARAP_VISUALIZER_INDEXBUFFER_H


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

class IndexBuffer
{
public:
    IndexBuffer();
    ~IndexBuffer();

    void begin();
    void addIndex( unsigned int Index);
    void end();

    void activate();
    void deactivate();

    GLenum indexFormat() { return IndexFormat; }
    const std::vector<unsigned int>& getIndices() const { return Indices; }
    unsigned int getIndexCount() const { return IndexCount; }

private:

    std::vector<unsigned int> Indices;

    GLuint IBO;
    bool BufferInitialized;
    bool WithinBeginAndEnd;

    GLenum IndexFormat;
    unsigned int IndexCount;

};


#endif //ARAP_VISUALIZER_INDEXBUFFER_H