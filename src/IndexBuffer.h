//
// Created by Arpad on 12/4/2025.
//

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

    const std::vector<unsigned int>& getIndices() const { return Indices; }

private:

    std::vector<unsigned int> Indices;

    GLuint IBO;
    bool BufferInitialized;
    bool WithinBeginAndEnd;

    GLenum IndexFormat;
    unsigned int IndexCount;

};


#endif //ARAP_VISUALIZER_INDEXBUFFER_H