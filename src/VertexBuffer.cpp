//
// Created by Arpad on 12/4/2025.
//
#include <GL/glew.h>
#include "VertexBuffer.h"
#include <assert.h>

#define BUFFER_OFFSET(i) ((char *)NULL + (i))

//we added some modifications to the original code to support instancing
//however there are some issues with the instancing part of the code thats why we chose a different solution with SSBO's
//it almost worked however the instance data did not arrive correctly to the shader, loosing data always starting at instance 24 according to render doc
VertexBuffer::VertexBuffer() : ActiveAttributes(0), WithinBeginBlock(false), VAO(0), VBO(0), VertexCount(0), BuffersInitialized(false)
{

}

VertexBuffer::~VertexBuffer()
{
    if(BuffersInitialized)
    {
        glDeleteVertexArrays(1,&VAO);
        glDeleteBuffers(1, &VBO);
    }
}

void VertexBuffer::begin()
{
    if(BuffersInitialized)
    {
        glDeleteVertexArrays(1,&VAO);
        glDeleteBuffers(1, &VBO);
    }
    BuffersInitialized = false;
    VertexCount = 0;

    ActiveAttributes = 0;
    Vertices.clear();
    Normals.clear();
    Colors.clear();
    Texcoord0.clear();
    Texcoord1.clear();
    Texcoord2.clear();
    Texcoord3.clear();
    InstancePositions.clear();
   // InstanceRotations.clear();
    WithinBeginBlock = true;
}



void VertexBuffer::addNormal( float x, float y, float z)
{
    if(!WithinBeginBlock) { std::cout << "call addNormal only between begin and end method!\n"; return; }
    ActiveAttributes |= NORMAL;
    Normals.push_back( Vector(x,y,z));
}

void VertexBuffer::addNormal( const Vector& v)
{
    if(!WithinBeginBlock) { std::cout << "call addNormal only between begin and end method!\n"; return; }
    ActiveAttributes |= NORMAL;
    Normals.push_back( v);
}
void VertexBuffer::addInstancePosition(const Vector& Position) {
    ActiveAttributes |= INSTANCEPOS;
    InstancePositions.push_back(Position);
}

/*void VertexBuffer::addInstanceRotation(const Matrix& Rotation) {
    ActiveAttributes |= INSTANCEROT;
    InstanceRotations.push_back(Rotation);
}*/
void VertexBuffer::addColor( const Color& c)
{
    if(!WithinBeginBlock) { std::cout << "call addColor only between begin and end method!\n"; return; }
    ActiveAttributes |= COLOR;
    Colors.push_back( c);
}

void VertexBuffer::addTexcoord0( float s, float t, float u )
{
    if(!WithinBeginBlock) { std::cout << "call addTexcoord0 only between begin and end method!\n"; return; }
    ActiveAttributes |= TEXCOORD0;
    Texcoord0.push_back(Vector(s, t, u));
}

void VertexBuffer::addTexcoord1( float s, float t, float u )
{
    if(!WithinBeginBlock) { std::cout << "call addTexcoord1 only between begin and end method!\n"; return; }
    ActiveAttributes |= TEXCOORD1;
    Texcoord1.push_back(Vector(s, t, u));
}
void VertexBuffer::addTexcoord2( float s, float t, float u )
{
    if(!WithinBeginBlock) { std::cout << "call addTexcoord1 only between begin and end method!\n"; return; }
    ActiveAttributes |= TEXCOORD2;
    Texcoord2.push_back(Vector(s, t, u));
}
void VertexBuffer::addTexcoord3( float s, float t, float u )
{
    if(!WithinBeginBlock) { std::cout << "call addTexcoord1 only between begin and end method!\n"; return; }
    ActiveAttributes |= TEXCOORD3;
    Texcoord3.push_back(Vector(s, t, u));
}

void VertexBuffer::addVertex( float x, float y, float z)
{
    addVertex( Vector(x,y,z));
}

void VertexBuffer::addVertex(const Vector& v)
{
    if(!WithinBeginBlock) { std::cout << "call addVertex only between begin and end method!\n"; return; }

    ActiveAttributes |= VERTEX;
    Vertices.push_back(v);

    if(ActiveAttributes & NORMAL)
        while(Normals.size() < Vertices.size())
            Normals.push_back(Normals.back());
    if(ActiveAttributes & COLOR)
        while(Colors.size() < Vertices.size())
            Colors.push_back(Colors.back());
    if(ActiveAttributes & TEXCOORD0)
        while(Texcoord0.size() < Vertices.size())
            Texcoord0.push_back(Texcoord0.back());
    if(ActiveAttributes & TEXCOORD1)
        while(Texcoord1.size() < Vertices.size())
            Texcoord1.push_back(Texcoord1.back());
    if(ActiveAttributes & TEXCOORD2)
        while(Texcoord2.size() < Vertices.size())
            Texcoord2.push_back(Texcoord2.back());
    if(ActiveAttributes & TEXCOORD3)
        while(Texcoord3.size() < Vertices.size())
            Texcoord3.push_back(Texcoord3.back());
    if(ActiveAttributes & INSTANCEPOS)
        while(InstancePositions.size() < Vertices.size())
            InstancePositions.push_back(InstancePositions.back());

    // Ensure highlight exists
    if(!(ActiveAttributes & HIGHLIGHT))
    {
        ActiveAttributes |= HIGHLIGHT;
        while(Highlights.size() < Vertices.size())
            Highlights.push_back(0.0f);
    }
    else
    {
        while(Highlights.size() < Vertices.size())
            Highlights.push_back(0.0f);
    }

    VertexCount = (unsigned int)Vertices.size();
}

void VertexBuffer::addHighlight(float value)
{
    if(!WithinBeginBlock) return;
    ActiveAttributes |= HIGHLIGHT;
    Highlights.push_back(value);
}

void VertexBuffer::end()
{
    WithinBeginBlock = false;
    VertexCount = (unsigned int) Vertices.size();
    if(VertexCount == 0)
    {
        std::cout << "VertexBuffer::end(): no vertices found. call addVertex() within begin() and end() method\n";
        return;
    }

    if( ((ActiveAttributes&NORMAL) && (VertexCount != (unsigned int)Normals.size())) ||
        ((ActiveAttributes&COLOR) && (VertexCount != (unsigned int)Colors.size())) ||
       ((ActiveAttributes&TEXCOORD0) && (VertexCount != (unsigned int)Texcoord0.size())) ||
       ((ActiveAttributes&TEXCOORD1) && (VertexCount != (unsigned int)Texcoord1.size())) )
    {
        std::cout << "VertexBuffer::end(): vertex count and attribute(s) count do not match! Please ensure that #vertices=#normals, #vertices=#colors, #vertices=#texcoord\n";
        return;
    }


    GLuint ElementSize = 4 * sizeof(float) +
        ((ActiveAttributes & NORMAL) ? 4 * sizeof(float) : 0) +
        ((ActiveAttributes & COLOR) ? 4 * sizeof(float) : 0) +
        ((ActiveAttributes & TEXCOORD0) ? 3 * sizeof(float) : 0) +
        ((ActiveAttributes & TEXCOORD1) ? 3 * sizeof(float) : 0) +
        ((ActiveAttributes & TEXCOORD2) ? 3 * sizeof(float) : 0) +
        ((ActiveAttributes & TEXCOORD3) ? 3 * sizeof(float) : 0) +
        ((ActiveAttributes & INSTANCEPOS) ? 4 * sizeof(float) : 0)+
        ((ActiveAttributes & HIGHLIGHT) ? sizeof(float) : 0);
                      //  ((ActiveAttributes & INSTANCEROT) ? 16 * sizeof(float) : 0);

    GLuint BufferSize = (GLuint)Vertices.size() * ElementSize;

    char* ByteBuf = new char[BufferSize];
    assert(ByteBuf);
    float* Buffer = (float*)ByteBuf;

    --Buffer;
    for( unsigned long i = 0; i<VertexCount; ++i )
    {
        *(++Buffer) = Vertices[i].X;
        *(++Buffer) = Vertices[i].Y;
        *(++Buffer) = Vertices[i].Z;
        *(++Buffer) = 1.0f;

        if(ActiveAttributes&NORMAL)
        {
            *(++Buffer) = Normals[i].X;
            *(++Buffer) = Normals[i].Y;
            *(++Buffer) = Normals[i].Z;
            *(++Buffer) = 0.0f;
        }
        if(ActiveAttributes&COLOR)
        {
            *(++Buffer) = Colors[i].R;
            *(++Buffer) = Colors[i].G;
            *(++Buffer) = Colors[i].B;
            *(++Buffer) = 1.0f;
        }
        if(ActiveAttributes&TEXCOORD0)
        {
            *(++Buffer) = Texcoord0[i].X;
            *(++Buffer) = Texcoord0[i].Y;
            *(++Buffer) = Texcoord0[i].Z;
        }
        if(ActiveAttributes&TEXCOORD1)
        {
            *(++Buffer) = Texcoord1[i].X;
            *(++Buffer) = Texcoord1[i].Y;
            *(++Buffer) = Texcoord1[i].Z;
        }
        if(ActiveAttributes&TEXCOORD2)
        {
            *(++Buffer) = Texcoord2[i].X;
            *(++Buffer) = Texcoord2[i].Y;
            *(++Buffer) = Texcoord2[i].Z;
        }
        if(ActiveAttributes&TEXCOORD3)
        {
            *(++Buffer) = Texcoord3[i].X;
            *(++Buffer) = Texcoord3[i].Y;
            *(++Buffer) = Texcoord3[i].Z;
        }
        if (ActiveAttributes & INSTANCEPOS) {
            *(++Buffer) = InstancePositions[i].X;
            *(++Buffer) = InstancePositions[i].Y;
            *(++Buffer) = InstancePositions[i].Z;
            *(++Buffer) = 1.0f;
        }
        if(ActiveAttributes & HIGHLIGHT) { *(++Buffer)=Highlights[i]; }

      /*  if (ActiveAttributes & INSTANCEROT) {
            // Interleave matrix data
            for (int row = 0; row < 4; ++row)
                for (int col = 0; col < 4; ++col)
                    *(++Buffer) = InstanceRotations[i].m[row * 4 + col];
        }*/

    }
    assert(  ((uintptr_t)++Buffer-(uintptr_t)ByteBuf)== BufferSize );

    glGenBuffers (1, &VBO);
    glBindBuffer (GL_ARRAY_BUFFER, VBO);
    glBufferData (GL_ARRAY_BUFFER, BufferSize, ByteBuf, GL_STATIC_DRAW);

    delete [] ByteBuf;

    GLuint Offset = 0;
    GLuint Index = 0;
    glGenVertexArrays(1, &VAO);
    glBindVertexArray (VAO);
    glEnableVertexAttribArray (Index);
    glVertexAttribPointer(Index++, 4, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
    Offset += 4*sizeof(float);

    if(ActiveAttributes&NORMAL)
    {
        glEnableVertexAttribArray (Index);
        glVertexAttribPointer(Index++, 4, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += 4*sizeof(float);
    }
    if(ActiveAttributes&COLOR)
    {
        glEnableVertexAttribArray (Index);
        glVertexAttribPointer(Index++, 4, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += 4*sizeof(float);
    }
    if(ActiveAttributes&TEXCOORD0)
    {
        glEnableVertexAttribArray (Index);
        glVertexAttribPointer(Index++, 3, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += 3*sizeof(float);
    }
    if(ActiveAttributes&TEXCOORD1)
    {
        glEnableVertexAttribArray (Index);
        glVertexAttribPointer(Index++, 3, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += 3*sizeof(float);
    }
    if(ActiveAttributes&TEXCOORD2)
    {
        glEnableVertexAttribArray (Index);
        glVertexAttribPointer(Index++, 3, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += 3*sizeof(float);
    }
    if(ActiveAttributes&TEXCOORD3)
    {
        glEnableVertexAttribArray (Index);
        glVertexAttribPointer(Index++, 3, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += 3*sizeof(float);
    }
    if (ActiveAttributes & INSTANCEPOS) {
        glEnableVertexAttribArray(Index);
        glVertexAttribPointer(Index, 4, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        glVertexAttribDivisor(Index, 1);
        Index++;
        Offset += 4 * sizeof(float);
    }

   /* if (ActiveAttributes & INSTANCEROT) {
        // Configure matrix components as 4 vec 4s
        for (int col = 0; col < 4; ++col) {
            glEnableVertexAttribArray(Index);
            glVertexAttribPointer(Index, 4, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
            glVertexAttribDivisor(Index, 1);
            Offset += 4 * sizeof(float);
            Index++;
        }
    }*/
    if(ActiveAttributes & HIGHLIGHT)
    {
        glEnableVertexAttribArray(3); // NON-NEGOTIABLE
        glVertexAttribPointer(3,1,GL_FLOAT,GL_FALSE,ElementSize,BUFFER_OFFSET(Offset));
        Offset+=sizeof(float);
    }
    else
    {
        glDisableVertexAttribArray(3);
        glVertexAttrib1f(3,0.0f);
    }


    BuffersInitialized = true;

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER,0);
}

void VertexBuffer::activate()
{
    if(!BuffersInitialized)
    {
        std::cout << "VertexBuffer::activate(): The vertex buffer is not correctly initialized!\n";
        return;
    }

    //glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBindVertexArray(VAO);

}

void VertexBuffer::deactivate()
{
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER,0);
}


void VertexBuffer::highlightVertex(unsigned int idx, float value)
{
    if(idx >= Highlights.size()) return;

    Highlights[idx] = value;

    // Update VBO directly if buffers are initialized
    if(BuffersInitialized)
    {
        glBindBuffer(GL_ARRAY_BUFFER, VBO);

        // Compute byte offset to the highlight attribute in the interleaved buffer
        GLuint ElementSize = 4*sizeof(float) +
            ((ActiveAttributes & NORMAL) ? 4*sizeof(float) : 0) +
            ((ActiveAttributes & COLOR) ? 4*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD0) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD1) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD2) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD3) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & INSTANCEPOS) ? 4*sizeof(float) : 0) +
            ((ActiveAttributes & HIGHLIGHT) ? sizeof(float) : 0);

        GLuint offset = 0;
        offset += 4*sizeof(float); // vertex
        if(ActiveAttributes & NORMAL) offset += 4*sizeof(float);
        if(ActiveAttributes & COLOR) offset += 4*sizeof(float);
        if(ActiveAttributes & TEXCOORD0) offset += 3*sizeof(float);
        if(ActiveAttributes & TEXCOORD1) offset += 3*sizeof(float);
        if(ActiveAttributes & TEXCOORD2) offset += 3*sizeof(float);
        if(ActiveAttributes & TEXCOORD3) offset += 3*sizeof(float);
        if(ActiveAttributes & INSTANCEPOS) offset += 4*sizeof(float);

        // offset + idx * ElementSize points to highlight float
        glBufferSubData(GL_ARRAY_BUFFER, idx * ElementSize + offset, sizeof(float), &Highlights[idx]);

        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }
}

void VertexBuffer::clearHighlights()
{
    std::fill(Highlights.begin(), Highlights.end(), 0.0f);

    if(BuffersInitialized)
    {
        glBindBuffer(GL_ARRAY_BUFFER, VBO);

        GLuint ElementSize = 4*sizeof(float) +
            ((ActiveAttributes & NORMAL) ? 4*sizeof(float) : 0) +
            ((ActiveAttributes & COLOR) ? 4*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD0) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD1) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD2) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & TEXCOORD3) ? 3*sizeof(float) : 0) +
            ((ActiveAttributes & INSTANCEPOS) ? 4*sizeof(float) : 0) +
            ((ActiveAttributes & HIGHLIGHT) ? sizeof(float) : 0);

        // Update all highlights
        for(unsigned int i=0;i<Highlights.size();i++)
        {
            GLuint offset = 0;
            offset += 4*sizeof(float);
            if(ActiveAttributes & NORMAL) offset += 4*sizeof(float);
            if(ActiveAttributes & COLOR) offset += 4*sizeof(float);
            if(ActiveAttributes & TEXCOORD0) offset += 3*sizeof(float);
            if(ActiveAttributes & TEXCOORD1) offset += 3*sizeof(float);
            if(ActiveAttributes & TEXCOORD2) offset += 3*sizeof(float);
            if(ActiveAttributes & TEXCOORD3) offset += 3*sizeof(float);
            if(ActiveAttributes & INSTANCEPOS) offset += 4*sizeof(float);

            glBufferSubData(GL_ARRAY_BUFFER, i*ElementSize + offset, sizeof(float), &Highlights[i]);
        }

        glBindBuffer(GL_ARRAY_BUFFER,0);
    }
}