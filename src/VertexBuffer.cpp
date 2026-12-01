// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#include <GL/glew.h>
#include "VertexBuffer.h"
#include <assert.h>

#define BUFFER_OFFSET(i) ((char *)NULL + (i))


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


    // Interleaved layout per vertex: position (4 floats), then the optional attributes in this order.
    FloatsPerVertex = 4 +
        ((ActiveAttributes & NORMAL) ? 4 : 0) +
        ((ActiveAttributes & COLOR) ? 4 : 0) +
        ((ActiveAttributes & TEXCOORD0) ? 3 : 0) +
        ((ActiveAttributes & TEXCOORD1) ? 3 : 0) +
        ((ActiveAttributes & TEXCOORD2) ? 3 : 0) +
        ((ActiveAttributes & TEXCOORD3) ? 3 : 0) +
        ((ActiveAttributes & INSTANCEPOS) ? 4 : 0) +
        ((ActiveAttributes & HIGHLIGHT) ? 1 : 0);
    NormalOffset = (ActiveAttributes & NORMAL) ? 4 : -1;
    const GLuint ElementSize = FloatsPerVertex * sizeof(float);

    // Keep a CPU copy of the interleaved data so positions/normals can be rewritten in place later.
    Data.assign(static_cast<size_t>(VertexCount) * FloatsPerVertex, 0.0f);
    for (unsigned int i = 0; i < VertexCount; ++i)
    {
        float* out = &Data[static_cast<size_t>(i) * FloatsPerVertex];
        int k = 0;
        out[k++] = Vertices[i].X; out[k++] = Vertices[i].Y; out[k++] = Vertices[i].Z; out[k++] = 1.0f;
        if (ActiveAttributes & NORMAL)      { out[k++] = Normals[i].X; out[k++] = Normals[i].Y; out[k++] = Normals[i].Z; out[k++] = 0.0f; }
        if (ActiveAttributes & COLOR)       { out[k++] = Colors[i].R; out[k++] = Colors[i].G; out[k++] = Colors[i].B; out[k++] = 1.0f; }
        if (ActiveAttributes & TEXCOORD0)   { out[k++] = Texcoord0[i].X; out[k++] = Texcoord0[i].Y; out[k++] = Texcoord0[i].Z; }
        if (ActiveAttributes & TEXCOORD1)   { out[k++] = Texcoord1[i].X; out[k++] = Texcoord1[i].Y; out[k++] = Texcoord1[i].Z; }
        if (ActiveAttributes & TEXCOORD2)   { out[k++] = Texcoord2[i].X; out[k++] = Texcoord2[i].Y; out[k++] = Texcoord2[i].Z; }
        if (ActiveAttributes & TEXCOORD3)   { out[k++] = Texcoord3[i].X; out[k++] = Texcoord3[i].Y; out[k++] = Texcoord3[i].Z; }
        if (ActiveAttributes & INSTANCEPOS) { out[k++] = InstancePositions[i].X; out[k++] = InstancePositions[i].Y; out[k++] = InstancePositions[i].Z; out[k++] = 1.0f; }
        if (ActiveAttributes & HIGHLIGHT)   { out[k++] = Highlights[i]; }
        assert(k == static_cast<int>(FloatsPerVertex));
    }

    glGenBuffers (1, &VBO);
    glBindBuffer (GL_ARRAY_BUFFER, VBO);
    glBufferData (GL_ARRAY_BUFFER, Data.size() * sizeof(float), Data.data(), GL_DYNAMIC_DRAW);

    // Every attribute has a fixed shader location, independent of which other attributes exist
    // (PhongShader: 0 position, 1 normal, 2 texcoord, 3 highlight).
    enum : GLuint { LocPosition = 0, LocNormal = 1, LocTexcoord0 = 2, LocHighlight = 3, LocColor = 4,
                    LocTexcoord1 = 5, LocTexcoord2 = 6, LocTexcoord3 = 7, LocInstancePos = 8 };
    GLuint Offset = 0;
    auto attribute = [&](GLuint location, GLint components) {
        glEnableVertexAttribArray(location);
        glVertexAttribPointer(location, components, GL_FLOAT, GL_FALSE, ElementSize, BUFFER_OFFSET(Offset));
        Offset += components * sizeof(float);
    };
    glGenVertexArrays(1, &VAO);
    glBindVertexArray (VAO);
    attribute(LocPosition, 4);
    if (ActiveAttributes & NORMAL)    attribute(LocNormal, 4);
    if (ActiveAttributes & COLOR)     attribute(LocColor, 4);
    if (ActiveAttributes & TEXCOORD0) attribute(LocTexcoord0, 3);
    if (ActiveAttributes & TEXCOORD1) attribute(LocTexcoord1, 3);
    if (ActiveAttributes & TEXCOORD2) attribute(LocTexcoord2, 3);
    if (ActiveAttributes & TEXCOORD3) attribute(LocTexcoord3, 3);
    if (ActiveAttributes & INSTANCEPOS) {
        attribute(LocInstancePos, 4);
        glVertexAttribDivisor(LocInstancePos, 1);
    }
    if (ActiveAttributes & HIGHLIGHT) {
        attribute(LocHighlight, 1);
    } else {
        glDisableVertexAttribArray(LocHighlight);
        glVertexAttrib1f(LocHighlight, 0.0f);
    }

    BuffersInitialized = true;

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER,0);
}

bool VertexBuffer::updatePositions(const std::vector<Vector>& positions, const std::vector<Vector>* normals)
{
    if (!BuffersInitialized || positions.size() != VertexCount)
        return false;
    const bool writeNormals = normals && NormalOffset >= 0 && normals->size() == VertexCount;
    for (unsigned int i = 0; i < VertexCount; ++i)
    {
        float* v = &Data[static_cast<size_t>(i) * FloatsPerVertex];
        v[0] = positions[i].X; v[1] = positions[i].Y; v[2] = positions[i].Z;
        if (writeNormals)
        {
            float* n = v + NormalOffset;
            n[0] = (*normals)[i].X; n[1] = (*normals)[i].Y; n[2] = (*normals)[i].Z;
        }
    }
    Vertices = positions;
    if (writeNormals) Normals = *normals;

    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferSubData(GL_ARRAY_BUFFER, 0, Data.size() * sizeof(float), Data.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    return true;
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


