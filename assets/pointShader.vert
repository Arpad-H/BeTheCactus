#version 400
in vec4 VertexPos;
uniform mat4 ModelViewProjMat;
uniform float PointSize;

void main()
{
    gl_Position = ModelViewProjMat * VertexPos;
    gl_PointSize = PointSize;
}