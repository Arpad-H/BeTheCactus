#version 400
uniform vec3 Color;
out vec4 FragColor;
void main()
{
    // Vector from center of point to current fragment
        vec2 circCoord = gl_PointCoord - vec2(0.5);

        // Check distance squared (x^2 + y^2)
        float distSq = dot(circCoord, circCoord);

        if (distSq > 0.25) {
            discard;
        }

        FragColor = vec4(Color, 1.0);
}