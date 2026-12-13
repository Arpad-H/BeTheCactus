#include <GL/glew.h>

#include "GameShader.h"

namespace {

const char* const kVertexCode = R"(#version 400
layout(location = 0) in vec3 VertexPos;
layout(location = 1) in vec3 VertexNormal;
uniform mat4 ModelMat;
uniform mat4 ViewProj;
uniform float ShiftZ;
out vec3 Position;
out vec3 Normal;
void main()
{
    Position = (ModelMat * vec4(VertexPos, 1.0)).xyz + vec3(0.0, 0.0, ShiftZ);
    Normal = (ModelMat * vec4(VertexNormal, 0.0)).xyz;
    gl_Position = ViewProj * vec4(Position, 1.0);
}
)";

const char* const kFragmentCode = R"(#version 400
const int FLOOR = 0, FACE = 1, RIM = 2, TARGET_FILL = 3, TARGET_LINE = 4, CHARACTER = 5;
uniform int Part;
uniform vec3 EyePos;
uniform vec3 BaseColor;
uniform float Alpha;
uniform sampler2D HoleDepth;
uniform vec4 Area;           // lower left corner, width and height of the texture in the x-y plane
uniform float Margin;
uniform vec3 MisfitColor;
uniform float Misfit;
uniform float Unit;
uniform vec3 Middle;
uniform float LaneHalfWidth;
uniform vec2 Shadow;
uniform vec3 Background;
uniform vec2 Fade;
in vec3 Position;
in vec3 Normal;
out vec4 FragColor;

// 1 on a line of the given half width around v = 0, antialiased
float line(float v, float halfWidth)
{
    float pixel = max(fwidth(v), 1e-6);
    return clamp((halfWidth - abs(v)) / pixel + 0.5, 0.0, 1.0) * min(1.0, 2.0 * halfWidth / pixel);
}

// 1 on the lines of a grid with spacing 1
float grid(vec2 p, float halfWidth)
{
    vec2 d = abs(fract(p - 0.5) - 0.5);
    vec2 pixel = max(fwidth(p), 1e-6);
    vec2 on = clamp((halfWidth - d) / pixel + 0.5, 0.0, 1.0) * min(vec2(1.0), 2.0 * halfWidth / pixel);
    return max(on.x, on.y);
}

void main()
{
    vec3 color = BaseColor;
    float alpha = Alpha;
    float depth = 0.0, inWall = 1.0;
    if (Part != FLOOR && Part != RIM) depth = texture(HoleDepth, (Position.xy - Area.xy) / Area.zw).r;
    if (Part == FACE || Part == TARGET_FILL) inWall = clamp(0.5 - depth / max(fwidth(depth), 1e-6), 0.0, 1.0);

    if (Part == FLOOR) {
        vec2 q = (Position.xz - Middle.xz) / Unit;
        float lane = LaneHalfWidth / Unit;
        float onLane = clamp((lane - abs(q.x)) / max(fwidth(q.x), 1e-6) + 0.5, 0.0, 1.0);
        color = mix(BaseColor * 0.6, BaseColor, onLane);
        color = mix(color, BaseColor * 1.7, 0.6 * grid(q * 2.0, 0.008));
        color = mix(color, vec3(0.75, 0.82, 1.0), 0.6 * line(abs(q.x) - lane, 0.006));
        color = mix(color, vec3(0.75, 0.82, 1.0), 0.5 * onLane * line(q.y, 0.008));  // here the walls are scored
        vec2 s = (Position.xz - Middle.xz) / Shadow;
        color *= 1.0 - 0.6 * exp(-1.2 * dot(s, s));
    } else if (Part == FACE) {
        vec2 p = (Position.xy - vec2(Middle.x, Area.y)) / Unit;  // in character heights, from the middle of the wall's foot
        color *= 0.82 + 0.22 * clamp(p.y, 0.0, 1.3);
        color *= 1.0 - 0.14 * grid(p * 4.0, 0.014);                           // panels
        color = mix(color, vec3(1.0), 0.8 * smoothstep(-0.020, -0.014, depth / Unit));  // a bright edge around the hole
        alpha *= inWall;
    } else if (Part == RIM) {
        vec3 N = normalize(Normal);
        color *= 0.40 + 0.35 * max(N.y, 0.0) + 0.12 * abs(N.x);
    } else if (Part == TARGET_FILL) {
        alpha *= (1.0 - inWall) * (0.45 + 0.55 * smoothstep(0.0, 1.0, depth / Margin));
    } else if (Part == TARGET_LINE) {
        alpha *= line(depth, 1.5 * fwidth(depth));
    } else {
        vec3 N = normalize(Normal);
        vec3 V = normalize(EyePos - Position);
        vec3 L = normalize(vec3(-0.45, 0.80, 0.75));
        float diffuse = max(dot(N, L), 0.0);
        float light = 0.34 + 0.20 * (0.5 + 0.5 * N.y) + 0.58 * diffuse;
        // a part outside the hole: red, with a soft edge one hundredth of the character's height wide
        float outside = Misfit * (1.0 - smoothstep(-0.01, 0.0, depth / Unit));
        color = mix(BaseColor, MisfitColor, outside) * light;
        color += 0.10 * pow(max(dot(N, normalize(L + V)), 0.0), 32.0);
        color += 0.10 * pow(1.0 - max(dot(N, V), 0.0), 3.0);  // lifts the outline off the background
    }
    if (alpha <= 0.002) discard;
    if (Part == FLOOR || Part == FACE || Part == RIM)
        color = mix(color, Background, smoothstep(Fade.x, Fade.y, distance(EyePos, Position)));
    FragColor = vec4(color, alpha);
}
)";

}  // namespace

GameShader::GameShader() {
    createShaderProgram(kVertexCode, kFragmentCode);
    m_At.model = getParameterID("ModelMat");
    m_At.viewProj = getParameterID("ViewProj");
    m_At.shiftZ = getParameterID("ShiftZ");
    m_At.part = getParameterID("Part");
    m_At.eye = getParameterID("EyePos");
    m_At.color = getParameterID("BaseColor");
    m_At.alpha = getParameterID("Alpha");
    m_At.holeDepth = getParameterID("HoleDepth");
    m_At.area = getParameterID("Area");
    m_At.margin = getParameterID("Margin");
    m_At.misfitColor = getParameterID("MisfitColor");
    m_At.misfit = getParameterID("Misfit");
    m_At.unit = getParameterID("Unit");
    m_At.middle = getParameterID("Middle");
    m_At.laneHalfWidth = getParameterID("LaneHalfWidth");
    m_At.shadow = getParameterID("Shadow");
    m_At.background = getParameterID("Background");
    m_At.fade = getParameterID("Fade");
}

GameShader::~GameShader() {
    if (ShaderInPipe == this) ShaderInPipe = nullptr;  // another shader may get this address
    glDeleteProgram(ShaderProgram);
}

void GameShader::activate(const BaseCamera& camera) const {
    BaseShader::activate(camera);
    const Settings& s = settings;
    setParameter(m_At.model, modelTransform());
    setParameter(m_At.viewProj, camera.getProjectionMatrix() * camera.getViewMatrix());
    setParameter(m_At.shiftZ, s.shiftZ);
    setParameter(m_At.part, static_cast<int>(s.part));
    setParameter(m_At.eye, camera.position());
    setParameter(m_At.color, s.color);
    setParameter(m_At.alpha, s.alpha);
    setParameter(m_At.holeDepth, 0);
    glUniform4f(m_At.area, s.areaX, s.areaY, s.areaWidth, s.areaHeight);
    setParameter(m_At.margin, s.margin);
    setParameter(m_At.misfitColor, s.misfitColor);
    setParameter(m_At.misfit, s.misfit);
    setParameter(m_At.unit, s.unit);
    setParameter(m_At.middle, s.middle);
    setParameter(m_At.laneHalfWidth, s.laneHalfWidth);
    glUniform2f(m_At.shadow, s.shadowX, s.shadowZ);
    setParameter(m_At.background, s.background);
    glUniform2f(m_At.fade, s.fadeStart, s.fadeEnd);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, s.holeDepth);
}
