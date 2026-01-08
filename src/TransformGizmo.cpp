//
// Created by Arpad on 1/8/2026.
//

#include "TransformGizmo.h"

#include "Camera.h"
#include "Color.h"

TransformGizmo::TransformGizmo()
    : pShader(new ConstantShader()), position(0, 0, 0) {
}

void TransformGizmo::setPosition(const Vector &pos) {
    position = pos;
}

void TransformGizmo::update(const Camera &cam) {
    // later: handle interaction here
}

void TransformGizmo::draw(const Camera &cam) {

    float scale = computeWorldScaleForScreenSize(position, cam, screenSize);
    float thickness = screenSize * 0.06f;
    pShader->activate(cam);
    pShader->color(Color(1.0f, 0, 0));
    drawLine(position, position + Vector(scale, 0, 0),cam, thickness);
    pShader->activate(cam);
    pShader->color(Color(0, 1.0f, 0));
    drawLine(position, position + Vector(0, scale, 0),cam, thickness);
    pShader->activate(cam);
    pShader->color(Color(0, 0, 1.0f));
    drawLine(position, position + Vector(0, 0, scale),cam, thickness);
}

//TODO currently infinite axis length. should be capped to a certain length
bool TransformGizmo::isHoveringAxis(const Camera & cam, double mx, double my)  {
    Ray ray = cam.screenPosToRay(mx, my);

    float scale = computeWorldScaleForScreenSize(
        position, cam, screenSize);

    float pickRadius = computeWorldScaleForScreenSize(
        position, cam, 6.0f); // ~6px tolerance

    struct Test
    {
        Axis axis;
        Vector dir;
    };

    Test axes[] = {
        { Axis::X, Vector(1,0,0) },
        { Axis::Y, Vector(0,1,0) },
        { Axis::Z, Vector(0,0,1) }
    };

    hoveredAxis = Axis::None;
    float best = pickRadius;

    for (auto& a : axes)
    {
        float d = distanceRayToLine(
            ray,
            position,
            a.dir * scale);

        if (d < best)
        {
            best = d;
            hoveredAxis = a.axis;
        }
    }

    return hoveredAxis != Axis::None;
}

void TransformGizmo::beginDrag(const Camera & cam, double mx, double my) {
    activeAxis = hoveredAxis;
    isDragging = true;

    dragStartWorld = intersectDragPlane(cam, mx, my);
    gizmoStartPos  = position;
}

void TransformGizmo::updateDrag(const Camera & cam, double mx, double my) {
    if (!isDragging || activeAxis == Axis::None)
        return;

    Vector current = intersectDragPlane(cam, mx, my);
    Vector delta   = current - dragStartWorld;

    Vector axisDir =
        (activeAxis == Axis::X) ? Vector(1,0,0) :
        (activeAxis == Axis::Y) ? Vector(0,1,0) :
                                  Vector(0,0,1);

    float movement = delta.dot(axisDir);
    position = gizmoStartPos + axisDir * movement;
}

static bool intersectRayPlane(
    const Ray &ray,
    const Vector &planePoint,
    const Vector &planeNormal,
    Vector &outPos) {
    float denom = planeNormal.dot(ray.direction);
    if (fabs(denom) < 1e-6f)
        return false;

    float t = planeNormal.dot(planePoint - ray.origin) / denom;
    if (t < 0.0f)
        return false;

    outPos = ray.origin + ray.direction * t;
    return true;
}

void TransformGizmo::endDrag() {
    isDragging  = false;
    activeAxis  = Axis::None;
}

Vector TransformGizmo::intersectDragPlane(
    const Camera& cam, double mx, double my) const
{
    Ray ray = cam.screenPosToRay(mx, my);

    Vector axisDir =
        (activeAxis == Axis::X) ? Vector(1,0,0) :
        (activeAxis == Axis::Y) ? Vector(0,1,0) :
                                  Vector(0,0,1);

    Vector planeNormal =
        axisDir.cross(cam.target()).cross(axisDir).normalize();

    Vector outPos;
    if (intersectRayPlane(
        ray,
        position,
        planeNormal,
        outPos)) return outPos;
    return Vector(0,0,0);

}

void TransformGizmo::drawLine(const Vector &a, const Vector &b,const Camera &cam, const float thickness) {
    Vector dir = (b - a).normalize();
    Vector camDir = cam.getDirection().normalize();
    Vector right = dir.cross(camDir).normalize();

    float worldThickness =
        computeWorldScaleForScreenSize(a, cam, thickness);

    Vector offset = right * (worldThickness * 0.5f);

    Vector v0 = a + offset;
    Vector v1 = a - offset;
    Vector v2 = b - offset;
    Vector v3 = b + offset;

    glDisable(GL_DEPTH_TEST);
    glBegin(GL_TRIANGLES);
    glVertex3f(v0.X, v0.Y, v0.Z);
    glVertex3f(v1.X, v1.Y, v1.Z);
    glVertex3f(v2.X, v2.Y, v2.Z);

    glVertex3f(v2.X, v2.Y, v2.Z);
    glVertex3f(v3.X, v3.Y, v3.Z);
    glVertex3f(v0.X, v0.Y, v0.Z);
    glEnd();
    glEnable(GL_DEPTH_TEST);
}

float TransformGizmo::computeWorldScaleForScreenSize(
    Vector worldPos,
    const Camera &cam,
    float desiredPixels) const {
    // Project gizmo origin
    Vector screenPos = cam.worldToScreen(worldPos, cam);

    // Offset 1 world unit in X
    Vector screenPosOffset = cam.worldToScreen(
        worldPos + Vector(1, 0, 0),
        cam
    );

    float pixelsPerWorldUnit =
            (screenPosOffset - screenPos).length();

    if (pixelsPerWorldUnit < 0.0001f)
        return 1.0f;

    return desiredPixels / pixelsPerWorldUnit;
}

float TransformGizmo::distanceRayToLine(
    const Ray& ray,
    const Vector& lineOrigin,
    const Vector& lineDir)
{
    Vector w0 = ray.origin - lineOrigin;

    float a = ray.direction.dot(ray.direction);
    float b = ray.direction.dot(lineDir);
    float c = lineDir.dot(lineDir);
    float d = ray.direction.dot(w0);
    float e = lineDir.dot(w0);

    float denom = a * c - b * b;
    if (fabs(denom) < 1e-6f)
        return FLT_MAX;

    float sc = (b * e - c * d) / denom;
    float tc = (a * e - b * d) / denom;

    Vector pRay  = ray.origin + ray.direction * sc;
    Vector pLine = lineOrigin + lineDir * tc;

    return (pRay - pLine).length();
}
//
// Axis TransformGizmo::pickAxis(const Ray& ray, float scale,const Camera &cam)
// {
//     const float pickRadius =
//         computeWorldScaleForScreenSize(position, cam, 6.0f);
//
//     struct AxisTest
//     {
//         Axis axis;
//         Vector dir;
//     };
//
//     AxisTest axes[] = {
//         { Axis::X, Vector(1,0,0) },
//         { Axis::Y, Vector(0,1,0) },
//         { Axis::Z, Vector(0,0,1) }
//     };
//
//     Axis best = Axis::None;
//     float bestDist = pickRadius;
//
//     for (auto& a : axes)
//     {
//         float d = distanceRayToLine(
//             ray,
//             position,
//             a.dir * scale);
//
//         if (d < bestDist)
//         {
//             bestDist = d;
//             best = a.axis;
//         }
//     }
//     std::cout << "Picked axis: " << static_cast<int>(best) << std::endl;
//     return best;
// }

