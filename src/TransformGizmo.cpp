//
// Created by Arpad on 1/8/2026.
//
#include <GL/glew.h>
#include "TransformGizmo.h"
#include <algorithm>
#include <cfloat>
#include "Camera.h"
#include "Color.h"

TransformGizmo::TransformGizmo()
    : pShader(std::make_unique<ConstantShader>()), position(0, 0, 0) {
}

void TransformGizmo::setPosition(const Vector &pos) {
    position = pos;
}

void TransformGizmo::draw(const Camera &cam) {
    float scale = computeWorldScaleForScreenSize(position, cam, screenSize);
    float thickness = screenSize * 0.06f;
    pShader->activate(cam);
    pShader->color(Color(1.0f, 0, 0));
    drawLine(position, position + Vector(scale, 0, 0), cam, thickness);
    pShader->activate(cam);
    pShader->color(Color(0, 1.0f, 0));
    drawLine(position, position + Vector(0, scale, 0), cam, thickness);
    pShader->activate(cam);
    pShader->color(Color(0, 0, 1.0f));
    drawLine(position, position + Vector(0, 0, scale), cam, thickness);
}

// Only the drawn part of each axis can be grabbed, so a box selection can start anywhere else.
bool TransformGizmo::isHoveringAxis(const Camera &cam, double mx, double my) {
    Ray ray = cam.screenPosToRay(mx, my);

    float scale = computeWorldScaleForScreenSize(
        position, cam, screenSize);

    float pickRadius = computeWorldScaleForScreenSize(
        position, cam, 6.0f); // ~6px tolerance

    struct Test {
        Axis axis;
        Vector dir;
    };

    Test axes[] = {
        {Axis::X, Vector(1, 0, 0)},
        {Axis::Y, Vector(0, 1, 0)},
        {Axis::Z, Vector(0, 0, 1)}
    };

    hoveredAxis = Axis::None;
    float best = pickRadius;

    for (auto &a: axes) {
        float d = distanceRayToSegment(
            ray,
            position,
            a.dir * scale);

        if (d < best) {
            best = d;
            hoveredAxis = a.axis;
        }
    }

    return hoveredAxis != Axis::None;
}

void TransformGizmo::beginDrag(const Camera &cam, double mx, double my) {
    activeAxis = hoveredAxis;
    isDragging = true;

    dragStartWorld = intersectDragPlane(cam, mx, my);
    gizmoStartPos = position;
}

Vector TransformGizmo::updateDrag(const Camera &cam, double mx, double my) {
    if (!isDragging || activeAxis == Axis::None)
        return Vector(0, 0, 0);

    Vector current = intersectDragPlane(cam, mx, my);
    Vector delta = current - dragStartWorld;

    Vector axisDir =
            (activeAxis == Axis::X) ? Vector(1, 0, 0) : (activeAxis == Axis::Y) ? Vector(0, 1, 0) : Vector(0, 0, 1);

    float movement = delta.dot(axisDir);
    position = gizmoStartPos + axisDir * movement;
    return position - gizmoStartPos;  // offset since beginDrag()
}

static float rayPlaneIntersection(
    const Vector &rayOrigin,
    const Vector &rayDir,
    const Vector &planePoint,
    const Vector &planeNormal) {
    float denom = planeNormal.dot(rayDir);
    if (fabs(denom) < 1e-6f)
        return FLT_MAX;

    float t = planeNormal.dot(planePoint - rayOrigin) / denom;
    return t;
}

void TransformGizmo::endDrag() {
    isDragging = false;
    activeAxis = Axis::None;
}

Vector TransformGizmo::intersectDragPlane(
    const Camera &cam, double mx, double my) const {
    Ray ray = cam.screenPosToRay(mx, my);

    Vector axisDir =
            (activeAxis == Axis::X) ? Vector(1, 0, 0) : (activeAxis == Axis::Y) ? Vector(0, 1, 0) : Vector(0, 0, 1);

    axisDir.normalize();

    // Choose a reference direction that is NOT parallel to the axis
    Vector ref = cam.forward();
    if (fabs(ref.dot(axisDir)) > 0.95f) {
        ref = cam.right(); // fallback
    }

    // Build a stable plane normal
    Vector planeNormal = axisDir.cross(ref).cross(axisDir).normalize();

    float t = rayPlaneIntersection(
        ray.origin,
        ray.direction,
        position,
        planeNormal);

    return ray.origin + ray.direction * t;
}

void TransformGizmo::drawLine(const Vector &a, const Vector &b, const Camera &cam, const float thickness) {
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
    Vector screenPos = cam.worldToScreen(worldPos);

    // Offset 1 world unit parallel to the screen, so the size does not depend on the view direction
    Vector screenPosOffset = cam.worldToScreen(worldPos + cam.right());

    float pixelsPerWorldUnit =
            (screenPosOffset - screenPos).length();

    if (pixelsPerWorldUnit < 0.0001f)
        return 1.0f;

    return desiredPixels / pixelsPerWorldUnit;
}

// Distance between the ray's line and the segment from start to start + extent.
float TransformGizmo::distanceRayToSegment(
    const Ray &ray,
    const Vector &start,
    const Vector &extent) const {
    Vector w0 = ray.origin - start;

    float a = ray.direction.dot(ray.direction);
    float b = ray.direction.dot(extent);
    float c = extent.dot(extent);
    float d = ray.direction.dot(w0);
    float e = extent.dot(w0);

    float denom = a * c - b * b;
    if (fabs(denom) < 1e-6f)
        return FLT_MAX;

    // closest point of the two infinite lines, limited to the segment; then project it onto the ray
    float tc = std::clamp((a * e - b * d) / denom, 0.0f, 1.0f);
    Vector onSegment = start + extent * tc;
    float sc = ray.direction.dot(onSegment - ray.origin) / a;
    Vector onRay = ray.origin + ray.direction * sc;

    return (onRay - onSegment).length();
}
