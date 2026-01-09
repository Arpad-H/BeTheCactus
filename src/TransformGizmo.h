//
// Created by Arpad on 1/8/2026.
//

#ifndef ARAP_VISUALIZER_TRANSFORMGIZMO_H
#define ARAP_VISUALIZER_TRANSFORMGIZMO_H
#include "Camera.h"
#include "Color.h"
#include "Vector.h"
#include "Shaders/BaseShader.h"
#include "Shaders/ConstantShader.h"
enum class Axis
{
    None,
    X,
    Y,
    Z
};

class TransformGizmo
{
public:
    TransformGizmo();

    void setPosition(const Vector& pos);
    void update(const Camera& cam);
    void draw(const Camera& cam) ;
    bool isHoveringAxis(const Camera& cam, double mx, double my) ;
    void beginDrag(const Camera& cam, double mx, double my);
    Vector updateDrag(const Camera& cam, double mx, double my);
    void endDrag();
    Eigen::Vector2f projectAxisToScreen(
        const Camera& cam,
        Axis axis) const;
    Vector intersectDragPlane(const Camera &cam, double mx, double my) const;

    ConstantShader* pShader;

private:
    Vector position;            // world space
    float screenSize = 100.0f;  // pixels


    Axis hoveredAxis = Axis::None;
    Axis activeAxis  = Axis::None;
    bool isDragging  = false;

    Vector dragStartWorld;
    Vector gizmoStartPos;
    Eigen::Vector2f dragStartMouseScreen;


    float computeWorldScaleForScreenSize(
        Vector worldPos,
        const Camera& cam,
        float desiredPixels) const;

    float distanceRayToLine(const Ray &ray, const Vector &lineOrigin, const Vector &lineDir);
    void drawLine(const Vector &a, const Vector &b,const Camera &cam, const float thickness = 2.0f);
};


#endif //ARAP_VISUALIZER_TRANSFORMGIZMO_H