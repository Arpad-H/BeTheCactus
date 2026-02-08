// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#ifndef ARAP_VISUALIZER_BASECAMERA_H
#define ARAP_VISUALIZER_BASECAMERA_H


#include <iostream>
#ifdef WIN32
#include <GL/glew.h>
#include <GLFW/glfw3.h>
#else
#define GLFW_INCLUDE_GLCOREARB
#define GLFW_INCLUDE_GLEXT
#include <GLFW/glfw3.h>
#endif
#include "Vector.h"
#include "Matrix.h"
#include "Ray.h"
#include <functional>


class BaseCamera
{
public:
    virtual void update(bool updateMouse) = 0;
    virtual const Engine::Matrix& getViewMatrix() const  = 0;
    virtual const Engine::Matrix& getProjectionMatrix() const  = 0;
    virtual Vector position() const  = 0;
    virtual ~BaseCamera() {};
};

class Camera : public BaseCamera
{
public:
    
    std::function<void(const Ray&)> clickModel;
    std::function<void(const Ray&, const Ray&)> dragModel;
    std::function<void()> finishDraggingModel;
    bool leftPressed = false;
	Ray startRay;

    Ray screenPosToRay(double mx, double my) const {
    float x = (2.0f * mx) / WindowWidth - 1.0f;
    float y = 1.0f - (2.0f * my) / WindowHeight;

    Engine::Matrix invVP = (m_ProjMatrix * m_ViewMatrix).invert();

    Vector nearPoint = invVP * Vector(x, y, -1.0f); 
    Vector farPoint  = invVP * Vector(x, y,  1.0f); 

    Vector dir = farPoint - nearPoint;
    dir.normalize();
    return { nearPoint, dir };
    }

    Camera(GLFWwindow* pWin);
    virtual ~Camera() {};

    virtual Vector position() const;
    Vector target() const;
    Vector up() const;
    Vector forward() const;
    Vector right() const;

    Vector getDirection() const{
        return (target() - position()).normalize();
    }
    void setPosition( const Vector& Pos);
    void setTarget( const Vector& Target);
    void setUp( const Vector& Up);

    void mouseInput( int x, int y, int Button, int State);

    void scrollCallback(double xoffset, double yoffset);

    virtual void update(bool updateMouse = true);
    virtual const Engine::Matrix& getViewMatrix() const;
    virtual const void setViewMatrix(const Engine::Matrix& m);
    virtual const Engine::Matrix& getProjectionMatrix() const;
    Vector worldToScreen(
        const Vector& world) const;

protected:

void updateMouseInput();
    void pan( float dx, float dy);
    void zoom( float dz);
    void rotate( float x, float y );
    Vector getVSpherePos( float x, float y);
    Vector rotateAxisAngle( Vector v, Vector n, float a);
    Engine::Matrix m_ViewMatrix;
    Engine::Matrix m_ProjMatrix;
    Vector m_Position;
    Vector m_Target;
    Vector m_Up;
    Vector m_Panning;
    Vector m_Zoom;
    Vector m_Rotation;
    int m_LastMouseX;
    int m_LastMouseY;
    int WindowWidth;
    int WindowHeight;
    GLFWwindow* pWindow;

};


#endif //ARAP_VISUALIZER_BASECAMERA_H