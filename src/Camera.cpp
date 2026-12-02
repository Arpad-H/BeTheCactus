// Originally based on exercise material provided by
// Prof. Dr. Philipp Lensing (Technical University Osnabrück)
// during the course "Computer Graphics".
//
// Modified and extended for this project.
#include "Camera.h"
#define _USE_MATH_DEFINES
#include <math.h>
#include <imgui.h>

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
    if (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureMouse)
        return;  // the cursor is over a UI window
    Camera* cam = static_cast<Camera*>(glfwGetWindowUserPointer(window));
    if (cam)
        cam->scrollCallback(xoffset, yoffset);
}

Camera::Camera(GLFWwindow *pWin) : m_Position(0.0f, 5.0f, 10.0f), m_Target(0.0f, 5.0f, 0.0f), m_Up(0.0f, 1.0f, 0.0f),
                                   m_LastMouseX(-1), m_LastMouseY(-1), m_Panning(0, 0, 0), m_Zoom(0, 0, 0),
                                   m_Rotation(0, 0, 0), WindowWidth(640), WindowHeight(480), pWindow(pWin) {
    if (pWindow)
    {
        glfwGetWindowSize(pWindow, &WindowWidth, &WindowHeight);
        glfwSetWindowUserPointer(pWindow, this);
        glfwSetScrollCallback(pWindow, scroll_callback);
    }

    m_ViewMatrix.identity();
    m_ProjMatrix.perspective((float) M_PI * 65.0f / 180.0f, (float) WindowWidth / (float) WindowHeight, 0.045f,
                             1000.0f);
}

Vector Camera::position() const {
    return m_Position + m_Panning + m_Zoom + m_Rotation;
}

Vector Camera::target() const {
    return m_Target + m_Panning;
}

Vector Camera::up() const {
    return m_Up;
}

Vector Camera::forward() const {
    Vector dir = target() - position();
    dir.normalize();
    return dir;
}

Vector Camera::right() const {
    Vector dir = forward();
    Vector right = dir.cross(m_Up);
    right.normalize();
    return right;
}

void Camera::setPosition(const Vector &Pos) {
    m_Position = Pos;
    m_Panning = m_Rotation = m_Zoom = Vector(0, 0, 0);
}

void Camera::setTarget(const Vector &Target) {
    m_Target = Target;
    m_Panning = Vector(0, 0, 0);
}

void Camera::setUp(const Vector &Up) {
    m_Up = Up;
}

void Camera::mouseInput(int x, int y, int Button, int State)
{
    if (m_LastMouseX == -1) m_LastMouseX = x;
    if (m_LastMouseY == -1) m_LastMouseY = y;

    // The camera only handles orbiting with the right button; the left button belongs to the
    // Application (box selection and the transform gizmo).
    if (State == GLFW_PRESS && Button == GLFW_MOUSE_BUTTON_RIGHT)
    {
        float dx = (float)(x - m_LastMouseX);
        float dy = (float)(y - m_LastMouseY);

        rotate(dx, dy);
    }

    // update last mouse position AFTER handling input
    m_LastMouseX = x;
    m_LastMouseY = y;
}

void Camera::setWindowSize(int width, int height)
{
    if (width <= 0 || height <= 0) return;  // minimized
    WindowWidth = width;
    WindowHeight = height;
    m_ProjMatrix.perspective((float) M_PI * 65.0f / 180.0f, (float) WindowWidth / (float) WindowHeight, 0.045f,
                             1000.0f);
}
void Camera::scrollCallback(double xoffset, double yoffset)
{
    zoom((float)yoffset * 0.5f);
}

void Camera::zoom(float dz) {
    const float minDist = 1.0f;

    Vector dir = m_Target - (m_Position + m_Zoom);
    float dist = dir.length();
    if (dist <= 1e-6f) return;
    dir.normalize();

    float newDist = dist - dz;
    if (newDist < minDist) newDist = minDist;

    float actualMove = dist - newDist;
    m_Zoom += dir * actualMove;
}

void Camera::rotate(float dx, float dy)
{
    const float sensitivity = 0.005f;

    float yaw   = dx * sensitivity;
    float pitch = dy * sensitivity;

    Vector up = m_Up;
    up.normalize();

    Vector camPos = position();
    Vector tgtPos = target();

    // Orbit offset
    Vector offset = camPos - tgtPos;
    float dist = offset.length();
    if (dist <= 1e-6f) return;

    Vector forward = (-offset) * (1/ dist); // from cam to target
    Vector yawedForward = rotateAxisAngle(forward, up, -yaw);
    yawedForward.normalize();

    Vector right = yawedForward.cross(up);
    float rl = right.length();
    if (rl <= 1e-6f) return;
    right = right * (1/rl);

    Vector pitchedForward = rotateAxisAngle(yawedForward, right, -pitch);
    pitchedForward.normalize();

    Vector newCamPos = tgtPos - pitchedForward * dist;


    Vector currentOffsetSum = (m_Panning + m_Zoom + m_Rotation);
    m_Position = newCamPos - currentOffsetSum;
}

Vector Camera::rotateAxisAngle(Vector v, Vector n, float a) {
    float co = cos(a);
    float si = sin(a);

    Vector o;
    Vector mx(n.X * n.X * (1.0f - co) + co, n.X * n.Y * (1.0f - co) - n.Z * si, n.X * n.Z * (1.0f - co) + n.Y * si);
    Vector my(n.X * n.Y * (1.0f - co) + n.Z * si, n.Y * n.Y * (1.0f - co) + co, n.Y * n.Z * (1.0f - co) - n.X * si);
    Vector mz(n.X * n.Z * (1.0f - co) - n.Y * si, n.Z * n.Y * (1.0f - co) + n.X * si, n.Z * n.Z * (1.0f - co) + co);
    o.X = mx.dot(v);
    o.Y = my.dot(v);
    o.Z = mz.dot(v);

    return o;
}

const Engine::Matrix &Camera::getViewMatrix() const {
    return m_ViewMatrix;
}

const void Camera::setViewMatrix(const Engine::Matrix &m) {
    m_ViewMatrix = m;
    return void();
}

const Engine::Matrix &Camera::getProjectionMatrix() const {
    return m_ProjMatrix;
}

Vector Camera::worldToScreen(const Vector &world) const {
    Eigen::Matrix VP = (getProjectionMatrix() * getViewMatrix()).toEigenMatrix();
    Eigen::Vector4f clip = VP * Eigen::Vector4f(world.X, world.Y, world.Z, 1.0f);

    clip /= clip.w();

    return {
        (clip.x() * 0.5f + 0.5f) * WindowWidth,
        (1.0f - (clip.y() * 0.5f + 0.5f)) * WindowHeight,
        clip.z()
    };
}


void Camera::updateMouseInput() {
    double xpos, ypos;
    glfwGetCursorPos(pWindow, &xpos, &ypos);
    if (glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
        mouseInput((int) xpos, (int) ypos, GLFW_MOUSE_BUTTON_RIGHT, GLFW_PRESS);
}

void Camera::update(bool updateMouse) {
    if (updateMouse) {
        updateMouseInput();
    } else {
        // Not orbiting: forget the last cursor position so the next drag starts without a jump.
        m_LastMouseX = -1;
        m_LastMouseY = -1;
    }
    Vector Pos = position(); //m_Position + m_Panning + m_Zoom + m_Rotation;
    Vector Target = target(); //m_Target + m_Panning;
    m_ViewMatrix.lookAt(Target, m_Up, Pos);
}
