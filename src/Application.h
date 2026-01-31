//
// Created by Arpad on 12/4/2025.
//
#pragma once
#ifndef ARAP_VISUALIZER_APPLICATION_H
#define ARAP_VISUALIZER_APPLICATION_H

#include <stdio.h>
#include <list>
#include "Camera.h"
#include <chrono>
#include <algorithm>
#include <GLFW/glfw3.h>
#include "Ray.h"
#include <functional>
#include "Matrix.h"
#include "SharedEnums.h"
#include "TransformGizmo.h"
#include "Model.h"

#include "UIManager.h"
#include "Shaders/ConstantShader.h"
#include "Shaders/PhongShader.h"
#include "Shaders/PointShader.h"
#include "Shaders/VertexColorShader.h"
#define ASSET_DIRECTORY "../assets/"
class UIManager;

enum class DragOwner
{
    None,
    Gizmo,
    SelectionBox
};
enum ARAP_Model {
    SR,
    EIGEN,
    AE,
    STANDARD
};


class Application {
public:
    typedef std::list<Model*> ModelList;
    Application(GLFWwindow* pWin, std::string modelType = "arap");
    void start();

    void updateAndDeformModel(Vector delta);

    void update(float deltaTime);

    void draw();
    void end();

    // void setShadingModel(ShadingModel model, bool showWireframe, bool showVertices);
    void setShadingModel(ShadingModel model);
    void setVertexSelectionMode(VertexSelectionMode mode);
    void showWireframe(bool show) { drawWireframe = show; }
    void showVertices(bool show) { drawVertices = show; }
    void toggleWireframe();
    void toggleVertices();
    void resetARAPModel();
    void setARAPModel(ARAP_Model model);

     Model * loadModel(const std::string & string);

protected:
    TransformGizmo gizmo;
    Camera Cam;
    ModelList Models;

    ConstantShader* pConstShader;
    VertexColorShader* pVertexColorShader;
    PhongShader* pPhongShader;
    PointShader* pPointShader;

    GLFWwindow* pWindow;

    float time;
    float deltaTime;
    std::chrono::high_resolution_clock::time_point lastFrameTime;

    Engine::Matrix currentView;
    UIManager* uiManager;

    ImVec2 LeftDragBoxStart, LeftDragBoxEnd;
    ImVec2 RightDragBoxStart, RightDragBoxEnd;
    bool isLeftSelecting = false;
    bool isLeftDragging = false;
    bool isRightSelecting = false;
    bool isRightDragging = false;
    int lastLeftState = GLFW_RELEASE; //to prevent Release triggering when mouse button is up without being pressed before
    int lastRightState = GLFW_RELEASE; //to prevent Release triggering when mouse button is up without being pressed before
    const float DRAG_THRESHOLD = 5.0f; //pixels that mouse must move to be considered a drag
    //drawing
    bool drawWireframe = false;
    bool drawVertices = false;
    ShadingModel shadingModel = SHADED;
    VertexSelectionMode vertexSelectionMode = NOSELECTION;
    DragOwner leftDragOwner = DragOwner::None;
    int   m_SelectedVertexIndex = -1;
    bool  m_HasSelectedVertex   = false;
    Vector m_SelectedVertexPos;
private:
    std::string m_modelType;
    void performBoxSelection();

    ARAP_Model arapModel = STANDARD;
    std::string objectPath = ASSET_DIRECTORY "cactus.obj";
    int windowWidth, windowHeight;
    std::vector<int> selectedIndices;

};



#endif //ARAP_VISUALIZER_APPLICATION_H