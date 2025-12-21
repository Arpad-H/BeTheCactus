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
#include "BaseModel.h"
#include "GameObject.h"
#include "Ray.h"
#include <functional>
#include "Matrix.h"

#include "UIManager.h"
#include "Shaders/ConstantShader.h"
#include "Shaders/PhongShader.h"
#include "Shaders/PointShader.h"
class UIManager;
enum ShadingModel {
    FLAT,
    SHADED,
    NONE,
};
class Application {
public:
    typedef std::list<BaseModel*> ModelList;
    typedef std::list<GameObject*> GameObjectList;
    Application(GLFWwindow* pWin);
    void start();
    void update(float deltaTime);

    void draw();
    void end();

    // void setShadingModel(ShadingModel model, bool showWireframe, bool showVertices);
    void setShadingModel(ShadingModel model);
    void showWireframe(bool show) { drawWireframe = show; }
    void showVertices(bool show) { drawVertices = show; }
    void toggleWireframe();
    void toggleVertices();
    void resetARAPModel();
protected:

    Camera Cam;
    ModelList Models;

    ConstantShader* pConstShader;
    PhongShader* pPhongShader;
    PointShader* pPointShader;

    GLFWwindow* pWindow;

    float time;
    float deltaTime;
    std::chrono::high_resolution_clock::time_point lastFrameTime;

    Engine::Matrix currentView;
    UIManager* uiManager;

    ImVec2 boxStart, boxEnd;
    bool isSelecting = false;
    //drawing
    bool drawWireframe = false;
    bool drawVertices = false;
    ShadingModel shadingModel = SHADED;

    int   m_SelectedVertexIndex = -1;
    bool  m_HasSelectedVertex   = false;
    Vector m_SelectedVertexPos;
private:
    void performSelection(Model& model, Camera& cam);
};



#endif //ARAP_VISUALIZER_APPLICATION_H