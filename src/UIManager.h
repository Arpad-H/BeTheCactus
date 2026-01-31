//
// Created by quint on 12/14/2025.
//
#pragma once
#ifndef ARAP_VISUALIZER_UIMANAGER_H
#define ARAP_VISUALIZER_UIMANAGER_H
#include <imgui.h>

#include "Application.h"
#define ASSET_DIRECTORY "../assets/"
class Application;
class UIManager {

private :
    Application *application;
public:
    UIManager();

    ~UIManager();

    void showModelSelection();

    void scanAssetDirectory();

    void showSceneStats();

    void showShadingMenu();

    void showVertexMarkingMenu();

    void showHUD(float dtime);

    void drawVertexMarkingOverlayGuide(VertexSelectionMode selectionMode);

    void update(float dtime);

    void setAppListener(Application *app) { application = app; }

    void setWindowSize(int w, int h);

    void drawSelectionBox(ImVec2 pos1, ImVec2 pos2);

protected:
    int width;
    int height;

    ImTextureID showVertexIconID;
    ImTextureID shadedIconID;
    ImTextureID noShadingIconID;
    ImTextureID flatShadedIconID;
    ImTextureID showWireframeIconID;


    void scaleImage(float maxWidth, float maxHeight, int &scaledWidth, int &scaledHeight);
    std::vector<std::string> g_ObjFiles;
    float time = 0;
    int ticks = 0;
    float avgFPS;

    ImDrawList* draw_list;
};


#endif //ARAP_VISUALIZER_UIMANAGER_H
