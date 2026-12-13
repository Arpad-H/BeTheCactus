
#pragma once
#ifndef ARAP_VISUALIZER_UIMANAGER_H
#define ARAP_VISUALIZER_UIMANAGER_H
#include <imgui.h>

#include "Application.h"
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

    void showMocapWindow();

    void showLiveSection();  // part of the motion capture window: mocopi's live stream

    void showHUD(float dtime);

    void drawVertexMarkingOverlayGuide(VertexSelectionMode selectionMode);

    void drawBindingToolGuide();

    void setAppListener(Application *app) { application = app; }

    void drawSelectionBox(ImVec2 pos1, ImVec2 pos2);

protected:
    ImTextureID showVertexIconID;
    ImTextureID shadedIconID;
    ImTextureID noShadingIconID;
    ImTextureID flatShadedIconID;
    ImTextureID showWireframeIconID;

    std::vector<std::string> g_ObjFiles;   // meshes in assets/, then characters in assets/characters/ ("characters/<name>")
    std::vector<std::string> m_ClipFiles;  // .bvh and .mcap files in assets/mocap/
    char m_ClipPath[1024] = "";
    char m_BindingPath[1024] = "";
    std::string m_BindingPathFor;          // the mesh's default binding path the field was last set to
    std::string m_MocapMessage;            // result of the last load or save
    bool m_MocapMessageIsError = false;
    std::string m_NewGroupJoint;           // the joint for the next "Add group"
    int m_LivePort = 12351;                // mocopi's default
    std::vector<std::string> m_LocalAddresses;  // where the phone sends to, looked up once per listening
    bool m_LocalAddressesKnown = false;
    std::string m_LiveRecording;           // base path of the running recording
    enum class BindingAction { Automatic, Clear, Load };
    BindingAction m_PendingBindingAction = BindingAction::Automatic;  // waiting for "Replace it"
    float time = 0;
    int ticks = 0;
    float avgFPS = 0;
};


#endif //ARAP_VISUALIZER_UIMANAGER_H
