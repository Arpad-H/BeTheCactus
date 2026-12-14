
#pragma once
#ifndef ARAP_VISUALIZER_UIMANAGER_H
#define ARAP_VISUALIZER_UIMANAGER_H
#include <imgui.h>

#include <memory>
#include <string>
#include <vector>

#include "Application.h"
#include "GameOverlay.h"
#include "Study.h"
#include "WallLevel.h"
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

    void showGameWindow();  // the wall game: choose, start and stop a level, and its results

    void showStudySection();  // part of it: choose a study and a participant, and begin

    void showStudy();  // while a study is on: the game or the page between the rounds, and the experimenter's window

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
    int m_MocapWindowFrames = 0;           // in how many frames the window was drawn, up to 5
    std::string m_BindingPathFor;          // the mesh's default binding path the field was last set to
    std::string m_MocapMessage;            // result of the last load or save
    bool m_MocapMessageIsError = false;
    std::string m_NewGroupJoint;           // the joint for the next "Add group"
    int m_LivePort = 12351;                // mocopi's default
    std::vector<std::string> m_LocalAddresses;  // where the phone sends to, looked up once per listening
    bool m_LocalAddressesKnown = false;
    std::string m_LiveRecording;           // base path of the running recording
    GameOverlay m_GameOverlay;             // the score display
    struct LevelFile {
        std::string path;
        WallLevel level;
        std::string error;                 // why it cannot be read; empty if it can
    };
    std::vector<LevelFile> m_Levels;       // the files in assets/levels/
    int m_Level = 0;
    std::string m_GameError;               // why the last level could not start
    struct StudyFile {
        std::string path;
        Study study;
        int evenAfter = 0;
        std::string error;                 // why it cannot be read; empty if it can
    };
    std::vector<StudyFile> m_Studies;      // the files in assets/studies/
    int m_Study = 0;
    int m_Participant = 1;
    int m_ParticipantSessions = -1;        // how many m_Participant has in the log folder; -1: look again
    std::string m_StudyError;              // why the last study or round could not start
    bool m_AskEndStudy = false;            // "End study" was clicked while rounds were left
    void scanStudies();
    void placeAtRightEdge(float &lastWidth);  // the next window: the game's or the study's
    float m_GameWindowWidth = 0.0f;        // of the main window, when the game's window was drawn last
    float m_StudyWindowWidth = 0.0f;       // the same for the study's window
    void scanLevels();
    void selectLevel(const std::string &path);  // in the list, if it is there
    void playLevel(const std::string &path);
    enum class BindingAction { Automatic, Clear, Load };
    BindingAction m_PendingBindingAction = BindingAction::Automatic;  // waiting for "Replace it"
    float time = 0;
    int ticks = 0;
    float avgFPS = 0;
};


#endif //ARAP_VISUALIZER_UIMANAGER_H
