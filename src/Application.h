
#pragma once
#ifndef ARAP_VISUALIZER_APPLICATION_H
#define ARAP_VISUALIZER_APPLICATION_H

#include <stdio.h>
#include <list>
#include <memory>
#include <string>
#include "Camera.h"
#include <chrono>
#include <algorithm>
#include <GLFW/glfw3.h>
#include "Ray.h"
#include <functional>
#include "Matrix.h"
#include "SharedEnums.h"
#include "TransformGizmo.h"
#include "DeformableModel.h"
#include "MocapDriver.h"
#include "SessionLog.h"
#include "Study.h"
#include "WallGame.h"

#include "UIManager.h"
#include "Shaders/ConstantShader.h"
#include "Shaders/PhongShader.h"
#include "Shaders/PointShader.h"
#include "AssetPath.h"
class GameScene;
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
    STANDARD,
    LBS  // linear blend skinning: not ARAP, the baseline to compare with
};


class Application {
public:
    typedef std::list<DeformableModel*> ModelList;
    Application(GLFWwindow* pWin, std::string modelType = "arap");
    ~Application();
    void start();  // after the ImGui context was created: the UI loads its fonts

    // Moves the movable vertices by the gizmo's offset since the drag started.
    void updateAndDeformModel(Vector offset);

    void update(float deltaTime);

    void draw();
    void end();

    void setShadingModel(ShadingModel model);
    void setVertexSelectionMode(VertexSelectionMode mode);
    void toggleWireframe();
    void toggleVertices();
    void resetARAPModel();
    void setARAPModel(ARAP_Model model);
    ARAP_Model currentARAPModel() const { return arapModel; }
    const char* variantName() const;  // the current deformer's command-line name
    // Call when the window size changes: keeps picking, box selection and the projection in sync.
    void onWindowResize();

    DeformableModel * loadModel(const std::string & string);
    DeformableModel* model() { return Models.empty() ? nullptr : Models.front(); }

    // Motion capture: while it drives the mesh, the gizmo and the box selection are off.
    MocapDriver& mocap() { return m_Mocap; }
    void setMocapActive(bool on);
    // Loads a clip, drives the mesh with it and starts playing (the --bvh option).
    bool startMocap(const std::string& clipPath, std::string& error);
    bool showSkeleton = true;  // draw the clip's skeleton beside the mesh
    bool showGroups = true;    // draw the binding's groups in their colours
    static Color groupColor(int group);

    // The wall game: while a level is on, its scene replaces the normal view and the editing windows are
    // hidden. Another mesh or ARAP variant, or a reset, ends it.
    bool startGame(const std::string& levelPath, std::string& error);
    void stopGame();
    const WallGame& game() const { return m_Game; }
    bool showTarget = true;  // the next hole's outline at the character
    bool showMisfit = true;  // what is outside the next hole turns red
    bool showPlayer = true;  // the player's skeleton in a corner

    // The games' log. Each time it is turned on, the next level starts a new session in the log folder. If
    // that cannot be written, the level does not start. It cannot change while a level is on.
    void setLogging(bool on);
    bool logging() const { return m_Logging; }
    void setLogFolder(const std::string& folder) { m_LogFolder = folder; }
    const std::string& logFolder() const { return m_LogFolder; }
    const SessionLog& log() const { return m_Log; }

    // A study: one participant's rounds, one after the other. Until it is stopped, the window shows only the
    // game and a plain page between the rounds, without the deformer's name, and everything is logged.
    bool startStudy(const std::string& studyPath, int participant, std::string& error);
    void stopStudy();
    const StudyRun* study() const { return m_Study.get(); }  // nullptr: none
    void chooseStudyRound(std::size_t round);  // between the rounds: which one comes next
    bool startStudyRound(std::string& error);  // loads its character with its deformer and starts its level

    // Painting the binding: while a tool is on, every box selection edits the binding instead of the
    // gizmo's sets, and motion capture is off. A right click in the scene turns the tool off.
    void setBindingTool(BindingTool tool);
    BindingTool bindingTool() const { return m_BindingTool; }
    int paintGroup() const { return m_PaintGroup; }  // the group the Assign tool adds to
    void setPaintGroup(int group) { m_PaintGroup = group; }

protected:
    TransformGizmo gizmo;
    Camera Cam;
    ModelList Models;

    ConstantShader* pConstShader;
    PhongShader* pPhongShader;
    PointShader* pPointShader;

    GLFWwindow* pWindow;

    float time;
    float deltaTime;

    UIManager* uiManager = nullptr;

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
private:
    std::string m_modelType;
    void performBoxSelection();
    void drawMocap();

    MocapDriver m_Mocap;
    bool m_WasLive = false;  // the live stream was the motion source in the previous frame
    WallGame m_Game;
    std::unique_ptr<GameScene> m_GameScene;  // made when the first level starts
    SessionLog m_Log;
    bool m_Logging = false;
    std::string m_LogFolder = SessionLog::defaultFolder();
    std::unique_ptr<StudyRun> m_Study;
    BindingTool m_BindingTool = BindingTool::None;
    int m_PaintGroup = 0;

    ARAP_Model arapModel = STANDARD;
    std::string objectPath = assetPath("cactus.obj");
    int windowWidth, windowHeight;
    std::vector<int> selectedIndices;

};



#endif //ARAP_VISUALIZER_APPLICATION_H