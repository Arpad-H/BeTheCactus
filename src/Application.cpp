
#include <GL/glew.h>

#include "Application.h"

#include <cassert>
#include "GameScene.h"
#include "ModelFactory.h"
#include "WallLevel.h"
#define _USE_MATH_DEFINES
#include <cmath>
#include <math.h>
#include "Matrix.h"
#include "Shaders/PhongShader.h"

#include "TransformGizmo.h"

#include "UIManager.h"

#include "Shaders/ConstantShader.h"



 DeformableModel * Application::loadModel(const std::string &string) {
    stopGame();  // it plays with the model that goes now
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it)
        delete *it;

    Models.clear();
    objectPath = string;
    // in a study, the console does not tell which deformer it is either
    DeformableModel * pModel = (m_Study ? CreateModelQuietly(variantName(), string) : CreateModel(variantName(), string.c_str())).release();
    pModel->shader(pPhongShader, false);  // the Application owns (and frees) its shaders
    Models.push_back(pModel);
    m_Mocap.setModel(pModel, string);  // keeps driving the new model if motion capture is on
    return pModel;
}
void Application::setARAPModel(ARAP_Model model) {
    arapModel = model;
    loadModel(objectPath);
}

// The deformers' command-line names, in ARAP_Model order.
static const char* const kVariantNames[] = { "sr", "eigen", "ae", "arap", "lbs" };

const char* Application::variantName() const { return kVariantNames[arapModel]; }

Application::Application(GLFWwindow *pWin, std::string modelType)
    : pWindow(pWin),
      Cam(pWin),
      m_modelType(modelType) {
    pConstShader = new ConstantShader();
    pConstShader->color(Color(1, 1, 1));
    pPhongShader = new PhongShader();
    pPointShader = new PointShader();

    glfwGetWindowSize(pWindow, &windowWidth, &windowHeight);

    for (int i = 0; i < static_cast<int>(std::size(kVariantNames)); ++i)
        if (m_modelType == kVariantNames[i]) arapModel = static_cast<ARAP_Model>(i);
    loadModel(objectPath);
}

Application::~Application() = default;

void Application::onWindowResize() {
    int w = 0, h = 0;
    glfwGetWindowSize(pWindow, &w, &h);
    if (w <= 0 || h <= 0) return;  // minimized
    windowWidth = w;
    windowHeight = h;
    Cam.setWindowSize(w, h);
}

void Application::start() {
    glEnable(GL_DEPTH_TEST); // enable depth-testing
    glDepthFunc(GL_LESS); // depth-testing interprets a smaller value as closer
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_STENCIL_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(0x8861);
    time = 0;
    uiManager = new UIManager();
    uiManager->setAppListener(this);
}


void Application::update(float deltaTime) {
    time += deltaTime;
    this->deltaTime = deltaTime;

    //Check Controll Inputs
    int currentLeftState = glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_LEFT);
    int currentRightState = glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_RIGHT);

    double mx, my;
    glfwGetCursorPos(pWindow, &mx, &my);
    ImVec2 mousePos((float) mx, (float) my);

    // A press on an ImGui window belongs to the UI: it must not start a box selection, grab the gizmo
    // underneath or orbit the camera. Drags that started in the scene may end anywhere.
    const bool mouseOverUI = ImGui::GetIO().WantCaptureMouse;

    // LEFT PRESS (while motion capture drives the mesh, the left button does nothing in the scene)
    if (currentLeftState == GLFW_PRESS && lastLeftState == GLFW_RELEASE && !mouseOverUI && !m_Mocap.active()) {

        // The gizmo is only shown (and can only be grabbed) while there are movable vertices and no
        // binding tool is on.
        const bool gizmoActive = !Models.empty() && !Models.front()->getMovableIndices().empty() &&
                                 m_BindingTool == BindingTool::None;
        if (gizmoActive && gizmo.isHoveringAxis(Cam, mx, my)) {
            leftDragOwner = DragOwner::Gizmo;
            gizmo.beginDrag(Cam, mx, my);
            Models.front()->beginHandleDrag();
        } else {

            leftDragOwner = DragOwner::SelectionBox;
        }
        LeftDragBoxStart = mousePos;
        LeftDragBoxEnd = mousePos;
        isLeftDragging = false;
        isLeftSelecting = true;
    }

    // LEFT HELD
    if (currentLeftState == GLFW_PRESS && isLeftSelecting) {
        LeftDragBoxEnd = mousePos; //always check for drag state
        if (!isLeftDragging) {
            ImVec2 delta = ImVec2(LeftDragBoxEnd.x - LeftDragBoxStart.x, LeftDragBoxEnd.y - LeftDragBoxStart.y);
            if (delta.x * delta.x + delta.y * delta.y >
                DRAG_THRESHOLD * DRAG_THRESHOLD) {
                isLeftDragging = true;
            }
        }
        if (isLeftDragging) {
            switch (leftDragOwner) {
                case DragOwner::Gizmo: {
                    Vector offset = gizmo.updateDrag(Cam, mx, my);
                    updateAndDeformModel(offset);
                    break;
                }
                case DragOwner::SelectionBox:
                    break;

                default:
                    break;
            }
        }
    }
    // LEFT RELEASE
    if (lastLeftState == GLFW_PRESS && currentLeftState == GLFW_RELEASE) {
        switch (leftDragOwner) {
            case DragOwner::Gizmo:
                gizmo.endDrag();
                if (!Models.empty()) Models.front()->endHandleDrag();
                break;

            case DragOwner::SelectionBox:
                if (isLeftDragging)
                    performBoxSelection();
                else
                    //performClickSelection(mousePos);
                    break;

            default:
                break;
        }

        leftDragOwner = DragOwner::None;
        isLeftDragging = false;
        isLeftSelecting = false;
    }

    // RIGHT PRESS
    if (currentRightState == GLFW_PRESS && lastRightState == GLFW_RELEASE && !mouseOverUI) {
        RightDragBoxStart = mousePos;
        RightDragBoxEnd = mousePos;
        isRightSelecting = true;
        isRightDragging = false;
    }
    // RIGHT HELD
    if (currentRightState == GLFW_PRESS && isRightSelecting) {
        RightDragBoxEnd = mousePos;
        if (!isRightDragging) {
            ImVec2 delta = ImVec2(
                RightDragBoxEnd.x - RightDragBoxStart.x,
                RightDragBoxEnd.y - RightDragBoxStart.y
            );

            float distSq = delta.x * delta.x + delta.y * delta.y;
            if (distSq > DRAG_THRESHOLD * DRAG_THRESHOLD) {
                isRightDragging = true;
            }
        }
    }
    // RIGHT RELEASE
    if (lastRightState == GLFW_PRESS && currentRightState == GLFW_RELEASE) {
        // A right click in the scene (no drag) cancels the selection mode and the binding tool
        if (isRightSelecting && !isRightDragging) {
            setVertexSelectionMode(NOSELECTION);
            m_BindingTool = BindingTool::None;
        }

        isRightSelecting = false;
        isRightDragging = false;
    }


    // Variants that run few iterations per frame keep refining for a while after a drag ends
    if (!Models.empty() && !m_Mocap.active()) Models.front()->settleStep();
    const bool newPose = m_Mocap.update(deltaTime);  // advances the clip or takes the live stream's frame; solves while it drives the mesh
    // mocopi's skeleton just arrived: the stream drives the mesh, as a loaded clip does (unless painting)
    if (m_Mocap.live() && !m_WasLive && !m_Mocap.active() && m_Mocap.ready() && m_BindingTool == BindingTool::None)
        setMocapActive(true);
    m_WasLive = m_Mocap.live();
    m_Game.update(deltaTime);  // after the driver: it looks at the pose that is shown
    if (m_Log.on() && !Models.empty()) m_Log.update(m_Game, m_Mocap, *Models.front(), deltaTime, newPose);

    Cam.update(isRightDragging);
    lastLeftState = currentLeftState;
    lastRightState = currentRightState;
}

void Application::updateAndDeformModel(Vector offset) {
    if (Models.empty()) return;
    // every movable vertex follows the gizmo's offset since the drag started; locked vertices stay
    Models.front()->dragHandlesBy(offset);
}

void Application::draw() {
    if (m_Game.phase() != WallGame::Phase::Off && !Models.empty()) {
        int width = 0, height = 0;
        glfwGetFramebufferSize(pWindow, &width, &height);
        m_GameScene->showTarget = showTarget;
        m_GameScene->showMisfit = showMisfit;
        m_GameScene->draw(m_Game, *Models.front(), m_Mocap.meshPath(), width, height);
        uiManager->showHUD(deltaTime);
        const GLenum gameError = glGetError();
        assert(gameError == 0);
        (void)gameError;
        return;
    }
    if (m_Study) {  // between the rounds: a plain page instead of the normal view
        uiManager->showHUD(deltaTime);
        return;
    }
    // clear screen
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);


    //First Pass for shaded model
    if (shadingModel == FLAT || shadingModel == SHADED) {
        for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
            (*it)->shader(
                shadingModel == FLAT
                    ? static_cast<BaseShader *>(pConstShader)
                    : static_cast<BaseShader *>(pPhongShader)); //TODO stop switching every frame
            (*it)->draw(Cam);
        }
    } else if (shadingModel == NONE) {
        // Do nothing, no model rendering but possibly wireframe or vertices
    }

    if (drawWireframe) {
        //Render the wireframe on top with (GL_LINE)
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.0f, 1.0f); // Tweak these values if Z-fighting occurs
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glLineWidth(1.5f);

        for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
            (*it)->shader(pConstShader);
            (*it)->draw(Cam);
        }

        glDisable(GL_POLYGON_OFFSET_FILL); // Disable offset when done
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL); // Reset to default fill
        glLineWidth(1.0f); // Reset line width
    }
    if (drawVertices) {
        for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
            pPointShader->color(Color(0.8f, 0.8f, 0.0f)); // Dimmer yellow
            (*it)->shader(pPointShader);
            (*it)->draw(Cam, GL_POINTS);
        }
    }

    // Pass 2: Draw Selected/Handles (hidden while painting the binding, which draws its own sets)
    const bool painting = m_BindingTool != BindingTool::None;
    for (ModelList::iterator it = Models.begin(); it != Models.end() && !painting; ++it) {
        DeformableModel *model = *it;
        const std::vector<int> &movable = model->getMovableIndices();
        if (!movable.empty()) {
            glDisable(GL_DEPTH_TEST); // Make handles visible through the mesh (optional)
            glPointSize(10.0f);
            pPointShader->color(Color(0, 1, 0.0f)); // green
            pPointShader->activate(Cam);
            glBegin(GL_POINTS);
            for (int idx: movable) {
                Vector v = model->getVertex(idx);
                glVertex3f(v.X, v.Y, v.Z);
            }
            glEnd();
            glEnable(GL_DEPTH_TEST);
        }
        const std::vector<int> &locked = model->getLockedIndices();
        if (!locked.empty()) {
            glDisable(GL_DEPTH_TEST); // Make handles visible through the mesh (optional)
            glPointSize(10.0f);
            pPointShader->color(Color(1.0f, 0, 0)); // red
            pPointShader->activate(Cam);
            glBegin(GL_POINTS);
            for (int idx: locked) {
                Vector v = model->getVertex(idx);
                glVertex3f(v.X, v.Y, v.Z);
            }
            glEnd();
            glEnable(GL_DEPTH_TEST);
        }
    }

    //TODO this used to draw the blue anchors
    /*
        // if (Models.size() >= 2) {
        //     auto it = Models.begin();
        //     std::advance(it, 1);
        //     SRARAPDeformer *model = dynamic_cast<SRARAPDeformer *>(*it);
        //     if (model) {
        //         const std::vector<int> &anchors = model->getSelectedIndices();
        //         if (!anchors.empty()) {
        //             pConstShader->color(Color(0, 0, 1));
        //             Engine::Matrix identity;
        //             identity.identity();
        //             pConstShader->modelTransform(identity);
        //             pConstShader->activate(Cam);
        //
        //             static GLuint vao = 0;
        //             static GLuint vbo = 0;
        //             if (vao == 0) {
        //                 glGenVertexArrays(1, &vao);
        //                 glGenBuffers(1, &vbo);
        //                 glBindVertexArray(vao);
        //                 glBindBuffer(GL_ARRAY_BUFFER, vbo);
        //                 glBufferData(GL_ARRAY_BUFFER, 0, NULL, GL_DYNAMIC_DRAW);
        //                 glEnableVertexAttribArray(0);
        //                 glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), 0);
        //                 glBindVertexArray(0);
        //             }
        //
        //             std::vector<float> points;
        //             points.reserve(anchors.size() * 3);
        //             for (int idx: anchors) {
        //                 Vector pos = model->getVertex(idx);
        //                 points.push_back(pos.X);
        //                 points.push_back(pos.Y);
        //                 points.push_back(pos.Z);
        //             }
        //
        //             glBindBuffer(GL_ARRAY_BUFFER, vbo);
        //             glBufferData(GL_ARRAY_BUFFER, points.size() * sizeof(float), points.data(), GL_DYNAMIC_DRAW);
        //             glBindBuffer(GL_ARRAY_BUFFER, 0);
        //
        //             glBindVertexArray(vao);
        //             glDisable(GL_PROGRAM_POINT_SIZE);
        //             glPointSize(10.0f);
        //             glDrawArrays(GL_POINTS, 0, anchors.size());
        //             glEnable(GL_PROGRAM_POINT_SIZE);
        //             glPointSize(1.0f);
        //             glBindVertexArray(0);
        //
        //             pConstShader->deactivate();
        //             pConstShader->color(Color(1, 1, 1));
        //         }
        //     }
        // }
        */

    if (m_Mocap.active() || painting) drawMocap();

    // draw ui stuff
    uiManager->showHUD(deltaTime);
    uiManager->drawVertexMarkingOverlayGuide(vertexSelectionMode);
    uiManager->drawBindingToolGuide();
    if (isLeftSelecting && isLeftDragging && leftDragOwner == DragOwner::SelectionBox) {
        uiManager->drawSelectionBox(LeftDragBoxStart, LeftDragBoxEnd);
    }

    const std::vector<int> &movable = (*Models.begin())->getMovableIndices();
    if (!movable.empty() && !painting) gizmo.draw(Cam);

    GLenum Error = glGetError();
    assert(Error == 0);
}

void Application::end() {
    stopGame();
    m_Log.stop();
    m_GameScene.reset();
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it)
        delete *it;

    Models.clear();

    delete uiManager;
    uiManager = nullptr;
    delete pConstShader;
    delete pPhongShader;
    delete pPointShader;
    pConstShader = nullptr;
    pPhongShader = nullptr;
    pPointShader = nullptr;
}

void Application::setShadingModel(ShadingModel model) {
    shadingModel = model;
    switch (model) {
        case FLAT:
            for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
                (*it)->shader(pConstShader);
            }
            break;
        case SHADED:
            for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
                (*it)->shader(pPhongShader);
            }
            break;
        case NONE:
            // Do nothing, no model rendering but possibly wireframe or vertices
            break;
    }
}

void Application::setVertexSelectionMode(VertexSelectionMode mode) {
    vertexSelectionMode = mode;
    if (mode != NOSELECTION) m_BindingTool = BindingTool::None;  // the latest choice decides what a box does
}

void Application::toggleWireframe() {
    drawWireframe = !drawWireframe;
}

void Application::toggleVertices() {
    drawVertices = !drawVertices;
}

void Application::resetARAPModel() {
    // Only one model is ever loaded; this used to require two and therefore never reset anything.
    if (Models.empty()) return;
    stopGame();
    setMocapActive(false);  // 'r' also ends motion capture: it clears the constraints the binding set
    m_BindingTool = BindingTool::None;
    Models.front()->resetVertices();
}

void Application::setMocapActive(bool on) {
    if (on && (leftDragOwner == DragOwner::Gizmo)) {  // finish a running gizmo drag first
        gizmo.endDrag();
        if (!Models.empty()) Models.front()->endHandleDrag();
        leftDragOwner = DragOwner::None;
        isLeftDragging = false;
        isLeftSelecting = false;
    }
    m_Mocap.setActive(on);
    vertexSelectionMode = NOSELECTION;
    if (on) m_BindingTool = BindingTool::None;
}

void Application::setBindingTool(BindingTool tool) {
    if (tool != BindingTool::None && m_Mocap.active()) setMocapActive(false);  // paint on the rest pose
    if (tool != BindingTool::None) vertexSelectionMode = NOSELECTION;
    m_BindingTool = tool;
}

bool Application::startGame(const std::string& levelPath, std::string& error) {
    WallLevel level;
    if (!level.load(levelPath, error)) return false;
    if (Models.empty()) {
        error = "there is no character";
        return false;
    }
    stopGame();  // a level that is on ends here, so that the log has its row
    if (m_Logging && !m_Log.on() && !m_Log.start(m_LogFolder, 0, error)) return false;
    if (!m_Game.start(level, m_Mocap, *Models.front(), variantName(), error)) return false;
    if (!m_Mocap.active()) setMocapActive(true);
    m_BindingTool = BindingTool::None;
    if (!m_GameScene) m_GameScene = std::make_unique<GameScene>();
    SessionLog::Round round;
    round.character = fileStem(objectPath);
    round.deformer = variantName();
    round.level = fileStem(level.path);
    if (m_Study && m_Study->current()) {
        round.studyRound = m_Study->current()->place;
        round.kind = round.studyRound > 0 ? "study" : "practice";
        round.study = fileStem(m_Study->study().path);
    }
    m_Log.beginRound(round);
    return true;
}

void Application::stopGame() {
    const bool playedToTheEnd = m_Game.phase() != WallGame::Phase::Off && m_Game.nextWall() < 0;
    m_Log.endRound(m_Game, m_Mocap);
    m_Game.stop();
    if (m_Study && playedToTheEnd) m_Study->finishRound();
}

bool Application::startStudy(const std::string& studyPath, int participant, std::string& error) {
    Study study;
    if (!study.load(studyPath, error)) return false;
    if (participant < 1) {
        error = "the participants' numbers start at 1";
        return false;
    }
    if (m_Mocap.bindingEdited()) {
        error = "the binding of " + fileStem(objectPath) + " has changes that are not saved. Save keeps them, Automatic or Load drops them";
        return false;
    }
    if (!m_Mocap.hasSource() && !m_Mocap.liveListening()) {
        error = "nothing can move the characters: listen to the live stream or load a clip first";
        return false;
    }
    stopStudy();
    stopGame();
    if (!m_Log.start(m_LogFolder, participant, error)) return false;
    // the same for everyone, whatever was set before
    m_Mocap.setIterationsPerFrame(study.iterations);
    showTarget = showMisfit = showPlayer = true;
    setBindingTool(BindingTool::None);
    m_Study = std::make_unique<StudyRun>(std::move(study), participant);
    return true;
}

void Application::stopStudy() {
    if (!m_Study) return;
    stopGame();
    m_Study.reset();
    m_Log.stop();
}

void Application::chooseStudyRound(std::size_t round) {
    if (m_Study && m_Game.phase() == WallGame::Phase::Off) m_Study->choose(round);
}

bool Application::startStudyRound(std::string& error) {
    if (!m_Study || !m_Study->current()) {
        error = "there is no round left";
        return false;
    }
    const StudyRound& round = *m_Study->current();
    for (int i = 0; i < static_cast<int>(std::size(kVariantNames)); ++i)
        if (round.deformer == kVariantNames[i]) arapModel = static_cast<ARAP_Model>(i);
    loadModel(ResolveMeshPath(round.character));  // a new one in every round, so that nothing is left from the one before
    m_Mocap.useDefaultBinding();
    return startGame(resolveLevelPath(round.level), error);
}

void Application::setLogging(bool on) {
    if (m_Game.phase() != WallGame::Phase::Off || m_Study) return;
    m_Logging = on;
    m_Log.stop();  // the next level starts a new session
}

bool Application::startMocap(const std::string& clipPath, std::string& error) {
    if (!m_Mocap.loadClip(clipPath, error)) return false;
    if (!m_Mocap.ready()) {
        error = m_Mocap.warnings().empty() ? "nothing to drive" : m_Mocap.warnings().front();
        return false;
    }
    setMocapActive(true);
    m_Mocap.player().play();
    return true;
}

Color Application::groupColor(int group) {
    static const Color palette[] = {
        Color(1.0f, 0.85f, 0.1f),  // yellow (head)
        Color(0.1f, 0.8f, 1.0f),   // cyan
        Color(1.0f, 0.3f, 0.9f),   // magenta
        Color(0.3f, 1.0f, 0.4f),   // green
        Color(1.0f, 0.55f, 0.1f),  // orange
        Color(0.6f, 0.5f, 1.0f),   // violet
    };
    const int n = static_cast<int>(sizeof(palette) / sizeof(palette[0]));
    return palette[((group % n) + n) % n];
}

// The binding's groups in their colours and the clip's skeleton beside the mesh. While painting, also
// the binding's locked set (while driving, the model's own locked set is the binding's and is drawn
// with the other constraints).
void Application::drawMocap() {
    DeformableModel* m = model();
    if (!m) return;
    Engine::Matrix identity;
    identity.identity();
    pPointShader->modelTransform(identity);
    glDisable(GL_DEPTH_TEST);
    const bool painting = m_BindingTool != BindingTool::None;
    auto drawPoints = [&](const std::vector<int>& rawIds, const Color& color, float size) {
        if (rawIds.empty()) return;
        pPointShader->pointSize(size);
        pPointShader->color(color);
        pPointShader->activate(Cam);
        glBegin(GL_POINTS);
        for (int idx : rawIds) {
            const Vector v = m->getVertex(idx);
            glVertex3f(v.X, v.Y, v.Z);
        }
        glEnd();
    };

    if (painting) drawPoints(m_Mocap.lockedRawIndices(), Color(1.0f, 0.0f, 0.0f), 10.0f);
    if (showGroups || painting) {
        const auto& groups = m_Mocap.groupRawIndices();
        for (int g = 0; g < static_cast<int>(groups.size()); ++g) {
            // the group the Assign tool paints into is drawn larger
            const bool target = painting && m_BindingTool == BindingTool::Assign && g == m_PaintGroup;
            drawPoints(groups[g], groupColor(g), target ? 10.0f : 7.0f);
        }
    }
    if (painting) {  // the pivots of the aim groups: a dot in the group's colour, ringed in white
        const MocapBinding& binding = m_Mocap.binding();
        const std::vector<Vector>& pivots = m_Mocap.groupPivots();
        for (int g = 0; g < static_cast<int>(binding.groups.size()) && g < static_cast<int>(pivots.size()); ++g) {
            if (binding.groups[g].mode != GroupMode::Aim && binding.groups[g].mode != GroupMode::Swing) continue;
            for (int pass = 0; pass < 2; ++pass) {
                pPointShader->pointSize(pass == 0 ? 18.0f : 12.0f);
                pPointShader->color(pass == 0 ? Color(1.0f, 1.0f, 1.0f) : groupColor(g));
                pPointShader->activate(Cam);
                glBegin(GL_POINTS);
                glVertex3f(pivots[g].X, pivots[g].Y, pivots[g].Z);
                glEnd();
            }
        }
    }
    pPointShader->pointSize(5.0f);

    if (showSkeleton) {
        std::vector<Vector> bones;
        m_Mocap.skeletonSegments(bones);
        if (!bones.empty()) {
            // The bones use the constant shader: the point shader's fragment stage keeps only a round
            // dot around gl_PointCoord, which is undefined for lines, so it would discard them.
            const Color meshColor = pConstShader->color();  // the flat and wireframe passes use it too
            pConstShader->modelTransform(identity);
            pConstShader->color(Color(0.85f, 0.85f, 0.85f));
            pConstShader->activate(Cam);
            glLineWidth(3.0f);
            glBegin(GL_LINES);
            for (const Vector& v : bones) glVertex3f(v.X, v.Y, v.Z);
            glEnd();
            glLineWidth(1.0f);
            pConstShader->color(meshColor);
            pPointShader->pointSize(6.0f);
            pPointShader->color(Color(1.0f, 1.0f, 1.0f));
            pPointShader->activate(Cam);
            glBegin(GL_POINTS);
            for (const Vector& v : bones) glVertex3f(v.X, v.Y, v.Z);
            glEnd();
            pPointShader->pointSize(5.0f);
        }
    }
    glEnable(GL_DEPTH_TEST);
}

void Application::performBoxSelection() {
    selectedIndices.clear();

    const float minX = std::min(LeftDragBoxStart.x, LeftDragBoxEnd.x);
    const float maxX = std::max(LeftDragBoxStart.x, LeftDragBoxEnd.x);
    const float minY = std::min(LeftDragBoxStart.y, LeftDragBoxEnd.y);
    const float maxY = std::max(LeftDragBoxStart.y, LeftDragBoxEnd.y);

    for (DeformableModel* model : Models) {
        if (!model) continue;

        const Eigen::Matrix4f mvp =
            (Cam.getProjectionMatrix() * Cam.getViewMatrix() * model->transform()).toEigenMatrix();

        const Eigen::MatrixXf& V = model->getVertexPositions(); // N x 3
        const int N = (int)V.rows();
        if (N == 0) continue;

        // Nx4 clip = [V 1] * MVP^T
        Eigen::MatrixXf clip = V.rowwise().homogeneous() * mvp.transpose();
        Eigen::ArrayXf w = clip.col(3).array();

        // Avoid divide-by-zero and also ignore vertices behind camera
        Eigen::Array<bool, Eigen::Dynamic, 1> valid = (w.abs() > 1e-8f) && (w > 0.0f);

        Eigen::ArrayXf ndcX = clip.col(0).array() / w;
        Eigen::ArrayXf ndcY = clip.col(1).array() / w;

        Eigen::ArrayXf screenX = (ndcX + 1.0f) * 0.5f * (float)windowWidth;
        Eigen::ArrayXf screenY = (1.0f - ndcY) * 0.5f * (float)windowHeight;

        //inside-box test
        Eigen::Array<bool, Eigen::Dynamic, 1> inside =
            valid &&
            (screenX >= minX) && (screenX <= maxX) &&
            (screenY >= minY) && (screenY <= maxY);

        selectedIndices.reserve(N / 16); // cheap guess to reduce reallocs

        //collect selected indices
        for (int i = 0; i < N; ++i) {
            if (inside(i)) selectedIndices.push_back(i);
        }

        // A binding tool edits the binding and stays on for the next box; the gizmo's sets are untouched.
        if (m_BindingTool != BindingTool::None) {
            if (model != this->model()) continue;  // the binding belongs to the first model
            switch (m_BindingTool) {
                case BindingTool::Assign: m_Mocap.assignVertices(m_PaintGroup, selectedIndices); break;
                case BindingTool::Lock: m_Mocap.lockVertices(selectedIndices); break;
                case BindingTool::Release: m_Mocap.releaseVertices(selectedIndices); break;
                case BindingTool::Pivot:
                    m_Mocap.setGroupPivot(m_PaintGroup, selectedIndices);
                    m_BindingTool = BindingTool::None;  // a pivot takes one box
                    break;
                case BindingTool::None: break;
            }
            continue;
        }

        // Apply the selection change once for the whole box (the solver re-factorizes lazily)
        switch (vertexSelectionMode) {
            case MOVABLE:
                model->setVerticesMovable(selectedIndices);
                break;
            case LOCKED:
                model->setVerticesLocked(selectedIndices);
                break;
            case DESELECT:
                model->deselectVertices(selectedIndices);
                break;
            case NOSELECTION:
                break;
        }

        // The gizmo sits at the centre of the movable vertices
        const std::vector<int>& movable = model->getMovableIndices();
        if (!movable.empty()) {
            Vector center(0,0,0);
            for (int idx : movable) center += model->getVertex(idx);
            center = center * (1.0f / (float)movable.size());
            gizmo.setPosition(center);
        }

        vertexSelectionMode = NOSELECTION;
    }
}