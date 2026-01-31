//
// Created by Arpad on 12/4/2025.
//
#include <GL/glew.h>

#include "Application.h"

#include <cassert>
#define _USE_MATH_DEFINES
#include <cmath>
#include <math.h>
#include "Matrix.h"
#include "LinePlaneModel.h"
#include "Shaders/PhongShader.h"
#include "ARAPModel.h"
#include "EigenARAPModel.h"
#include "AEARAPModel.h"
#include "SRARAPDeformer.h"

#include "TransformGizmo.h"

#include "UIManager.h"

#include "Shaders/ConstantShader.h"



static float toRad(float deg) { return deg * M_PI / 180.0f; }

static bool intersectRayPlane(
    const Ray &ray,
    const Vector &planePoint,
    const Vector &planeNormal,
    Vector &outPos) {
    float denom = planeNormal.dot(ray.direction);
    if (fabs(denom) < 1e-6f)
        return false;

    float t = planeNormal.dot(planePoint - ray.origin) / denom;
    if (t < 0.0f)
        return false;

    outPos = ray.origin + ray.direction * t;
    return true;
}


 Model * Application::loadModel(const std::string &string) {
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it)
        delete *it;

    Models.clear();
    objectPath = string;
    Model * pModel;
    switch (arapModel) {
        case SR:
            pModel = new SRARAPDeformer(string.c_str(), false, Vector(5, 5, 5));
            break;
        case EIGEN:
            pModel = new EigenARAPModel(string.c_str(), false, Vector(5, 5, 5));
            break;
        case AE:
            pModel = new AEARAPModel(string.c_str(), false, Vector(5, 5, 5));
            break;
        case STANDARD:
            pModel = new ARAPModel(string.c_str(), false, Vector(5, 5, 5));
            break;
    }
    pModel->shader(pPhongShader, true);
    Models.push_back(pModel);
    return pModel;
}
void Application::setARAPModel(ARAP_Model model) {
    arapModel = model;
    loadModel(objectPath);
}
Application::Application(GLFWwindow *pWin, std::string modelType)
    : pWindow(pWin),
      Cam(pWin),
      m_modelType(modelType),
      m_SelectedVertexIndex(-1),
      m_HasSelectedVertex(false) {
    pConstShader = new ConstantShader();
    pVertexColorShader = new VertexColorShader();
    pConstShader->color(Color(1, 1, 1));
    pPhongShader = new PhongShader();
    pPointShader = new PointShader();

    gizmo = TransformGizmo();

    glfwGetWindowSize(pWindow, &windowWidth, &windowHeight);

    if (m_modelType == "sr") {
        arapModel = SR;
    } else if (m_modelType == "eigen") {
        arapModel = EIGEN;
    } else if (m_modelType == "ae") {
        arapModel = AE;
    } else {
        arapModel = STANDARD;
    }
    loadModel(objectPath);

    Cam.clickModel = [this](const Ray &r) {
        if (Models.size() < 2) return;

        auto it = Models.begin();
        std::advance(it, 1);
        Model* model = *it;
        if (!model) return;

        if (!m_HasSelectedVertex) {
            int idx;
            Vector pos;
            if (model->pickVertex(r, 0.2f, idx, pos)) {
                model->clearSelection();
                model->selectVertex(idx);

                m_SelectedVertexIndex = idx;
                m_SelectedVertexPos   = pos;
                m_HasSelectedVertex   = true;

                model->updateMesh();
            }
        } else {
            Vector camDir = Cam.target() - Cam.position();
            camDir.normalize();

            Vector targetPos;
            if (intersectRayPlane(r, m_SelectedVertexPos, camDir, targetPos)) {
                model->deformWithARAP(m_SelectedVertexIndex, targetPos);
                m_SelectedVertexPos = targetPos;
            }

            model->clearSelection();
            m_HasSelectedVertex   = false;
            m_SelectedVertexIndex = -1;
        }
    };
Cam.dragModel = [this](const Ray& r1, const Ray& r2)
{
    auto it = Models.begin();
    std::advance(it, 1);
    auto *model = dynamic_cast<Model*>(*it);
    if (!model) return;

    model->dragVertex(r1, r2, 0.2f);
};

Cam.finishDraggingModel = [this]()
{
    auto it = Models.begin();
    std::advance(it, 1);
    auto *model = dynamic_cast<Model*>(*it);
    if (!model) return;

    model->finishDragging();
};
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

    gizmo.update(Cam);

    //Check Controll Inputs
    int currentLeftState = glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_LEFT);
    int currentRightState = glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_RIGHT);

    double mx, my;
    glfwGetCursorPos(pWindow, &mx, &my);
    ImVec2 mousePos((float) mx, (float) my);

    // LEFT PRESS
    if (currentLeftState == GLFW_PRESS && lastLeftState == GLFW_RELEASE) {

        if (gizmo.isHoveringAxis(Cam, mx, my)) {
            leftDragOwner = DragOwner::Gizmo;
            gizmo.beginDrag(Cam, mx, my);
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
                    Vector delta = gizmo.updateDrag(Cam, mx, my);
                    updateAndDeformModel(delta);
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
    if (currentRightState == GLFW_PRESS && lastRightState == GLFW_RELEASE) {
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
        if (isRightDragging) {
        } else {
            setVertexSelectionMode(NOSELECTION);
        }

        isRightSelecting = false;
        isRightDragging = false;
    }


    Cam.update(isRightDragging);
    lastLeftState = currentLeftState;
    lastRightState = currentRightState;
}

void Application::updateAndDeformModel(Vector targetPos) {
    auto it = Models.begin(); //TODO only one model for now.
    Model *model = *it;

    if (!model) return;
    const std::vector<int>& movable = model->getMovableIndices();
    if (movable.empty()) return;
    m_SelectedVertexIndex = movable.front();
    model->deformWithARAP(m_SelectedVertexIndex, targetPos);
    m_SelectedVertexPos = targetPos;

}

void Application::draw() {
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

    // Pass 2: Draw Selected/Handles
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
        //TODO we only use one model so the iteration when drawing is unnecesary
        auto *model = dynamic_cast<Model*>(*Models.begin());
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

    // draw ui stuff
    uiManager->showHUD(deltaTime);
    uiManager->drawVertexMarkingOverlayGuide(vertexSelectionMode);
    if (isLeftSelecting && isLeftDragging && leftDragOwner == DragOwner::SelectionBox) {
        uiManager->drawSelectionBox(LeftDragBoxStart, LeftDragBoxEnd);
    }

    const std::vector<int> &movable = (*Models.begin())->getMovableIndices();
    if (!movable.empty())    gizmo.draw(Cam);

    GLenum Error = glGetError();
    assert(Error == 0);
}

void Application::end() {
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it)
        delete *it;

    Models.clear();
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
}

void Application::toggleWireframe() {
    drawWireframe = !drawWireframe;
}

void Application::toggleVertices() {
    drawVertices = !drawVertices;
}

void Application::resetARAPModel() {
    if (Models.size() < 2) return;

    auto it = Models.begin();
    std::advance(it, 1);
    Model *model = *it;

    if (auto *arap = dynamic_cast<Model *>(model)) {
        arap->resetVertices();
        m_HasSelectedVertex = false;
        m_SelectedVertexIndex = -1;
    }
}



void Application::performBoxSelection() {
    selectedIndices.clear();
    // 1. Calculate the Selection Box Bounds once
    float minX = std::min(LeftDragBoxStart.x, LeftDragBoxEnd.x);
    float maxX = std::max(LeftDragBoxStart.x, LeftDragBoxEnd.x);
    float minY = std::min(LeftDragBoxStart.y, LeftDragBoxEnd.y);
    float maxY = std::max(LeftDragBoxStart.y, LeftDragBoxEnd.y);
    
    for (Model *model: Models) {
        if (!model) continue;

        // 2. Get the full transformation matrix as an Eigen::Matrix4f
        Eigen::Matrix4f mvp = (Cam.getProjectionMatrix() * Cam.getViewMatrix() * model->transform()).toEigenMatrix();

        // 3. Get all vertices as an N x 3 matrix from your ARAP model
        const Eigen::MatrixXf &V = model->getVertexPositions(); // N x 3
        int N = V.rows();

        // 4. Transform all vertices to Clip Space (N x 4)
        // [V 1] * MVP^T
        Eigen::MatrixXf V_homo = Eigen::MatrixXf::Ones(N, 4);
        V_homo.leftCols(3) = V;
        Eigen::MatrixXf clipSpace = (mvp * V_homo.transpose()).transpose();

        // 5. Compute NDC and Screen Coordinates for all vertices at once
        // We use .array() for element-wise division and scaling
        Eigen::ArrayXf ndcX = clipSpace.col(0).array() / clipSpace.col(3).array();
        Eigen::ArrayXf ndcY = clipSpace.col(1).array() / clipSpace.col(3).array();

        Eigen::ArrayXf screenX = (ndcX + 1.0f) * 0.5f * (float) windowWidth;
        Eigen::ArrayXf screenY = (1.0f - ndcY) * 0.5f * (float) windowHeight;

        // 6. Filter indices based on the box
        for (int i = 0; i < N; ++i) {
            if (screenX(i) >= minX && screenX(i) <= maxX &&
                screenY(i) >= minY && screenY(i) <= maxY) {
                selectedIndices.push_back(i);
            }
        }
      //  std::cout << selectedIndices.size() << std::endl;
        for (int i = 0; i < selectedIndices.size(); ++i) {
            switch (vertexSelectionMode) {
                case MOVABLE:
                    model->setVertexMovable(selectedIndices[i]);
                    model->selectVertex(selectedIndices[i]);
                    //TODO only selected index influences behavior now on model side. rest is visual for now
                    break;
                case LOCKED:
                    model->setVertexLocked(selectedIndices[i]);
                    break;
                case DESELECT:
                    //model->deselectVertex(selectedIndices[i]);
                    std::cout <<
                            "not implemented yet. the deselect method from the eigen model has not bee nconected to this"
                            << std::endl;
                    break;
                case NOSELECTION:
                    break;
            }
            model->updateMesh();
            // model->selectVertex(selectedIndices[i]);
        }
        if (!selectedIndices.empty()) {
            const std::vector<int> &movable = model->getMovableIndices();
            if (movable.empty()) return;

            Vector center = Vector(0, 0, 0);
            for (int idx: movable) {
                center += model->getVertex(idx);
            }
            center = center * (1 / (float) movable.size());
            gizmo.setPosition(center);
        }
        vertexSelectionMode = NOSELECTION; //reset to default
    }
}
