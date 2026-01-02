//
// Created by Arpad on 12/4/2025.
//
#include <GL/glew.h>

#include "Application.h"

#include <cassert>
#include <math.h>
#include "Matrix.h"
#include "LinePlaneModel.h"
#include "Shaders/PhongShader.h"
#include "ARAPModel.h"
#include "EigenARAPModel.h"
#include "UIManager.h"
#include "Shaders/ConstantShader.h"
#define ASSET_DIRECTORY "../assets/"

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


Application::Application(GLFWwindow *pWin)
    : pWindow(pWin),
      Cam(pWin),
      m_SelectedVertexIndex(-1),
      m_HasSelectedVertex(false) {
    pConstShader = new ConstantShader();
    pConstShader->color(Color(1, 1, 1));
    pPhongShader = new PhongShader();
    pPointShader = new PointShader();

    int width, height;
    glfwGetWindowSize(pWindow, &width, &height);

    BaseModel *pModel;
    pModel = new LinePlaneModel(10, 10, 10, 10);
    pModel->shader(pConstShader);
    Models.push_back(pModel);

    pModel = new EigenARAPModel(ASSET_DIRECTORY "cactus.obj", false, Vector(5, 5, 5));
    pModel->shader(pPhongShader, true);
    Models.push_back(pModel);

    Cam.clickModel = [this](const Ray &r) {
        if (Models.size() < 2) return;

        auto it = Models.begin();
        std::advance(it, 1);
        BaseModel* baseModel = *it;
        EigenARAPModel* model = dynamic_cast<EigenARAPModel*>(baseModel);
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
    Cam.update();

    // left click down
    if (glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
        double mx, my;
        glfwGetCursorPos(pWindow, &mx, &my);
        if (!isSelecting) {
            boxStart = ImVec2((float) mx, (float) my);
            boxEnd = boxStart;
            isSelecting = true;
        } else {
            boxEnd = ImVec2((float) mx, (float) my);
        }
    }
    // left click up
    if (glfwGetMouseButton(pWindow, GLFW_MOUSE_BUTTON_LEFT) == GLFW_RELEASE) {
        isSelecting = false;
    }

    if (isSelecting) {
        uiManager->drawSelectionBox(boxStart, boxEnd);
    }
}


void Application::draw() {
    // 1. clear screen
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);


    //First Pass for shaded model
    if (shadingModel == FLAT || shadingModel == SHADED) {
        for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
            (*it)->shader(
                shadingModel == FLAT ? static_cast<BaseShader *>(pConstShader)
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
            (*it)->shader(pPointShader);
            (*it)->draw(Cam, GL_POINTS);
        }
    }

    if (Models.size() >= 2) {
        auto it = Models.begin();
        std::advance(it, 1);
        EigenARAPModel* model = dynamic_cast<EigenARAPModel*>(*it);
        if (model) {
            const std::vector<int>& anchors = model->getSelectedIndices();
            if (!anchors.empty()) {
                pConstShader->color(Color(0, 0, 1));
                Engine::Matrix identity;
                identity.identity();
                pConstShader->modelTransform(identity);
                pConstShader->activate(Cam);

                static GLuint vao = 0;
                static GLuint vbo = 0;
                if (vao == 0) {
                    glGenVertexArrays(1, &vao);
                    glGenBuffers(1, &vbo);
                    glBindVertexArray(vao);
                    glBindBuffer(GL_ARRAY_BUFFER, vbo);
                    glBufferData(GL_ARRAY_BUFFER, 0, NULL, GL_DYNAMIC_DRAW);
                    glEnableVertexAttribArray(0);
                    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), 0);
                    glBindVertexArray(0);
                }

                std::vector<float> points;
                points.reserve(anchors.size() * 3);
                for (int idx : anchors) {
                    Vector pos = model->getVertex(idx);
                    points.push_back(pos.X);
                    points.push_back(pos.Y);
                    points.push_back(pos.Z);
                }

                glBindBuffer(GL_ARRAY_BUFFER, vbo);
                glBufferData(GL_ARRAY_BUFFER, points.size() * sizeof(float), points.data(), GL_DYNAMIC_DRAW);
                glBindBuffer(GL_ARRAY_BUFFER, 0);

                glBindVertexArray(vao);
                glDisable(GL_PROGRAM_POINT_SIZE);
                glPointSize(10.0f);
                glDrawArrays(GL_POINTS, 0, anchors.size());
                glEnable(GL_PROGRAM_POINT_SIZE);
                glPointSize(1.0f);
                glBindVertexArray(0);

                pConstShader->deactivate();
                pConstShader->color(Color(1, 1, 1));
            }
        }
    }

    uiManager->showHUD(deltaTime);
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
    BaseModel *baseModel = *it;

    if (auto *arap = dynamic_cast<ARAPModel *>(baseModel)) {
        arap->resetVertices();
        m_HasSelectedVertex = false;
        m_SelectedVertexIndex = -1;
    }
}

void Application::performSelection(Model &model, Camera &cam) {
    Engine::Matrix MVP = cam.getProjectionMatrix() * cam.getViewMatrix() * model.transform();

    // float minX = std::min(boxStart.X, boxEnd.X);
    // float maxX = std::max(boxStart.X, boxEnd.X);
    // float minY = std::min(boxStart.Y, boxEnd.Y);
    // float maxY = std::max(boxStart.Y, boxEnd.Y);

    // for (int i = 0; i < model.vertexCount; ++i) {
    //     glm::vec3 worldPos = model.vertices[i].position;
    //     glm::vec4 clipSpace = MVP * glm::vec4(worldPos, 1.0f);
    //
    //     // 1. Perspective Divide (to Normalized Device Coordinates -1 to 1)
    //     glm::vec3 ndc = glm::vec3(clipSpace) / clipSpace.w;
    //
    //     // 2. Convert NDC to Screen Space (Pixels)
    //     float screenX = (ndc.x + 1.0f) * 0.5f * windowWidth;
    //     float screenY = (1.0f - ndc.y) * 0.5f * windowHeight; // Flip Y for screen coords
    //
    //     // 3. Check if inside the box
    //     if (screenX >= minX && screenX <= maxX && screenY >= minY && screenY <= maxY) {
    //         // This vertex is selected!
    //         selectedIndices.push_back(i);
    //     }
    // }
}
