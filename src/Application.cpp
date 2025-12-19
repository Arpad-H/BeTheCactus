//
// Created by Arpad on 12/4/2025.
//
#include <GL/glew.h>

#include "Application.h"

#include <cassert>
#include <math.h>

#include "LinePlaneModel.h"
#include "Shaders/PhongShader.h"
#include "ARAPModel.h"
#include "UIManager.h"
#include "Shaders/ConstantShader.h"
#define ASSET_DIRECTORY "../assets/"

static float toRad(float deg) { return deg * M_PI / 180.0f; }

static bool intersectRayPlane(
    const Ray& ray,
    const Vector& planePoint,
    const Vector& planeNormal,
    Vector& outPos)
{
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

    pModel = new ARAPModel(ASSET_DIRECTORY "cactus.obj", false, Vector(5, 5, 5));
    pModel->shader(pPhongShader, true);
    Models.push_back(pModel);

    Cam.clickModel = [this](const Ray &r) {
        if (Models.size() < 2) return;

        auto it = Models.begin();
        std::advance(it, 1); 
        BaseModel* baseModel = *it;
        ARAPModel* model = dynamic_cast<ARAPModel*>(baseModel);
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
                model->moveVertexTo(m_SelectedVertexIndex, targetPos);
                m_SelectedVertexPos = targetPos;

                std::cout << "Moved vertex " << m_SelectedVertexIndex
                        << " to " << targetPos.X << ", "
                        << targetPos.Y << ", " << targetPos.Z << std::endl;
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
}

void Application::draw() {
    // 1. clear screen
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);


    //First Pass for shaded model
    if (shadingModel == FLAT || shadingModel == SHADED) {
        for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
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

void Application::resetARAPModel()
{
    if (Models.size() < 2) return;

    auto it = Models.begin();
    std::advance(it, 1);
    BaseModel* baseModel = *it;

    if (auto* arap = dynamic_cast<ARAPModel*>(baseModel)) {
        arap->resetVertices();
        m_HasSelectedVertex   = false;
        m_SelectedVertexIndex = -1;
    }
}
