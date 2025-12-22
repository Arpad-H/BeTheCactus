//
// Created by Arpad on 12/4/2025.
//
#include <GL/glew.h>

#include "Application.h"

#include <cassert>
#include <math.h>

#include "LinePlaneModel.h"
#include "PhongShader.h"
#include "EigenARAPModel.h"
#define ASSET_DIRECTORY "../assets/"

static float toRad(float deg) { return deg * M_PI / 180.0f; }

Application::Application(GLFWwindow *pWin) : pWindow(pWin), Cam(pWin) {
    int width, height;
    glfwGetWindowSize(pWindow, &width, &height);

    BaseModel* pModel;
    pModel = new LinePlaneModel(10, 10, 10, 10);
    pModel->shader(new PhongShader(), true);
    Models.push_back( pModel );

    pModel = new EigenARAPModel(ASSET_DIRECTORY "bunny.obj", false, Vector(1,1,1));
    pModel->shader(new PhongShader(), true);
    Models.push_back(pModel);
    Cam.clickModel = [&](const Ray& r) {
        if (!Models.empty()) {
            auto it = Models.begin();
            std::advance(it, 1); 
            BaseModel* model = *it;
            int idx;
            Vector pos;
            if (model->pickVertex(r, 0.2f, idx, pos)) {
                //std::cout << "Picked vertex on general model" << std::endl;
                //make party or something similar
            } else
            {
                std::cout << "Ray missed on click" << std::endl;
            }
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
    time = 0;
}


void Application::update(float deltaTime) {
    time += deltaTime;
    //Check Controll Inputs

    updateGameObjects(deltaTime);
    Cam.update();
}

void Application::updateGameObjects(float deltaTime) {
    for (auto& model : Models)
    {
        model->update(deltaTime);
    }

}

void Application::draw() {
    // 1. clear screen
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

    // 2. setup shaders and draw models
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
        (*it)->draw(Cam);
    }

    GLenum Error = glGetError();
    assert(Error == 0);
}

void Application::drawOutlines() {
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it) {
        (*it)->draw(Cam);
    }

}

void Application::end() {
    for (ModelList::iterator it = Models.begin(); it != Models.end(); ++it)
        delete *it;

    Models.clear();
}
