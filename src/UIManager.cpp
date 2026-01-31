//
// Created by quint on 12/14/2025.
//

#include "UIManager.h"

#include <algorithm>
#include <filesystem>

#include "Texture.h"


UIManager::UIManager() {
    const Texture *shadedViewButtonTex = Texture::LoadShared(ASSET_DIRECTORY "shadedView.png");
    shadedIconID = (intptr_t) shadedViewButtonTex->getTextureID();
    const Texture *wireframeViewButtonTex = Texture::LoadShared(ASSET_DIRECTORY "showWireframe.png");
    showWireframeIconID = (intptr_t) wireframeViewButtonTex->getTextureID();
    const Texture *flatShadedButtonTex = Texture::LoadShared(ASSET_DIRECTORY "flatShaded.png");
    flatShadedIconID = (intptr_t) flatShadedButtonTex->getTextureID();
    const Texture *showVertsButtonTex = Texture::LoadShared(ASSET_DIRECTORY "showVertex.png");
    showVertexIconID = (intptr_t) showVertsButtonTex->getTextureID();
    const Texture *noShadingButtonTex = Texture::LoadShared(ASSET_DIRECTORY "closedEye.png");
    noShadingIconID = (intptr_t) noShadingButtonTex->getTextureID();

    scanAssetDirectory();
}

UIManager::~UIManager() {
}

void UIManager::scanAssetDirectory() {
    g_ObjFiles.clear();

    for (const auto &entry: std::filesystem::directory_iterator(ASSET_DIRECTORY)) {
        if (entry.is_regular_file() && entry.path().extension() == ".obj") {
            g_ObjFiles.push_back(entry.path().filename().string());
        }
    }
}

void UIManager::showModelSelection() {
    ImGui::Begin("Model Selection");
    static int selectedIndex = -1;

    const char *preview =
            (selectedIndex >= 0 && selectedIndex < (int) g_ObjFiles.size())
                ? g_ObjFiles[selectedIndex].c_str()
                : "Select model";

    if (ImGui::BeginCombo("Model", preview)) {
        for (int i = 0; i < g_ObjFiles.size(); ++i) {
            bool selected = (selectedIndex == i);
            if (ImGui::Selectable(g_ObjFiles[i].c_str(), selected)) {
                selectedIndex = i;

                std::string fullPath = std::string(ASSET_DIRECTORY) + g_ObjFiles[i];
                application->loadModel(fullPath);
            }

            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }

    static ARAP_Model selectedARAPModel = STANDARD;
    const char* ARAP_ModelNames[] = {
        "SR",
        "Eigen",
        "AE",
        "Standard"
    };

    const char* arapPreview = ARAP_ModelNames[selectedARAPModel];

    if (ImGui::BeginCombo("ARAP Model", arapPreview))
    {
        for (int i = 0; i < IM_ARRAYSIZE(ARAP_ModelNames); ++i)
        {
            bool selected = (selectedARAPModel == i);
            if (ImGui::Selectable(ARAP_ModelNames[i], selected))
            {
                selectedARAPModel = static_cast<ARAP_Model>(i);
                application->setARAPModel(selectedARAPModel);
            }

            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }


    ImGui::End();
}

void UIManager::showSceneStats() {
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(width, height));
    ImGui::Begin("SceneStats", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_AlwaysAutoResize |
                 ImGuiWindowFlags_NoFocusOnAppearing);

    ImGui::Text("fps: %d", (int) avgFPS);
    ImGui::End();
}

void UIManager::showShadingMenu() {
    ImGui::Begin("Shading Model");

    if (ImGui::ImageButton("noShading", noShadingIconID, {32, 32})) {
        application->setShadingModel(NONE);
        //  application->showWireframe(false);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("No Shading (hidden)");

    ImGui::SameLine();

    if (ImGui::ImageButton("shaded", shadedIconID, {32, 32})) {
        application->setShadingModel(SHADED);
        //  application->showWireframe(false);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("shaded");

    ImGui::SameLine();

    if (ImGui::ImageButton("showWireframe", showWireframeIconID, {32, 32})) {
        //application->setShadingModel(NONE);
        application->toggleWireframe();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Toggle Wireframe");

    ImGui::SameLine();

    if (ImGui::ImageButton("flatShaded", flatShadedIconID, {32, 32})) {
        application->setShadingModel(FLAT);
        // application->showWireframe(false);
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("flatShaded");

    ImGui::SameLine();

    if (ImGui::ImageButton("showVertex", showVertexIconID, {32, 32})) {
        application->toggleVertices();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Toggle Vertexes");


    ImGui::End();
}

void UIManager::showVertexMarkingMenu() {
    ImGui::Begin("Mark Vertex Actions");

    if (ImGui::Button("Movable")) {
        application->setVertexSelectionMode(MOVABLE);
    }

    if (ImGui::Button("Fixed")) {
        application->setVertexSelectionMode(LOCKED);
    }

    if (ImGui::Button("Deselect")) {
        application->setVertexSelectionMode(DESELECT);
    }

    ImGui::End();
}

void UIManager::showHUD(float dtime) {
    time += dtime;
    ticks++;
    if (time > 1.0f) {
        avgFPS = 1 / (time / ticks);
        time = 0;
        ticks = 0;
    }
    showSceneStats();
    showShadingMenu();
    showVertexMarkingMenu();
    showModelSelection();
}

void UIManager::drawVertexMarkingOverlayGuide(VertexSelectionMode selectionMode) {
    Color color;
    switch (selectionMode) {
        case NOSELECTION:
            return;
        case MOVABLE:
            color = Color(0.0f, 1.0f, 0.0f); // Green
            break;
        case LOCKED:
            color = Color(1.0f, 0.0f, 0.0f); // Red
            break;
        case DESELECT:
            color = Color(1.0f, 1.0f, 0.0f); // Yellow
            break;
    }
    ImDrawList *draw_list = ImGui::GetForegroundDrawList();
    ImGuiIO &io = ImGui::GetIO();
    float thickness = (io.DisplaySize.x + io.DisplaySize.y) / 2.0f * 0.015f;
    draw_list->AddRect(
        ImVec2(0, 0),
        ImVec2(io.DisplaySize.x, io.DisplaySize.y),
        IM_COL32(color.R *255, color.G *255, color.B *255, 100), // color with alpha
        0.0f, // rounding
        0, // flags
        thickness // thickness
    );
}

void UIManager::update(float dtime) {
}


void UIManager::setWindowSize(int w, int h) {
    this->width = w;
    this->height = h;
}

void UIManager::drawSelectionBox(ImVec2 pos1, ImVec2 pos2) {
    ImDrawList *draw_list = ImGui::GetForegroundDrawList();
    draw_list->AddRect(pos1, pos2, IM_COL32(255, 165, 0, 255), 0.0f, 0, 2.0f);
}

void UIManager::scaleImage(float maxWidth, float maxHeight, int &scaledWidth, int &scaledHeight) {
    float scaleWidth = maxWidth / width;
    float scaleHeight = maxHeight / height;

    // Choose the smaller scale factor to maintain aspect ratio
    float scaleFactor = std::min(scaleWidth, scaleHeight);

    scaledWidth = (int) (width * scaleFactor);
    scaledHeight = (int) (height * scaleFactor);
}
