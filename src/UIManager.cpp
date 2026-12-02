
#include "UIManager.h"

#include <algorithm>
#include <filesystem>

#include "Texture.h"
#include "AssetPath.h"


// Where the windows appear as long as there is no imgui.ini yet; without this ImGui stacks them all in
// one spot, barely wider than their labels. Height 0 = fit the contents.
static void firstRunLayout(float y) {
    ImGui::SetNextWindowPos(ImVec2(10, y), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(250, 0), ImGuiCond_FirstUseEver);
}

UIManager::UIManager() {
    const Texture *shadedViewButtonTex = Texture::LoadShared(assetPath("shadedView.png").c_str());
    shadedIconID = (intptr_t) shadedViewButtonTex->getTextureID();
    const Texture *wireframeViewButtonTex = Texture::LoadShared(assetPath("showWireframe.png").c_str());
    showWireframeIconID = (intptr_t) wireframeViewButtonTex->getTextureID();
    const Texture *flatShadedButtonTex = Texture::LoadShared(assetPath("flatShaded.png").c_str());
    flatShadedIconID = (intptr_t) flatShadedButtonTex->getTextureID();
    const Texture *showVertsButtonTex = Texture::LoadShared(assetPath("showVertex.png").c_str());
    showVertexIconID = (intptr_t) showVertsButtonTex->getTextureID();
    const Texture *noShadingButtonTex = Texture::LoadShared(assetPath("closedEye.png").c_str());
    noShadingIconID = (intptr_t) noShadingButtonTex->getTextureID();

    scanAssetDirectory();
}

UIManager::~UIManager() {
}

void UIManager::scanAssetDirectory() {
    g_ObjFiles.clear();

    for (const auto &entry: std::filesystem::directory_iterator(utf8ToPath(assetDir()))) {
        if (entry.is_regular_file() && entry.path().extension() == ".obj") {
            g_ObjFiles.push_back(pathToUtf8(entry.path().filename()));
        }
    }
}

void UIManager::showModelSelection() {
    firstRunLayout(40);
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

                std::string fullPath = assetPath(g_ObjFiles[i]);
                application->loadModel(fullPath);
            }

            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }

    const ARAP_Model selectedARAPModel = application->currentARAPModel();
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
                application->setARAPModel(static_cast<ARAP_Model>(i));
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
    ImGui::Begin("SceneStats", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_AlwaysAutoResize |
                 ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoInputs);  // only text: clicks go to the scene

    ImGui::Text("fps: %d", (int) avgFPS);
    ImGui::End();
}

void UIManager::showShadingMenu() {
    firstRunLayout(130);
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
    firstRunLayout(215);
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


void UIManager::drawSelectionBox(ImVec2 pos1, ImVec2 pos2) {
    ImDrawList *draw_list = ImGui::GetForegroundDrawList();
    draw_list->AddRect(pos1, pos2, IM_COL32(255, 165, 0, 255), 0.0f, 0, 2.0f);
}

