//
// Created by quint on 12/14/2025.
//

#include "UIManager.h"

#include <algorithm>

#include "Texture.h"


UIManager::UIManager() {
    const Texture *shadedViewButtonTex = Texture::LoadShared(ASSET_DIRECTORY "Toggle-3.png");
    shadedIconID = (intptr_t) shadedViewButtonTex->getTextureID();
    const Texture *wireframeViewButtonTex = Texture::LoadShared(ASSET_DIRECTORY "Toggle.png");
    wireframeIconID = (intptr_t) wireframeViewButtonTex->getTextureID();
    const Texture *flatShadedButtonTex = Texture::LoadShared(ASSET_DIRECTORY "Toggle-1.png");
    flatShadedIconID = (intptr_t) flatShadedButtonTex->getTextureID();
    const Texture *WireframeShadedButtonTex = Texture::LoadShared(ASSET_DIRECTORY "Toggle-2.png");
    WireframeShadedIconID = (intptr_t) WireframeShadedButtonTex->getTextureID();
}

UIManager::~UIManager() {
}

void UIManager::showMainMenu() {
}

void UIManager::showHUD(float dtime) {
    time += dtime;
    ticks++;
    if (time > 1.0f) {
        avgFPS = 1 / (time / ticks);
        time = 0;
        ticks = 0;
    }
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(width, height));
    ImGui::Begin("HUD", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_AlwaysAutoResize |
                 ImGuiWindowFlags_NoFocusOnAppearing);

    ImGui::Text("fps: %d", (int) avgFPS);
    ImGui::End();

    int scaledWidth, scaledHeight;
    scaleImage(100, 100, scaledWidth, scaledHeight);

    ImGui::Begin("Shading Model");


    if (ImGui::ImageButton("shaded", shadedIconID, {32, 32})) {
        std::cout << "shaded";
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("shaded");

    ImGui::SameLine();

    if (ImGui::ImageButton("wireframe", wireframeIconID, {32, 32})) {
        std::cout << "wireframe";
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("wireframe");

    ImGui::SameLine();

    if (ImGui::ImageButton("flatShaded", flatShadedIconID, {32, 32})) {
        std::cout << "flatShaded";
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("flatShaded");

    ImGui::SameLine();

    if (ImGui::ImageButton("WireframeShaded", WireframeShadedIconID, {32, 32})) {
        std::cout << "WireframeShaded";
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("WireframeShaded");


    ImGui::End();
}

void UIManager::showPauseMenu() {
    /* ImGui::SetNextWindowPos(ImVec2(width / 2, height * 0.15));
     ImGui::SetNextWindowSize(ImVec2(1024 * 0.5, 268 * 0.5));
     ImGui::Begin("Pause", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoFocusOnAppearing);
     ImVec2 windowSize = ImGui::GetWindowSize();

     // Calculate position for the button to be centered
     ImVec2 textSize = ImGui::CalcTextSize("Continue");
     int elementPos = windowSize.x * 0.5 - textSize.x * 0.5f;
     ImGui::SetCursorPosX(elementPos);
     if (ImGui::Button("Continue"))
     {
         changeState(GameState::Paused);
     }
     ImGui::End();*/
}

void UIManager::update(float dtime) {
}


void UIManager::setWindowSize(int w, int h) {
    this->width = w;
    this->height = h;
}

void UIManager::scaleImage(float maxWidth, float maxHeight, int &scaledWidth, int &scaledHeight) {
    float scaleWidth = maxWidth / width;
    float scaleHeight = maxHeight / height;

    // Choose the smaller scale factor to maintain aspect ratio
    float scaleFactor = std::min(scaleWidth, scaleHeight);

    scaledWidth = (int) (width * scaleFactor);
    scaledHeight = (int) (height * scaleFactor);
}
