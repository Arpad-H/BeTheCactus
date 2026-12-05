
#include "UIManager.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <system_error>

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

    // Motion clips are listed from assets/mocap/ if that folder exists (mocopi writes ".BVH").
    m_BvhFiles.clear();
    std::error_code ec;
    for (const auto &entry: std::filesystem::directory_iterator(utf8ToPath(assetPath("mocap")), ec)) {
        std::string extension = pathToUtf8(entry.path().extension());
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (entry.is_regular_file(ec) && extension == ".bvh") m_BvhFiles.push_back(pathToUtf8(entry.path().filename()));
    }
    std::sort(m_BvhFiles.begin(), m_BvhFiles.end());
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
    ImGui::BeginDisabled(application->mocap().active());  // the binding owns the constraints then

    if (ImGui::Button("Movable")) {
        application->setVertexSelectionMode(MOVABLE);
    }

    if (ImGui::Button("Fixed")) {
        application->setVertexSelectionMode(LOCKED);
    }

    if (ImGui::Button("Deselect")) {
        application->setVertexSelectionMode(DESELECT);
    }

    ImGui::EndDisabled();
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
    showMocapWindow();
}

void UIManager::showMocapWindow() {
    ImGui::SetNextWindowPos(ImVec2(10, 300), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(340, 0), ImGuiCond_FirstUseEver);
    ImGui::Begin("Motion capture");
    MocapDriver &mocap = application->mocap();
    auto report = [this](const std::string &message, bool isError) {
        m_MocapMessage = message;
        m_MocapMessageIsError = isError;
    };
    auto loadClip = [&](const std::string &path) {
        std::string error;
        const bool wasActive = mocap.active();
        if (!mocap.loadClip(path, error)) {
            report("Cannot read " + pathToUtf8(utf8ToPath(path).filename()) + ": " + error, true);
            return;
        }
        std::snprintf(m_ClipPath, sizeof m_ClipPath, "%s", path.c_str());
        report("Loaded " + pathToUtf8(utf8ToPath(path).filename()), false);
        if (!wasActive && mocap.ready()) application->setMocapActive(true);
    };

    // ---- clip
    ImGui::SeparatorText("Clip");
    if (mocap.hasClip()) {
        const BvhClip &clip = *mocap.clip();
        ImGui::TextWrapped("%s: %d joints, %d frames at %.0f fps (%.1f s)",
                           pathToUtf8(utf8ToPath(mocap.clipPath()).filename()).c_str(), clip.skeleton().size(),
                           clip.frameCount(), 1.0 / clip.frameTime(), clip.duration());
    } else {
        ImGui::TextDisabled("No clip loaded");
    }
    if (!m_BvhFiles.empty() && ImGui::BeginCombo("assets/mocap", "Choose a clip")) {
        for (const std::string &file: m_BvhFiles)
            if (ImGui::Selectable(file.c_str())) loadClip(assetPath("mocap/" + file));
        ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(-60);
    ImGui::InputTextWithHint("##clip", "path to a .bvh file", m_ClipPath, sizeof m_ClipPath);
    ImGui::SameLine();
    if (ImGui::Button("Load##clip") && m_ClipPath[0] != '\0') loadClip(m_ClipPath);

    bool active = mocap.active();
    ImGui::BeginDisabled(!active && !mocap.ready());
    if (ImGui::Checkbox("Drive the mesh", &active)) application->setMocapActive(active);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("The binding's vertex groups follow the clip; the gizmo and the box selection are off.");

    // ---- player
    if (mocap.hasClip()) {
        BvhPlayer &player = mocap.player();
        const BvhClip &clip = *mocap.clip();
        if (ImGui::Button(player.playing() ? "Pause" : "Play", ImVec2(60, 0))) {
            if (player.playing()) player.pause();
            else player.play();
        }
        ImGui::SameLine();
        bool loop = player.loop();
        if (ImGui::Checkbox("Loop", &loop)) player.setLoop(loop);
        ImGui::SameLine();
        ImGui::Text("%.1f / %.1f s", player.time(), clip.duration());
        int frame = std::max(player.frame(), 0);
        if (ImGui::SliderInt("Frame", &frame, 0, clip.frameCount() - 1)) player.seek(frame);
        if (ImGui::Button("Calibrate")) mocap.calibrate();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Use the pose shown now as the reference pose: in that pose the mesh has its rest shape.\n"
                              "Loading a clip uses its first frame.");
    }

    // ---- solver
    ImGui::SeparatorText("Solver");
    int iterations = mocap.iterationsPerFrame();
    if (ImGui::SliderInt("Iterations / frame", &iterations, 1, 50)) mocap.setIterationsPerFrame(iterations);
    if (mocap.active() && application->model()) {
        const DeformableModel::SolveStats &stats = application->model()->lastSolveStats();
        ImGui::Text("Last solve: %.2f ms", stats.setupMs + stats.iterateMs);
    }

    // ---- mapping
    const MocapBinding &binding = mocap.binding();
    ImGui::SeparatorText("Mapping");
    int mapping = binding.mapping == MocapMapping::Mirror ? 0 : 1;
    bool mappingChanged = ImGui::RadioButton("Mirror", &mapping, 0);
    ImGui::SameLine();
    mappingChanged |= ImGui::RadioButton("Anatomical", &mapping, 1);
    if (mappingChanged) mocap.setMapping(mapping == 0 ? MocapMapping::Mirror : MocapMapping::Anatomical);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Mirror: your left hand moves the part on the left of the screen.\n"
                          "Anatomical: it moves the mesh's own left side, on the right of the screen.");
    bool ignoreTurns = binding.ignoreTurns;
    if (ImGui::Checkbox("Ignore body turns", &ignoreTurns)) mocap.setIgnoreTurns(ignoreTurns);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Measure the motion in the body's own frame, so turning around does not swing the mesh.");
    float scale = binding.scale;
    if (ImGui::SliderFloat("Scale", &scale, 0.1f, 3.0f, "%.2f")) mocap.setScale(scale);
    if (mocap.hasClip()) {
        ImGui::TextDisabled("Motion scale %.4f", mocap.motionScale());
        ImGui::TextDisabled("%s", mocap.axesDescription().c_str());
    }

    // ---- binding
    ImGui::SeparatorText("Binding");
    ImGui::Text("Locked: %zu vertices", binding.locked.size());
    for (int g = 0; g < static_cast<int>(binding.groups.size()); ++g) {
        const BindingGroup &group = binding.groups[g];
        const Color c = Application::groupColor(g);
        ImGui::PushID(g);
        ImGui::ColorButton("##colour", ImVec4(c.R, c.G, c.B, 1.0f), ImGuiColorEditFlags_NoTooltip, ImVec2(14, 14));
        ImGui::SameLine();
        ImGui::Text("%s: %zu vertices", group.joint.c_str(), group.vertices.size());
        ImGui::SameLine(250);
        bool rotate = group.mode == GroupMode::Rotate;
        if (ImGui::Checkbox("rotate", &rotate)) mocap.setGroupMode(g, rotate ? GroupMode::Rotate : GroupMode::Move);
        ImGui::PopID();
    }
    if (ImGui::Button("Automatic")) {
        mocap.useAutoBinding();
        report("Automatic binding", false);
    }
    if (m_BindingPath[0] == '\0') std::snprintf(m_BindingPath, sizeof m_BindingPath, "%s", mocap.defaultBindingPath().c_str());
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("##binding", m_BindingPath, sizeof m_BindingPath);
    if (ImGui::Button("Save")) {
        std::string error;
        if (mocap.saveBinding(m_BindingPath, error)) report("Saved the binding", false);
        else report("Cannot save the binding: " + error, true);
    }
    ImGui::SameLine();
    if (ImGui::Button("Load##binding")) {
        std::string error;
        if (mocap.loadBinding(m_BindingPath, error)) report("Loaded the binding", false);
        else report("Cannot load the binding: " + error, true);
    }
    ImGui::Checkbox("Show skeleton", &application->showSkeleton);
    ImGui::SameLine();
    ImGui::Checkbox("Show groups", &application->showGroups);

    for (const std::string &warning: mocap.warnings()) ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "%s", warning.c_str());
    if (!m_MocapMessage.empty())
        ImGui::TextColored(m_MocapMessageIsError ? ImVec4(1.0f, 0.35f, 0.35f, 1.0f) : ImVec4(0.5f, 0.9f, 0.5f, 1.0f), "%s",
                           m_MocapMessage.c_str());
    ImGui::End();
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

