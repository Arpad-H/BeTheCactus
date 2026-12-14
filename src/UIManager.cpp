
#include "UIManager.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <system_error>

#include "Texture.h"
#include "AssetPath.h"
#include "MocopiReceiver.h"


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
    scanLevels();
    scanStudies();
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
    // Characters (meshes with a saved binding next to them) live in assets/characters/; --eval does not
    // look there.
    std::vector<std::string> characters;
    std::error_code characterError;
    for (const auto &entry: std::filesystem::directory_iterator(utf8ToPath(assetPath("characters")), characterError)) {
        if (entry.is_regular_file(characterError) && entry.path().extension() == ".obj")
            characters.push_back("characters/" + pathToUtf8(entry.path().filename()));
    }
    std::sort(characters.begin(), characters.end());
    g_ObjFiles.insert(g_ObjFiles.end(), characters.begin(), characters.end());

    // Motion clips are listed from assets/mocap/ if that folder exists (mocopi writes ".BVH"), with
    // recorded streams (.mcap).
    m_ClipFiles.clear();
    std::error_code ec;
    for (const auto &entry: std::filesystem::directory_iterator(utf8ToPath(assetPath("mocap")), ec)) {
        std::string extension = pathToUtf8(entry.path().extension());
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (entry.is_regular_file(ec) && (extension == ".bvh" || extension == ".mcap"))
            m_ClipFiles.push_back(pathToUtf8(entry.path().filename()));
    }
    std::sort(m_ClipFiles.begin(), m_ClipFiles.end());
}

void UIManager::showModelSelection() {
    firstRunLayout(30);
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
        "libigl",
        "LBS"
    };

    const char* arapPreview = ARAP_ModelNames[selectedARAPModel];

    if (ImGui::BeginCombo("Deformer", arapPreview))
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
    else if (ImGui::IsItemHovered())
        ImGui::SetTooltip("SR, Eigen, AE and libigl are variants of ARAP. LBS is linear blend skinning,\n"
                          "the baseline to compare them with. The binding and the motion stay the same.");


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
    firstRunLayout(111);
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
    firstRunLayout(188);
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
    if (application->study()) {
        showStudy();
        return;
    }
    showSceneStats();
    if (application->game().phase() != WallGame::Phase::Off) {  // the game's own picture: nothing to edit
        const ImVec2 size = ImGui::GetIO().DisplaySize;
        m_GameOverlay.draw(application->game(), application->mocap(), size.x, size.y, application->showPlayer);
        showGameWindow();
        ImGui::SetNextFrameWantCaptureMouse(true);  // the mouse must not move the normal view's camera meanwhile
        return;
    }
    showShadingMenu();
    showVertexMarkingMenu();
    showModelSelection();
    showMocapWindow();
    showGameWindow();
}

void UIManager::scanLevels() {
    const std::string chosen = m_Level < static_cast<int>(m_Levels.size()) ? m_Levels[m_Level].path : std::string();
    m_Levels.clear();
    m_Level = 0;
    for (const std::string &path: levelFiles()) {
        LevelFile file;
        file.path = path;
        file.level.load(path, file.error);
        m_Levels.push_back(std::move(file));
    }
    // first the levels that come with the clip: they need no live player
    std::stable_partition(m_Levels.begin(), m_Levels.end(), [](const LevelFile &file) {
        return file.error.empty() && file.level.timing == WallLevel::Timing::Clip;
    });
    selectLevel(chosen);
}

void UIManager::selectLevel(const std::string &path) {
    for (int i = 0; i < static_cast<int>(m_Levels.size()); ++i)
        if (m_Levels[i].path == path) m_Level = i;
}

void UIManager::playLevel(const std::string &path) {
    m_GameError.clear();
    if (!application->startGame(path, m_GameError) && m_GameError.empty()) m_GameError = "unknown problem";
}

// It goes back there when the main window's width has changed since it was drawn last ('lastWidth'), so that it
// does not end up in front of the character or outside.
void UIManager::placeAtRightEdge(float &lastWidth) {
    const float width = ImGui::GetIO().DisplaySize.x;  // 0 while minimized
    const bool resized = width > 0.0f && lastWidth > 0.0f && width != lastWidth;
    if (width > 0.0f) lastWidth = width;
    ImGui::SetNextWindowPos(ImVec2(width - 10, 10), resized ? ImGuiCond_Always : ImGuiCond_FirstUseEver, ImVec2(1, 0));
    ImGui::SetNextWindowSizeConstraints(ImVec2(300, 0), ImVec2(300, FLT_MAX));
}

void UIManager::showGameWindow() {
    const WallGame &game = application->game();
    const bool on = game.phase() != WallGame::Phase::Off;
    placeAtRightEdge(m_GameWindowWidth);
    ImGui::Begin("Wall game", nullptr, ImGuiWindowFlags_AlwaysAutoResize);

    if (!on) {
        if (m_Levels.empty()) ImGui::TextDisabled("No levels in assets/levels");
        auto label = [](const LevelFile &file) {
            return file.error.empty() ? file.level.name : pathToUtf8(utf8ToPath(file.path).filename()) + " (cannot be read)";
        };
        ImGui::SetNextItemWidth(-1);
        if (!m_Levels.empty() && ImGui::BeginCombo("##level", label(m_Levels[m_Level]).c_str())) {
            if (ImGui::IsWindowAppearing()) scanLevels();  // files may have changed
            for (int i = 0; i < static_cast<int>(m_Levels.size()); ++i) {
                ImGui::PushID(i);
                if (ImGui::Selectable(label(m_Levels[i]).c_str(), i == m_Level)) {
                    m_Level = i;
                    m_GameError.clear();
                }
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        const LevelFile *file = m_Levels.empty() ? nullptr : &m_Levels[m_Level];
        if (file && file->error.empty()) {
            const WallLevel &level = file->level;
            ImGui::TextWrapped(level.timing == WallLevel::Timing::Clip
                                   ? "%zu walls that come with the clip: each arrives at the frame its hole was made from."
                                   : "%zu walls for a live player, one after the other. The clip does not follow them.",
                               level.walls.size());
            ImGui::TextWrapped("A wall is passed from fit %.0f %% and fill %.0f %%.", level.pass, level.fill);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Every part of the character (what one joint drives, and the body) counts on its own.\n"
                                  "Fit: the share of the part that is inside the hole. The worst part decides.\n"
                                  "Fill: the share of the part's place in the hole that the character covers.");
        } else if (file) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.35f, 0.35f, 1.0f));
            ImGui::TextWrapped("%s", file->error.c_str());
            ImGui::PopStyleColor();
        }
        ImGui::BeginDisabled(!file || !file->error.empty());
        if (ImGui::Button("Play##game", ImVec2(80, 0))) playLevel(std::string(file->path));
        ImGui::EndDisabled();
        ImGui::SameLine();
        bool logging = application->logging();
        if (ImGui::Checkbox("Write a log", &logging)) application->setLogging(logging);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Every level played from now on is written into tables (.csv): the rounds, the walls\n"
                              "and every pose. They go into a new folder in\n%s",
                              application->logFolder().c_str());
    } else {
        selectLevel(game.level().path);  // it may have been started from the command line
        ImGui::TextWrapped("%s", game.level().name.c_str());
        ImGui::TextDisabled("%s, %s", pathToUtf8(utf8ToPath(application->mocap().meshPath()).stem()).c_str(), application->variantName());
        if (ImGui::Button(game.playing() ? "Stop (Esc)" : "Close (Esc)", ImVec2(100, 0))) application->stopGame();
        if (game.phase() != WallGame::Phase::Off) {
            ImGui::SameLine();
            if (ImGui::Button("Start again")) playLevel(std::string(game.level().path));
        }
    }
    ImGui::Checkbox("Outline of the next hole", &application->showTarget);
    ImGui::Checkbox("Misfits in red", &application->showMisfit);
    ImGui::Checkbox("The player's skeleton", &application->showPlayer);

    if (game.phase() != WallGame::Phase::Off) {
        const int rows = static_cast<int>(game.walls().size());
        const float rowHeight = ImGui::GetTextLineHeight() + 2.0f * ImGui::GetStyle().CellPadding.y;
        const ImVec2 size(0, rowHeight * static_cast<float>(std::min(rows, 16) + 1) + 2.0f);  // with the header; a longer level scrolls
        if (ImGui::BeginTable("walls", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp, size)) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Wall");
            ImGui::TableSetupColumn("Fit");
            ImGui::TableSetupColumn("Fill");
            ImGui::TableSetupColumn("Result");
            ImGui::TableHeadersRow();
            for (int i = 0; i < rows; ++i) {
                const WallGame::Wall &wall = game.walls()[static_cast<std::size_t>(i)];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::Text("%d", i + 1);
                ImGui::TableNextColumn();
                if (wall.scored) ImGui::Text("%.1f %%", 100.0f * wall.score.fit);
                ImGui::TableNextColumn();
                if (wall.scored) ImGui::Text("%.1f %%", 100.0f * wall.score.fill);
                ImGui::TableNextColumn();
                if (wall.scored && wall.passed) ImGui::TextColored(ImVec4(0.5f, 0.9f, 0.5f, 1.0f), "passed");
                else if (wall.scored) ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), "missed");
                else if (i == game.nextWall() && game.phase() == WallGame::Phase::Running) ImGui::TextDisabled("next");
            }
            ImGui::EndTable();
        }
        ImGui::Text("Passed %d of %d, average fit %.1f %%", game.passedCount(), rows, 100.0f * game.averageFit());
    }
    const SessionLog &log = application->log();
    if (log.on()) {
        if (log.failed()) ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.35f, 1.0f), "The log cannot be written");
        else ImGui::TextDisabled("Log: %s", pathToUtf8(utf8ToPath(log.folder()).filename()).c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", log.folder().c_str());
    }
    if (!m_GameError.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.35f, 0.35f, 1.0f));
        ImGui::TextWrapped("Cannot play: %s", m_GameError.c_str());
        ImGui::PopStyleColor();
    }
    if (!on) showStudySection();
    ImGui::End();
}

void UIManager::scanStudies() {
    const std::string chosen = m_Study < static_cast<int>(m_Studies.size()) ? m_Studies[m_Study].path : std::string();
    m_Studies.clear();
    m_Study = 0;
    for (const std::string &path: studyFiles()) {
        StudyFile file;
        file.path = path;
        if (file.study.load(path, file.error)) file.evenAfter = file.study.evenAfter();
        if (path == chosen) m_Study = static_cast<int>(m_Studies.size());
        m_Studies.push_back(std::move(file));
    }
}

void UIManager::showStudySection() {
    if (m_Studies.empty()) return;
    ImGui::SeparatorText("Study");
    auto label = [](const StudyFile &file) {
        return file.error.empty() ? file.study.name : pathToUtf8(utf8ToPath(file.path).filename()) + " (cannot be read)";
    };
    ImGui::SetNextItemWidth(-1);
    if (ImGui::BeginCombo("##study", label(m_Studies[m_Study]).c_str())) {
        if (ImGui::IsWindowAppearing()) scanStudies();  // files may have changed
        for (int i = 0; i < static_cast<int>(m_Studies.size()); ++i) {
            ImGui::PushID(i);
            if (ImGui::Selectable(label(m_Studies[i]).c_str(), i == m_Study)) {
                m_Study = i;
                m_StudyError.clear();
            }
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }
    if (m_Studies.empty()) return;  // the last file has just gone
    const StudyFile &file = m_Studies[m_Study];
    const ImVec4 red(1.0f, 0.35f, 0.35f, 1.0f);
    if (file.error.empty()) {
        ImGui::TextWrapped("%zu rounds for everyone%s. The order is even after every %d participants.",
                           file.study.characters.size() * file.study.deformers.size(),
                           file.study.practiceCharacter.empty() ? "" : " after a practice round", file.evenAfter);
    } else {
        ImGui::PushStyleColor(ImGuiCol_Text, red);
        ImGui::TextWrapped("%s", file.error.c_str());
        ImGui::PopStyleColor();
    }
    ImGui::SetNextItemWidth(110);
    if (ImGui::InputInt("Participant", &m_Participant)) m_ParticipantSessions = -1;
    m_Participant = std::clamp(m_Participant, 1, 9999);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("The number decides the order of the rounds. The log holds only the number, no name.");
    if (m_ParticipantSessions < 0) m_ParticipantSessions = SessionLog::sessionsOf(application->logFolder(), m_Participant);
    if (m_ParticipantSessions > 0) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.8f, 0.2f, 1.0f));
        ImGui::TextWrapped("Participant %d already has %d %s.", m_Participant, m_ParticipantSessions, m_ParticipantSessions == 1 ? "session" : "sessions");
        ImGui::PopStyleColor();
    }
    ImGui::BeginDisabled(!file.error.empty());
    if (ImGui::Button("Begin##study", ImVec2(80, 0))) {
        m_StudyError.clear();
        m_AskEndStudy = false;
        application->startStudy(std::string(file.path), m_Participant, m_StudyError);
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Shows only the game and a plain page between the rounds, until the study is ended.\n"
                          "Every round is written into tables (.csv) in a new folder in\n%s",
                          application->logFolder().c_str());
    if (!m_StudyError.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, red);
        ImGui::TextWrapped("Cannot begin: %s", m_StudyError.c_str());
        ImGui::PopStyleColor();
    }
}

void UIManager::showStudy() {
    const StudyRun &run = *application->study();
    const WallGame &game = application->game();
    MocapDriver &mocap = application->mocap();
    const bool on = game.phase() != WallGame::Phase::Off;
    const std::size_t counted = run.study().characters.size() * run.study().deformers.size();  // without the practice round
    auto title = [&](const StudyRound &round) {
        return round.place == 0 ? std::string("Practice round") : "Round " + std::to_string(round.place) + " of " + std::to_string(counted);
    };
    const ImVec2 size = ImGui::GetIO().DisplaySize;
    if (on) m_GameOverlay.draw(game, mocap, size.x, size.y, application->showPlayer);
    else if (run.current()) m_GameOverlay.drawPage(title(*run.current()), "comes next", size.x, size.y);
    else m_GameOverlay.drawPage("Thank you!", "That was the last round", size.x, size.y);
    ImGui::SetNextFrameWantCaptureMouse(true);  // nothing in the scene can be selected or turned meanwhile

    // The experimenter's window. The participant sees it too, so it does not name the study or the deformer.
    placeAtRightEdge(m_StudyWindowWidth);
    ImGui::Begin(("Participant " + std::to_string(run.participant()) + "###study").c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    const ImVec4 yellow(1.0f, 0.8f, 0.2f, 1.0f), red(1.0f, 0.35f, 0.35f, 1.0f);
    bool moving = true;  // something moves the character
    if (mocap.liveListening()) {
        const MocopiReceiver::Stats stats = mocap.receiver()->stats();
        moving = mocap.live() && stats.secondsSinceData < 0.5f;
        if (moving) ImGui::TextDisabled("Live: %.0f frames/s", stats.framesPerSecond);
        else if (mocap.live()) ImGui::TextColored(yellow, "Live: no data for %.0f s", stats.secondsSinceData);
        else ImGui::TextColored(yellow, "Live: waiting for the skeleton");
    } else {
        ImGui::TextDisabled("Clip: %s", pathToUtf8(utf8ToPath(mocap.clipPath()).filename()).c_str());
    }
    if (on) {
        if (run.current()) ImGui::Text("%s", title(*run.current()).c_str());
        if (ImGui::Button(game.playing() ? "Stop (Esc)" : "Continue (Esc)", ImVec2(120, 0))) application->stopGame();
    } else {
        if (mocap.live()) {
            if (ImGui::Button("Calibrate", ImVec2(120, 0))) mocap.calibrate();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Use the pose shown now as the reference pose: in that pose the character has its rest shape.\n"
                                  "Until then the skeleton's own pose (a T-pose) is the reference.");
            ImGui::SameLine();
            ImGui::TextDisabled(mocap.referenceFrame() >= 0 ? "calibrated" : "not calibrated");
        }
        std::size_t chosen = run.currentIndex();
        for (std::size_t i = 0; i < run.rounds().size(); ++i) {
            const StudyRound &round = run.rounds()[i];
            const std::string name = (round.place == 0 ? std::string("Practice") : "Round " + std::to_string(round.place)) + ": " +
                                     fileStem(round.character) + (run.study().levels.size() > 1 ? ", " + fileStem(round.level) : std::string());
            ImGui::PushID(static_cast<int>(i));
            if (ImGui::Selectable(name.c_str(), i == run.currentIndex())) chosen = i;
            if (run.played(i)) {
                ImGui::SameLine(220);
                ImGui::TextColored(ImVec4(0.5f, 0.9f, 0.5f, 1.0f), "played");
            }
            ImGui::PopID();
        }
        if (chosen != run.currentIndex()) application->chooseStudyRound(chosen);
        if (run.current()) {
            ImGui::BeginDisabled(!moving);
            if (ImGui::Button(("Start " + roundTitle(*run.current()) + "###start").c_str(), ImVec2(120, 0))) {
                m_StudyError.clear();
                m_AskEndStudy = false;
                application->startStudyRound(m_StudyError);
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
        }
        bool end = false;
        if (ImGui::Button("End study", ImVec2(100, 0))) {
            if (run.complete()) end = true;
            else m_AskEndStudy = !m_AskEndStudy;
        }
        if (m_AskEndStudy) {
            ImGui::TextWrapped("Not every round was played. The log keeps those that were.");
            if (ImGui::Button("End it anyway")) end = true;
            ImGui::SameLine();
            if (ImGui::Button("Go on")) m_AskEndStudy = false;
        }
        if (end) {
            m_Participant = std::min(run.participant() + (run.complete() ? 1 : 0), 9999);  // most likely the next one
            m_ParticipantSessions = -1;
            m_StudyError.clear();
            m_AskEndStudy = false;
            application->stopStudy();  // 'run' is gone now
            ImGui::End();
            return;
        }
    }
    const SessionLog &log = application->log();
    if (log.failed()) ImGui::TextColored(red, "The log cannot be written");
    else ImGui::TextDisabled("Log: %s", pathToUtf8(utf8ToPath(log.folder()).filename()).c_str());
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", log.folder().c_str());
    if (!m_StudyError.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, red);
        ImGui::TextWrapped("Cannot start: %s", m_StudyError.c_str());
        ImGui::PopStyleColor();
    }
    ImGui::End();
}

void UIManager::showMocapWindow() {
    ImGui::SetNextWindowPos(ImVec2(10, 292), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(340, 0), ImGuiCond_FirstUseEver);
    ImGui::Begin("Motion capture");
    // ImGui fits a new window to its contents in its first frames. The groups of some characters need more
    // space than there is below it: then it ends at the lower edge and scrolls.
    if (m_MocapWindowFrames < 5) {
        ++m_MocapWindowFrames;
        const float space = ImGui::GetIO().DisplaySize.y - ImGui::GetWindowPos().y - 10.0f;
        if (space > 150.0f && ImGui::GetWindowHeight() > space) ImGui::SetWindowSize(ImVec2(ImGui::GetWindowWidth(), space));
    }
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
        const MotionClip &clip = *mocap.clip();
        ImGui::TextWrapped("%s: %d joints, %d frames at %.0f fps (%.1f s)",
                           pathToUtf8(utf8ToPath(mocap.clipPath()).filename()).c_str(), clip.skeleton().size(),
                           clip.frameCount(), 1.0 / clip.frameTime(), clip.duration());
    } else {
        ImGui::TextDisabled("No clip loaded");
    }
    if (!m_ClipFiles.empty() && ImGui::BeginCombo("assets/mocap", "Choose a clip")) {
        for (const std::string &file: m_ClipFiles)
            if (ImGui::Selectable(file.c_str())) loadClip(assetPath("mocap/" + file));
        ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(-60);
    ImGui::InputTextWithHint("##clip", "path to a .bvh or .mcap file", m_ClipPath, sizeof m_ClipPath);
    ImGui::SameLine();
    if (ImGui::Button("Load##clip") && m_ClipPath[0] != '\0') loadClip(m_ClipPath);

    bool active = mocap.active();
    ImGui::BeginDisabled(!active && !mocap.ready());
    if (ImGui::Checkbox("Drive the mesh", &active)) application->setMocapActive(active);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("The binding's vertex groups follow the clip or the live stream; the gizmo and the box selection are off.");

    // ---- player (while the clip is the source)
    if (mocap.hasClip() && !mocap.live()) {
        BvhPlayer &player = mocap.player();
        const MotionClip &clip = *mocap.clip();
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

    showLiveSection();

    // ---- solver
    ImGui::SeparatorText("Solver");
    if (application->currentARAPModel() == LBS) {  // it has weights instead of iterations
        int weights = static_cast<int>(mocap.binding().lbsWeights);
        if (ImGui::Combo("Weights", &weights, "Bounded biharmonic\0Harmonic\0")) mocap.setLbsWeights(static_cast<BlendWeights>(weights));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("How far each group's motion reaches. Bounded biharmonic weights are smooth at the groups'\n"
                              "edges, harmonic weights fall off faster. The choice is saved with the binding.");
    } else {
        int iterations = mocap.iterationsPerFrame();
        if (ImGui::SliderInt("Iterations / frame", &iterations, 1, 50)) mocap.setIterationsPerFrame(iterations);
    }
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
    if (mocap.hasSource()) {
        ImGui::TextDisabled("Motion scale %.4f", mocap.motionScale());
        ImGui::TextDisabled("%s", mocap.axesDescription().c_str());
    }

    // ---- binding
    ImGui::SeparatorText("Binding");
    const std::vector<std::string> joints = mocap.jointNames();
    const int groupCount = static_cast<int>(binding.groups.size());
    const int paintGroup = std::clamp(application->paintGroup(), 0, std::max(groupCount - 1, 0));
    application->setPaintGroup(paintGroup);
    const BindingTool tool = application->bindingTool();

    // Paint tools: while one is on, every box selection edits the binding. Clicking it again turns it off.
    auto toolButton = [&](const char *label, BindingTool which, bool enabled, const char *tooltip) {
        const bool on = tool == which;
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        ImGui::BeginDisabled(!enabled);
        if (ImGui::Button(label)) application->setBindingTool(on ? BindingTool::None : which);
        ImGui::EndDisabled();
        if (on) ImGui::PopStyleColor();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tooltip);
    };
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Paint:");
    ImGui::SameLine();
    toolButton("Group", BindingTool::Assign, groupCount > 0,
               "Drag boxes over the mesh: the vertices join the chosen group (the dot in its row).\n"
               "Right-click in the scene to stop.");
    ImGui::SameLine();
    toolButton("Lock", BindingTool::Lock, true, "Drag boxes over the mesh: the vertices stay in place.");
    ImGui::SameLine();
    toolButton("Free", BindingTool::Release, true, "Drag boxes over the mesh: the vertices leave their group or the locked set.");
    if (tool != BindingTool::None) {
        ImGui::SameLine();
        if (ImGui::Button("Done")) application->setBindingTool(BindingTool::None);
    }

    ImGui::ColorButton("##locked", ImVec4(1.0f, 0.0f, 0.0f, 1.0f), ImGuiColorEditFlags_NoTooltip, ImVec2(14, 14));
    ImGui::SameLine();
    ImGui::Text("Locked: %zu vertices", binding.locked.size());

    // one row per group: colour, paint target, joint, mode, size, remove
    static const char *modeNames[] = {"move", "rotate", "aim", "swing"};  // GroupMode order
    int removeGroup = -1;
    for (int g = 0; g < groupCount; ++g) {
        const BindingGroup &group = binding.groups[g];
        const Color c = Application::groupColor(g);
        ImGui::PushID(g);
        ImGui::ColorButton("##colour", ImVec4(c.R, c.G, c.B, 1.0f), ImGuiColorEditFlags_NoTooltip, ImVec2(14, 14));
        ImGui::SameLine();
        if (ImGui::RadioButton("##target", paintGroup == g)) {
            application->setPaintGroup(g);
            application->setBindingTool(BindingTool::Assign);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Paint this group");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(105);
        if (ImGui::BeginCombo("##joint", group.joint.c_str())) {
            for (const std::string &joint: joints)
                if (ImGui::Selectable(joint.c_str(), joint == group.joint)) mocap.setGroupJoint(g, joint);
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("The joint this group follows");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(70);
        int mode = static_cast<int>(group.mode);
        if (ImGui::Combo("##mode", &mode, modeNames, IM_ARRAYSIZE(modeNames))) mocap.setGroupMode(g, static_cast<GroupMode>(mode));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("move: the group moves with the joint.\n"
                              "rotate: it also turns with the joint, about its own centre.\n"
                              "aim: it turns about its pivot to follow the direction from the start joint to the\n"
                              "joint (for a hand: the whole arm), and moves with the start joint.\n"
                              "swing: it turns about its pivot as that direction turns away from the T-pose, by\n"
                              "the gain's share of the angle, and moves with the start joint.");
        ImGui::SameLine();
        ImGui::Text("%zu", group.vertices.size());
        ImGui::SameLine();
        if (ImGui::SmallButton("x")) removeGroup = g;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Remove this group; its vertices become free");

        if (group.mode == GroupMode::Aim || group.mode == GroupMode::Swing) {  // start joint and pivot, on one line if they fit
            ImGui::Indent(20);
            const std::string resolved = mocap.fromJointName(g);
            const std::string preview =
                group.from.empty() ? (resolved.empty() ? std::string("auto") : "auto (" + resolved + ")") : group.from;
            const std::string pivotText =
                group.pivot.empty() ? std::string("pivot: centre") : "pivot: " + std::to_string(group.pivot.size());
            const ImGuiStyle &style = ImGui::GetStyle();
            // wide enough for "auto (<any mocopi joint>)"
            const float fromWidth =
                ImGui::CalcTextSize("auto (r_shoulder)").x + 2 * style.FramePadding.x + ImGui::GetFrameHeight();
            const float rowWidth = ImGui::CalcTextSize("from").x + fromWidth + ImGui::CalcTextSize(pivotText.c_str()).x +
                                   ImGui::CalcTextSize("Set").x + 2 * style.FramePadding.x + 3 * style.ItemSpacing.x;
            const bool oneLine = rowWidth <= ImGui::GetContentRegionAvail().x;
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("from");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(fromWidth);
            if (ImGui::BeginCombo("##from", preview.c_str())) {
                if (ImGui::Selectable("auto", group.from.empty())) mocap.setGroupFrom(g, "");
                for (const std::string &joint: joints)
                    if (ImGui::Selectable(joint.c_str(), joint == group.from)) mocap.setGroupFrom(g, joint);
                ImGui::EndCombo();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("The start joint: the group follows the direction from it to %s.\n"
                                  "auto: two joints up (for a hand, the upper arm).", group.joint.c_str());
            if (oneLine) ImGui::SameLine();
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(pivotText.c_str());
            ImGui::SameLine();
            if (ImGui::SmallButton("Set")) {
                application->setPaintGroup(g);
                application->setBindingTool(BindingTool::Pivot);
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Drag one box over the vertices the group turns about, where the limb meets the\n"
                                  "body. Without a pivot the group turns about its own centre.");
            if (group.mode == GroupMode::Swing) {
                float gain = group.gain;
                ImGui::SetNextItemWidth(120);
                if (ImGui::SliderFloat("gain", &gain, 0.0f, 1.0f, "%.2f")) mocap.setGroupGain(g, gain);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("The share of the limb's turn the group makes: 0.5 turns it 45 degrees when the\n"
                                      "arm goes down from the T-pose. Below 1 it stays clear of the parts next to it.");
            }
            ImGui::Unindent(20);
        }
        ImGui::PopID();
    }
    if (removeGroup >= 0) {
        mocap.removeGroup(removeGroup);
        if (paintGroup > removeGroup) application->setPaintGroup(paintGroup - 1);
        if (mocap.binding().groups.empty() && tool == BindingTool::Assign) application->setBindingTool(BindingTool::None);
    }

    // a new group: pick its joint, then paint it
    if (std::find(joints.begin(), joints.end(), m_NewGroupJoint) == joints.end()) {
        const auto head = std::find(joints.begin(), joints.end(), "head");
        m_NewGroupJoint = head != joints.end() ? *head : (joints.empty() ? std::string() : joints.front());
    }
    ImGui::SetNextItemWidth(130);
    if (ImGui::BeginCombo("##newjoint", m_NewGroupJoint.c_str())) {
        for (const std::string &joint: joints)
            if (ImGui::Selectable(joint.c_str(), joint == m_NewGroupJoint)) m_NewGroupJoint = joint;
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(m_NewGroupJoint.empty());
    if (ImGui::Button("Add group")) {
        application->setPaintGroup(mocap.addGroup(m_NewGroupJoint, GroupMode::Move));
        application->setBindingTool(BindingTool::Assign);
    }
    ImGui::EndDisabled();

    // the whole binding; replacing one with unsaved changes asks first
    auto runBindingAction = [&](BindingAction action) {
        std::string error;
        switch (action) {
            case BindingAction::Automatic:
                mocap.useAutoBinding();
                report("Automatic binding", false);
                break;
            case BindingAction::Clear:
                mocap.clearBinding();
                report("Cleared: add groups and paint them, then lock the base", false);
                break;
            case BindingAction::Load:
                if (mocap.loadBinding(m_BindingPath, error)) report("Loaded the binding", false);
                else report("Cannot load the binding: " + error, true);
                break;
        }
    };
    auto replaceBinding = [&](BindingAction action) {
        if (!mocap.bindingEdited()) return runBindingAction(action);
        m_PendingBindingAction = action;
        ImGui::OpenPopup("Replace the binding?");
    };
    if (ImGui::Button("Automatic")) replaceBinding(BindingAction::Automatic);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("The binding made from the mesh's shape");
    ImGui::SameLine();
    if (ImGui::Button("Clear")) replaceBinding(BindingAction::Clear);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("No groups and nothing locked: paint a binding from scratch");
    if (mocap.defaultBindingPath() != m_BindingPathFor) {  // another mesh: its own file
        m_BindingPathFor = mocap.defaultBindingPath();
        std::snprintf(m_BindingPath, sizeof m_BindingPath, "%s", m_BindingPathFor.c_str());
    }
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("##binding", m_BindingPath, sizeof m_BindingPath);
    if (ImGui::Button("Save")) {
        std::string error;
        if (mocap.saveBinding(m_BindingPath, error)) report("Saved the binding", false);
        else report("Cannot save the binding: " + error, true);
    }
    ImGui::SameLine();
    if (ImGui::Button("Load##binding")) replaceBinding(BindingAction::Load);
    ImGui::SameLine();
    ImGui::TextDisabled("Binding: %s%s", mocap.bindingOrigin().c_str(), mocap.bindingEdited() ? ", changed, not saved" : "");
    if (ImGui::BeginPopupModal("Replace the binding?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextUnformatted("The binding has changes that are not saved.");
        if (ImGui::Button("Replace it")) {
            runBindingAction(m_PendingBindingAction);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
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

void UIManager::showLiveSection() {
    MocapDriver &mocap = application->mocap();
    auto report = [this](const std::string &message, bool isError) {
        m_MocapMessage = message;
        m_MocapMessageIsError = isError;
    };
    ImGui::SeparatorText("Live (mocopi)");
    if (!mocap.liveListening()) {
        m_LocalAddressesKnown = false;
        ImGui::SetNextItemWidth(70);
        ImGui::InputInt("Port##live", &m_LivePort, 0, 0);
        m_LivePort = std::clamp(m_LivePort, 1, 65535);
        ImGui::SameLine();
        if (ImGui::Button("Listen")) {
            std::string error;
            if (mocap.startLive(m_LivePort, error)) report("Listening on port " + std::to_string(m_LivePort), false);
            else report("Cannot listen: " + error, true);
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Receive mocopi's stream: the mocopi app or BVH Sender, transfer format \"mocopi (UDP)\".\n"
                              "As soon as its skeleton arrives, it drives the mesh instead of the clip.\n"
                              "Windows may ask whether to let the program through its firewall: allow it for private networks.");
        return;
    }

    const MocopiReceiver::Stats stats = mocap.receiver()->stats();
    const int port = mocap.receiver()->port();
    if (!m_LocalAddressesKnown) {
        m_LocalAddresses = localIPv4Addresses();
        m_LocalAddressesKnown = true;
    }
    if (ImGui::Button("Stop##live")) {
        mocap.stopLive();
        m_LiveRecording.clear();
        report("Stopped listening", false);
        return;
    }
    ImGui::SameLine();
    std::string addresses = mocap.receiver()->address();  // listening on one address only (for tests: 127.0.0.1)
    if (addresses == "0.0.0.0") {
        addresses.clear();
        for (const std::string &address: m_LocalAddresses) addresses += (addresses.empty() ? "" : ", ") + address;
    }
    ImGui::TextWrapped("Send to %s, port %d", addresses.empty() ? "this computer's IPv4 address" : addresses.c_str(), port);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("In the mocopi app: PC address and port, transfer format \"mocopi (UDP)\".\n"
                          "mocopi sends only to an IPv4 address, not to \"localhost\" (also on this computer).");

    const ImVec4 warning(1.0f, 0.8f, 0.2f, 1.0f);
    if (stats.datagrams == 0) ImGui::TextDisabled("Nothing received yet");
    else if (!mocap.live()) ImGui::Text("Waiting for the skeleton (sent every few seconds)");
    else if (stats.secondsSinceData > 0.5f) {
        ImGui::PushStyleColor(ImGuiCol_Text, warning);
        ImGui::TextWrapped("No data for %.0f s; the mesh keeps the last pose", stats.secondsSinceData);
        ImGui::PopStyleColor();
    }
    else ImGui::Text("%.0f frames/s from %s", stats.framesPerSecond, stats.sender.c_str());
    ImGui::Text("Frames %llu, lost %llu, invalid %llu", static_cast<unsigned long long>(stats.frames),
                static_cast<unsigned long long>(stats.lost), static_cast<unsigned long long>(stats.invalid));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Skeleton definitions: %llu\nLate or repeated frames: %llu\nFrames replaced before they were shown: %llu\n"
                          "Restarts of the frame numbers: %llu%s%s",
                          static_cast<unsigned long long>(stats.skeletons), static_cast<unsigned long long>(stats.late),
                          static_cast<unsigned long long>(stats.skipped), static_cast<unsigned long long>(stats.restarts),
                          stats.invalid > 0 ? "\nLast invalid datagram: " : "", stats.lastError.c_str());
    if (!mocap.liveError().empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, warning);
        ImGui::TextWrapped("Unusable skeleton: %s", mocap.liveError().c_str());
        ImGui::PopStyleColor();
    }
    const MocapDriver::LiveLatency latency = mocap.liveLatency();
    if (latency.frames > 0) {
        ImGui::Text("Arrival to screen: %.1f ms (max %.1f)", latency.shownMean, latency.shownMax);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("From a packet's arrival until the image with its pose went to the display, over the last 2 s.\n"
                              "Arrival to solved: %.1f ms (max %.1f).\nThe time in the sensors, the phone and the network comes on top.",
                              latency.solvedMean, latency.solvedMax);
    }

    if (mocap.live()) {
        if (ImGui::Button("Calibrate##live")) mocap.calibrate();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Use the pose shown now as the reference pose: in that pose the mesh has its rest shape.\n"
                              "Until then the skeleton's own pose (a T-pose) is the reference.");
        ImGui::SameLine();
    }
    bool recording = mocap.liveRecording();
    if (ImGui::Checkbox("Record##live", &recording)) {
        if (recording) {
            char name[64];
            const std::time_t now = std::time(nullptr);
            std::strftime(name, sizeof name, "mocopi-%Y%m%d-%H%M%S", std::localtime(&now));
            std::error_code ignored;
            const std::string base = pathToUtf8(std::filesystem::absolute(utf8ToPath(name), ignored));
            std::string error;
            if (mocap.startLiveRecording(base, error)) {
                m_LiveRecording = base;
                report("Recording to " + base + ".mcap and .csv", false);
            } else {
                report("Cannot record: " + error, true);
            }
        } else {
            mocap.stopLiveRecording();
            report("Recorded " + m_LiveRecording + ".mcap and .csv", false);
            m_LiveRecording.clear();
        }
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Write the stream (.mcap, readable with --mocopi-check) and the latency of every shown frame (.csv)\n"
                          "into the working folder.");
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


// While a binding tool is on: a frame in the tool's colour and what a box does.
void UIManager::drawBindingToolGuide() {
    const BindingTool tool = application->bindingTool();
    if (tool == BindingTool::None) return;
    const MocapBinding &binding = application->mocap().binding();
    Color color(1.0f, 0.0f, 0.0f);
    std::string text;
    switch (tool) {
        case BindingTool::Assign: {
            const int g = application->paintGroup();
            color = Application::groupColor(g);
            text = "Painting the group of " +
                   (g >= 0 && g < static_cast<int>(binding.groups.size()) ? binding.groups[g].joint : std::string("?"));
            break;
        }
        case BindingTool::Lock: text = "Locking vertices"; break;
        case BindingTool::Release:
            color = Color(1.0f, 1.0f, 0.0f);
            text = "Freeing vertices";
            break;
        case BindingTool::Pivot: {
            const int g = application->paintGroup();
            color = Color(1.0f, 1.0f, 1.0f);
            text = "Pivot of " +
                   (g >= 0 && g < static_cast<int>(binding.groups.size()) ? binding.groups[g].joint : std::string("?")) +
                   ": drag one box over the vertices it turns about (where the limb meets the body). Right-click to cancel.";
            break;
        }
        case BindingTool::None: return;
    }
    if (tool != BindingTool::Pivot) text += ": drag boxes over the mesh. Right-click to stop.";

    ImDrawList *drawList = ImGui::GetForegroundDrawList();
    const ImGuiIO &io = ImGui::GetIO();
    const float thickness = (io.DisplaySize.x + io.DisplaySize.y) / 2.0f * 0.015f;
    drawList->AddRect(ImVec2(0, 0), ImVec2(io.DisplaySize.x, io.DisplaySize.y),
                      IM_COL32(color.R * 255, color.G * 255, color.B * 255, 100), 0.0f, 0, thickness);
    const ImVec2 size = ImGui::CalcTextSize(text.c_str());
    const float x = (io.DisplaySize.x - size.x) * 0.5f, y = thickness + 8.0f;
    drawList->AddRectFilled(ImVec2(x - 8.0f, y - 4.0f), ImVec2(x + size.x + 8.0f, y + size.y + 4.0f), IM_COL32(0, 0, 0, 170), 4.0f);
    drawList->AddText(ImVec2(x, y), IM_COL32(255, 255, 255, 255), text.c_str());
}

void UIManager::drawSelectionBox(ImVec2 pos1, ImVec2 pos2) {
    ImDrawList *draw_list = ImGui::GetForegroundDrawList();
    draw_list->AddRect(pos1, pos2, IM_COL32(255, 165, 0, 255), 0.0f, 0, 2.0f);
}

