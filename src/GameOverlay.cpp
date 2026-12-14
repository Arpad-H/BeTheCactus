#include "GameOverlay.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <system_error>
#include <vector>

#include <imgui.h>

#include "AssetPath.h"
#include "MocapDriver.h"
#include "WallGame.h"

namespace {

const ImU32 kText = IM_COL32(244, 247, 255, 255);
const ImU32 kQuiet = IM_COL32(176, 186, 214, 255);
const ImU32 kPanel = IM_COL32(12, 15, 26, 175);
const ImU32 kPage = IM_COL32(30, 35, 54, 255);
const ImU32 kTrack = IM_COL32(58, 66, 98, 255);
const ImU32 kGood = IM_COL32(86, 214, 134, 255);
const ImU32 kBad = IM_COL32(236, 84, 66, 255);
const ImU32 kNotYet = IM_COL32(255, 190, 70, 255);

const double kResultTime = 1.4;  // seconds a wall's result stays

ImU32 faded(ImU32 color, float alpha) {
    const ImU32 a = static_cast<ImU32>(static_cast<float>(color >> IM_COL32_A_SHIFT) * std::clamp(alpha, 0.0f, 1.0f));
    return (color & ~IM_COL32_A_MASK) | (a << IM_COL32_A_SHIFT);
}

// Rounded down, so that a share just below the one needed does not look like enough.
std::string percent(float share) {
    char text[16];
    std::snprintf(text, sizeof text, "%d %%", static_cast<int>(std::floor(100.0f * share + 0.005f)));
    return text;
}

ImFont* loadFont(const std::vector<std::string>& candidates, float size) {
    static const ImWchar ascii[] = { 0x20, 0x7E, 0 };
    for (const std::string& path : candidates) {
        std::error_code ignored;
        if (!std::filesystem::is_regular_file(utf8ToPath(path), ignored)) continue;
        if (ImFont* font = ImGui::GetIO().Fonts->AddFontFromFileTTF(path.c_str(), size, nullptr, ascii)) return font;
    }
    return nullptr;
}

}  // namespace

std::string readableJoint(const std::string& joint) {
    std::string text = joint;
    if (text.rfind("l_", 0) == 0) text = "left " + text.substr(2);
    else if (text.rfind("r_", 0) == 0) text = "right " + text.substr(2);
    std::replace(text.begin(), text.end(), '_', ' ');
    return text;
}

GameOverlay::GameOverlay() {
    ImFontAtlas* fonts = ImGui::GetIO().Fonts;
    ImFont* standard = fonts->Fonts.empty() ? fonts->AddFontDefault() : fonts->Fonts.front();  // stays the windows' font
    const char* windows = std::getenv("WINDIR");
    const std::string folder = std::string(windows ? windows : "C:/Windows") + "/Fonts/";
    m_Text = loadFont({ folder + "segoeui.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "/System/Library/Fonts/Supplemental/Arial.ttf" }, 30.0f);
    m_Bold = loadFont({ folder + "segoeuib.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                        "/System/Library/Fonts/Supplemental/Arial Bold.ttf" }, 76.0f);
    if (!m_Text) m_Text = standard;
    if (!m_Bold) m_Bold = m_Text;
}

float GameOverlay::drawText(ImFont* font, float size, float x, float y, float align, unsigned int color, const std::string& text) const {
    size *= m_Unit;
    const float width = font->CalcTextSizeA(size, FLT_MAX, 0.0f, text.c_str()).x;
    const ImVec2 at(std::floor(x - align * width), std::floor(y));
    const float shadow = std::max(1.0f, 0.04f * size);
    m_Draw->AddText(font, size, ImVec2(at.x + shadow, at.y + shadow), faded(IM_COL32(0, 0, 0, 170), static_cast<float>(color >> IM_COL32_A_SHIFT) / 255.0f), text.c_str());
    m_Draw->AddText(font, size, at, color, text.c_str());
    return width;
}

void GameOverlay::begin(float width, float height) {
    m_Draw = ImGui::GetBackgroundDrawList();
    m_Width = width;
    m_Height = height;
    m_Unit = std::min(height / 1080.0f, width / 1440.0f);
}

void GameOverlay::drawPage(const std::string& title, const std::string& text, float width, float height) {
    if (width <= 0.0f || height <= 0.0f) return;
    begin(width, height);
    m_Draw->AddRectFilled(ImVec2(0, 0), ImVec2(width, height), kPage);
    drawText(m_Bold, 76.0f, 0.5f * width, 0.40f * height, 0.5f, kText, title);
    drawText(m_Text, 34.0f, 0.5f * width, 0.40f * height + 104.0f * m_Unit, 0.5f, kQuiet, text);
}

void GameOverlay::draw(const WallGame& game, const MocapDriver& driver, float width, float height, bool showPlayer) {
    if (game.phase() == WallGame::Phase::Off || width <= 0.0f || height <= 0.0f) return;
    begin(width, height);
    drawWalls(game);
    if (showPlayer) drawPlayer(driver);
    const std::string count = std::to_string(game.walls().size());
    switch (game.phase()) {
        case WallGame::Phase::Preparing:
            drawMessage("Get ready", "Cutting the holes: " + std::to_string(game.holesMade()) + " of " + count,
                        static_cast<float>(game.holesMade()) / static_cast<float>(game.walls().size()));
            break;
        case WallGame::Phase::Running:
            drawNextFit(game);
            drawResult(game);
            break;
        case WallGame::Phase::Finished:
            drawMessage(std::to_string(game.passedCount()) + " of " + count + " walls passed", "Average fit " + percent(game.averageFit()), -1.0f);
            break;
        case WallGame::Phase::Off:
            break;
    }
}

// A box for every wall: its number, or once it is through, the fit on green (passed) or red.
void GameOverlay::drawWalls(const WallGame& game) const {
    const int count = static_cast<int>(game.walls().size());
    const float gap = 6.0f * m_Unit, boxHeight = 40.0f * m_Unit;
    const float boxWidth = std::min(74.0f * m_Unit, 0.60f * m_Width / static_cast<float>(count) - gap);
    const float left = 0.5f * (m_Width - count * (boxWidth + gap) + gap), top = 18.0f * m_Unit;
    const bool labels = boxWidth >= 40.0f * m_Unit;  // a long level shows plain boxes
    for (int i = 0; i < count; ++i) {
        const WallGame::Wall& wall = game.walls()[static_cast<std::size_t>(i)];
        const ImVec2 a(left + i * (boxWidth + gap), top), b(a.x + boxWidth, a.y + boxHeight);
        const bool next = i == game.nextWall() && game.phase() == WallGame::Phase::Running;
        m_Draw->AddRectFilled(a, b, wall.scored ? (wall.passed ? faded(kGood, 0.85f) : faded(kBad, 0.85f)) : kPanel, 6.0f * m_Unit);
        if (next) m_Draw->AddRect(a, b, kText, 6.0f * m_Unit, 0, std::max(1.0f, 2.0f * m_Unit));
        if (labels)
            drawText(m_Text, 24.0f, 0.5f * (a.x + b.x), a.y + 5.0f * m_Unit, 0.5f, wall.scored || next ? kText : kQuiet,
                     wall.scored ? percent(wall.score.fit) : std::to_string(i + 1));
    }
}

// How the character fits the hole that comes next, what is wrong, and how long it still takes.
void GameOverlay::drawNextFit(const WallGame& game) const {
    const int next = game.nextWall();
    if (next < 0) return;
    const WallGame::Wall& wall = game.walls()[static_cast<std::size_t>(next)];
    if (!game.visible(wall)) return;
    const WallGame::Score& score = game.scoreNow();
    const float pass = 0.01f * game.level().pass;
    const bool fits = game.wouldPass(score);
    const ImU32 color = fits ? kGood : kNotYet;

    const float width = 560.0f * m_Unit, height = 92.0f * m_Unit, margin = 20.0f * m_Unit;
    const float x = 0.5f * (m_Width - width), y = m_Height - height - 22.0f * m_Unit;
    m_Draw->AddRectFilled(ImVec2(x, y), ImVec2(x + width, y + height), kPanel, 10.0f * m_Unit);
    const float number = drawText(m_Bold, 42.0f, x + margin, y + 4.0f * m_Unit, 0.0f, color, percent(score.fit));
    std::string hint = "fits";
    if (score.fit < pass) hint = readableJoint(game.parts()[static_cast<std::size_t>(score.worst)].joint) + " sticks out";
    else if (!fits) hint = readableJoint(game.parts()[static_cast<std::size_t>(score.emptiest)].joint) + " is not in its place";
    drawText(m_Text, 27.0f, x + margin + number + 14.0f * m_Unit, y + 17.0f * m_Unit, 0.0f, kText, hint);
    char seconds[16];
    std::snprintf(seconds, sizeof seconds, "%.1f s", std::max(0.0, wall.arrival - game.clock()));
    drawText(m_Text, 27.0f, x + width - margin, y + 17.0f * m_Unit, 1.0f, kQuiet, seconds);

    const float left = x + margin, right = x + width - margin, top = y + 64.0f * m_Unit, bottom = top + 12.0f * m_Unit;
    m_Draw->AddRectFilled(ImVec2(left, top), ImVec2(right, bottom), kTrack, 6.0f * m_Unit);
    if (score.fit > 0.02f) m_Draw->AddRectFilled(ImVec2(left, top), ImVec2(left + score.fit * (right - left), bottom), color, 6.0f * m_Unit);
    const float needed = left + pass * (right - left);  // what it takes to pass
    m_Draw->AddLine(ImVec2(needed, top - 5.0f * m_Unit), ImVec2(needed, bottom + 5.0f * m_Unit), kText, std::max(1.0f, 2.5f * m_Unit));
}

// The last wall's result, for a moment.
void GameOverlay::drawResult(const WallGame& game) const {
    const int last = game.lastWall();
    if (last < 0) return;
    const WallGame::Wall& wall = game.walls()[static_cast<std::size_t>(last)];
    const double since = game.clock() - wall.arrival;
    if (since > kResultTime) return;
    const float alpha = static_cast<float>(std::min(1.0, (kResultTime - since) / 0.4));
    const float pop = 1.0f + 0.35f * static_cast<float>(std::max(0.0, 1.0 - since / 0.15));  // it lands with a little bounce
    const float middle = 0.5f * m_Width, y = 78.0f * m_Unit;
    std::string text = percent(wall.score.fit) + " fit";
    if (!wall.passed)
        text = 100.0f * wall.score.fit < game.level().pass
                   ? readableJoint(game.parts()[static_cast<std::size_t>(wall.score.worst)].joint) + " hit the wall, " + percent(wall.score.fit) + " inside"
                   : readableJoint(game.parts()[static_cast<std::size_t>(wall.score.emptiest)].joint) + " was not in its place";
    drawText(m_Bold, 72.0f * pop, middle, y - 36.0f * (pop - 1.0f) * m_Unit, 0.5f, faded(wall.passed ? kGood : kBad, alpha), wall.passed ? "Passed!" : "Missed");
    drawText(m_Text, 30.0f, middle, y + 80.0f * m_Unit, 0.5f, faded(kText, alpha), text);
}

// Right below the walls' boxes, above the character.
void GameOverlay::drawMessage(const std::string& title, const std::string& text, float progress) const {
    const float width = 640.0f * m_Unit, height = (progress >= 0.0f ? 178.0f : 148.0f) * m_Unit;
    const float x = 0.5f * (m_Width - width), y = 78.0f * m_Unit, middle = 0.5f * m_Width;
    m_Draw->AddRectFilled(ImVec2(x, y), ImVec2(x + width, y + height), kPanel, 14.0f * m_Unit);
    drawText(m_Bold, 56.0f, middle, y + 16.0f * m_Unit, 0.5f, kText, title);
    drawText(m_Text, 30.0f, middle, y + 90.0f * m_Unit, 0.5f, kQuiet, text);
    if (progress < 0.0f) return;
    const float left = x + 40.0f * m_Unit, right = x + width - 40.0f * m_Unit, top = y + 140.0f * m_Unit, bottom = top + 12.0f * m_Unit;
    m_Draw->AddRectFilled(ImVec2(left, top), ImVec2(right, bottom), kTrack, 6.0f * m_Unit);
    if (progress > 0.02f) m_Draw->AddRectFilled(ImVec2(left, top), ImVec2(left + progress * (right - left), bottom), kGood, 6.0f * m_Unit);
}

// The player's skeleton from the front, as the character sees it (mirrored with the mirror mapping).
void GameOverlay::drawPlayer(const MocapDriver& driver) const {
    std::vector<Vector> bones;
    driver.skeletonSegments(bones);
    if (bones.empty()) return;
    const float width = 250.0f * m_Unit, height = 290.0f * m_Unit;
    const float x = 22.0f * m_Unit, y = m_Height - height - 22.0f * m_Unit;
    m_Draw->AddRectFilled(ImVec2(x, y), ImVec2(x + width, y + height), kPanel, 10.0f * m_Unit);
    drawText(m_Text, 24.0f, x + 14.0f * m_Unit, y + 8.0f * m_Unit, 0.0f, kQuiet, driver.live() ? "Player (mocopi)" : "Player (clip)");

    // The bones keep their lengths in every pose, so their sum gives a scale that does not jump.
    float length = 0.0f;
    for (std::size_t k = 0; k + 1 < bones.size(); k += 2) length += (bones[k + 1] - bones[k]).length();
    if (!(length > 0.0f)) return;
    const float scale = 2.15f * height / length;
    const Vector root = bones.front();
    auto place = [&](const Vector& v) {
        return ImVec2(std::clamp(x + 0.5f * width + scale * (v.X - root.X), x, x + width),
                      std::clamp(y + 0.57f * height - scale * (v.Y - root.Y), y, y + height));
    };
    for (std::size_t k = 0; k + 1 < bones.size(); k += 2) m_Draw->AddLine(place(bones[k]), place(bones[k + 1]), kText, 5.0f * m_Unit);
    for (const Vector& v : bones) m_Draw->AddCircleFilled(place(v), 4.5f * m_Unit, kText);
    // the head is a disc on the neck; joint i's bone is the pair i - 1 (the root has none)
    const std::vector<std::string> names = driver.jointNames();
    const std::size_t head = static_cast<std::size_t>(std::find(names.begin(), names.end(), "head") - names.begin());
    if (head == 0 || head >= names.size() || names.size() != bones.size() / 2 + 1) return;
    const ImVec2 neck = place(bones[2 * head - 2]), end = place(bones[2 * head - 1]);
    const float dx = end.x - neck.x, dy = end.y - neck.y, along = std::max(std::sqrt(dx * dx + dy * dy), 1e-3f);
    const float radius = 0.027f * scale * length;
    m_Draw->AddCircleFilled(ImVec2(end.x + dx / along * radius, end.y + dy / along * radius), radius, kText);
}
