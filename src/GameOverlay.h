#pragma once

#include <string>

class MocapDriver;
class WallGame;
struct ImDrawList;
struct ImFont;

// The wall game's score display, drawn over the scene with ImGui: a box for every wall, how the character
// fits the next hole, the result of a wall as it passes, and the player's skeleton. The window and the
// --film pictures show the same.
class GameOverlay {
public:
    // Loads its fonts: create it after the ImGui context and before the first ImGui frame.
    GameOverlay();

    // Call between ImGui::NewFrame() and ImGui::Render(). Draws behind the ImGui windows.
    void draw(const WallGame& game, const MocapDriver& driver, float width, float height, bool showPlayer);
    // A plain page over the whole picture, for the time between the rounds of a study.
    void drawPage(const std::string& title, const std::string& text, float width, float height);

private:
    void begin(float width, float height);
    void drawWalls(const WallGame& game) const;
    void drawNextFit(const WallGame& game) const;
    void drawResult(const WallGame& game) const;
    void drawPlayer(const MocapDriver& driver) const;
    void drawMessage(const std::string& title, const std::string& text, float progress) const;  // progress < 0: no bar
    // 'align' is the share of the text's width left of x; returns the width.
    float drawText(ImFont* font, float size, float x, float y, float align, unsigned int color, const std::string& text) const;

    ImFont* m_Text;
    ImFont* m_Bold;
    // the current frame
    ImDrawList* m_Draw = nullptr;
    float m_Width = 0.0f, m_Height = 0.0f;
    float m_Unit = 1.0f;  // sizes are given for a picture 1080 pixels high
};

// "l_hand" as a player reads it: "left hand".
std::string readableJoint(const std::string& joint);
