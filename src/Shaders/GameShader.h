#pragma once

#include "BaseShader.h"

// Draws the wall game's scene: the floor, the walls with their holes, the hole as a target at the
// character, and the character itself. A hole comes as a texture with its depth (see Hole in
// Silhouette.h): a wall is one quad whose pixels inside the hole are left out, and the same texture tells
// which parts of the character are outside the hole.
class GameShader : public BaseShader {
public:
    enum class Part {
        Floor,       // with the lane the walls move on
        Face,        // a wall's front
        Rim,         // the sides of its hole
        TargetFill,  // the shape to take, as a glow
        TargetLine,  // the hole's outline
        Character,
    };

    struct Settings {
        Part part = Part::Floor;
        Color color = Color(1, 1, 1);
        float alpha = 1.0f;
        float shiftZ = 0.0f;       // moves what is drawn along z
        // the hole: its depth texture, the rectangle of the x-y plane the texture covers, and the margin
        GLuint holeDepth = 0;
        float areaX = 0.0f, areaY = 0.0f, areaWidth = 1.0f, areaHeight = 1.0f;
        float margin = 1.0f;
        // the character outside the hole turns into this colour, by this share (0: not at all)
        Color misfitColor = Color(1, 0, 0);
        float misfit = 0.0f;
        // the arena
        float unit = 1.0f;         // the character's height: patterns scale with it
        Vector middle;             // the middle of the character; its z is where the walls are scored
        float laneHalfWidth = 1.0f;
        float shadowX = 1.0f, shadowZ = 1.0f;  // the half axes of the character's shadow on the floor
        Color background;          // what is far away fades into it
        float fadeStart = 1.0f, fadeEnd = 2.0f;  // distances from the camera
    };
    Settings settings;

    GameShader();
    ~GameShader() override;
    GameShader(const GameShader&) = delete;
    GameShader& operator=(const GameShader&) = delete;
    void activate(const BaseCamera& camera) const override;  // with the settings

private:
    struct Locations {
        GLint model, viewProj, shiftZ, part, eye, color, alpha, holeDepth, area, margin, misfitColor, misfit;
        GLint unit, middle, laneHalfWidth, shadow, background, fade;
    } m_At;
};
