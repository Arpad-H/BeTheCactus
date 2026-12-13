#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

class DeformableModel;
class GameShader;
class WallGame;

// Draws the wall game: the walls come from behind the character toward a fixed camera in front of it, so
// the player always sees the next hole around the character. At the character, the next hole is also
// drawn as an outline (the shape to take), and the parts of the character outside of it turn red.
//
// The camera has a long lens. Near the character the picture is almost the projection along z that the
// game scores, and at a wall's arrival it is the same: the hole and its outline lie in one plane then.
class GameScene {
public:
    GameScene();
    ~GameScene();
    GameScene(const GameScene&) = delete;
    GameScene& operator=(const GameScene&) = delete;

    bool showTarget = true;  // the next hole's outline at the character
    bool showMisfit = true;  // what is outside the next hole turns red

    // Draws the game's current state over the whole bound framebuffer of this size in pixels. 'model' is the
    // character the game plays with; its colour follows from the mesh's file name.
    void draw(const WallGame& game, DeformableModel& model, const std::string& meshPath, int width, int height);

private:
    // What the GPU keeps of a wall: the hole's depth, and the sides of the hole around z = 0.
    struct WallBuffers {
        unsigned int depth = 0, vertexArray = 0, vertices = 0;
        int vertexCount = 0;
    };
    const WallBuffers& buffersOf(const WallGame& game, std::size_t wall);
    void useHoleOf(const WallGame& game, std::size_t wall);  // the shader's hole settings
    void release();

    std::unique_ptr<GameShader> m_Shader;
    std::vector<WallBuffers> m_Walls;
    int m_Level = -1;  // the started level the buffers belong to (WallGame::startCount())
};
