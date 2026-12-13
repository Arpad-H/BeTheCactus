#include <GL/glew.h>

#include "GameScene.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <numeric>

#include "AssetPath.h"
#include "Camera.h"
#include "DeformableModel.h"
#include "Shaders/GameShader.h"
#include "WallGame.h"

namespace {

const float kViewAngle = 22.0f * 3.14159265f / 180.0f;  // vertical; narrow, so that there is little perspective
const float kRoomAbove = 1.32f, kRoomBeside = 1.12f;    // what is visible at the character, in wall heights and widths
const float kPictureRise = 0.045f;     // the picture's middle is this much higher, in picture heights: room for the score below
const float kCameraRise = 0.12f;       // the camera's height over the wall's middle, in camera distances
const float kStartDistance = 2.2f;     // a wall appears this far behind the character, in camera distances
const float kWallThickness = 0.10f;    // in character heights

const Color kBackground(0.065f, 0.080f, 0.130f);
const Color kFloor(0.130f, 0.155f, 0.240f);
const Color kWall(0.46f, 0.50f, 0.82f);
const Color kPassed(0.25f, 0.78f, 0.45f);
const Color kHit(0.90f, 0.27f, 0.22f);
const Color kTargetFits(0.40f, 1.00f, 0.60f);
const Color kTargetMisses(1.00f, 0.74f, 0.25f);
const Color kMisfit(1.00f, 0.13f, 0.10f);

Color characterColor(const std::string& meshPath) {
    static const struct {
        const char* name;
        Color color;
    } known[] = {
        { "cactus", Color(0.36f, 0.72f, 0.36f) },
        { "teapot", Color(0.95f, 0.92f, 0.84f) },
        { "bunny", Color(0.86f, 0.70f, 0.55f) },
        { "starfish", Color(1.00f, 0.58f, 0.30f) },
    };
    std::string name = pathToUtf8(utf8ToPath(meshPath).stem());
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    for (const auto& entry : known)
        if (name == entry.name) return entry.color;
    return Color(0.80f, 0.82f, 0.88f);
}

float smoothstep(float from, float to, float x) {
    const float t = std::clamp((x - from) / (to - from), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// In front of the character, so far away that a whole wall is visible when it arrives there.
class GameCamera : public BaseCamera {
public:
    GameCamera(const WallGame::Arena& arena, float aspect) {
        const SilhouetteGrid& grid = arena.grid;
        const float wallWidth = grid.cell * static_cast<float>(grid.width - 1), wallHeight = grid.cell * static_cast<float>(grid.height - 1);
        const float visible = std::max(wallHeight * kRoomAbove, wallWidth * kRoomBeside / aspect);
        distance = 0.5f * visible / std::tan(0.5f * kViewAngle);
        const Vector target(grid.x0 + 0.5f * wallWidth, grid.y0 + 0.5f * wallHeight, arena.middle.Z);
        m_Position = target + Vector(0.0f, kCameraRise * distance, distance);
        m_View.identity();
        m_View.lookAt(target, Vector(0.0f, 1.0f, 0.0f), m_Position);
        m_Projection.perspective(kViewAngle, aspect, 0.05f * distance, (2.0f + 2.0f * kStartDistance) * distance);
        m_Projection.m12 = -2.0f * kPictureRise;  // moves the whole picture up, without tilting the camera
    }
    void update(bool) override {}
    const Engine::Matrix& getViewMatrix() const override { return m_View; }
    const Engine::Matrix& getProjectionMatrix() const override { return m_Projection; }
    Vector position() const override { return m_Position; }

    float distance = 1.0f;  // from the character

private:
    Vector m_Position;
    Engine::Matrix m_View, m_Projection;
};

// The rectangle of the x-y plane that the walls cover, at this z.
void drawWallQuad(const SilhouetteGrid& grid, float z) {
    const float x1 = grid.x(grid.width - 1), y1 = grid.y(grid.height - 1);
    glBegin(GL_TRIANGLE_STRIP);
    glVertex3f(grid.x0, grid.y0, z);
    glVertex3f(x1, grid.y0, z);
    glVertex3f(grid.x0, y1, z);
    glVertex3f(x1, y1, z);
    glEnd();
}

}  // namespace

GameScene::GameScene() : m_Shader(std::make_unique<GameShader>()) {}

GameScene::~GameScene() { release(); }

void GameScene::release() {
    for (WallBuffers& wall : m_Walls) {
        glDeleteTextures(1, &wall.depth);
        glDeleteBuffers(1, &wall.vertices);
        glDeleteVertexArrays(1, &wall.vertexArray);
    }
    m_Walls.clear();
}

const GameScene::WallBuffers& GameScene::buffersOf(const WallGame& game, std::size_t wall) {
    WallBuffers& buffers = m_Walls[wall];
    if (buffers.depth) return buffers;
    const Hole& hole = game.walls()[wall].hole;

    glGenTextures(1, &buffers.depth);
    glBindTexture(GL_TEXTURE_2D, buffers.depth);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, hole.grid.width, hole.grid.height, 0, GL_RED, GL_FLOAT, hole.depth.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    // the sides of the hole: each piece of its edge drawn out through the wall's thickness, two triangles
    const std::vector<HoleEdgePoint> edge = holeEdge(hole);
    const float half = 0.5f * kWallThickness * game.arena().height;
    std::vector<float> data;
    data.reserve(edge.size() * 18);
    auto add = [&](const HoleEdgePoint& p, float z) { data.insert(data.end(), { p.x, p.y, z, p.nx, p.ny, 0.0f }); };
    for (std::size_t k = 0; k + 1 < edge.size(); k += 2) {
        const HoleEdgePoint &a = edge[k], &b = edge[k + 1];
        add(a, half), add(b, half), add(b, -half);
        add(a, half), add(b, -half), add(a, -half);
    }
    buffers.vertexCount = static_cast<int>(data.size() / 6);
    glGenVertexArrays(1, &buffers.vertexArray);
    glGenBuffers(1, &buffers.vertices);
    glBindVertexArray(buffers.vertexArray);
    glBindBuffer(GL_ARRAY_BUFFER, buffers.vertices);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(data.size() * sizeof(float)), data.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), reinterpret_cast<const void*>(3 * sizeof(float)));
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    return buffers;
}

void GameScene::useHoleOf(const WallGame& game, std::size_t wall) {
    const Hole& hole = game.walls()[wall].hole;
    const SilhouetteGrid& grid = hole.grid;
    GameShader::Settings& s = m_Shader->settings;
    s.holeDepth = buffersOf(game, wall).depth;
    s.areaX = grid.x0 - 0.5f * grid.cell;  // the sample points are the middles of the texels
    s.areaY = grid.y0 - 0.5f * grid.cell;
    s.areaWidth = grid.cell * static_cast<float>(grid.width);
    s.areaHeight = grid.cell * static_cast<float>(grid.height);
    s.margin = std::max(hole.margin, 1e-6f);
}

void GameScene::draw(const WallGame& game, DeformableModel& model, const std::string& meshPath, int width, int height) {
    if (width <= 0 || height <= 0) return;  // minimized
    if (m_Level != game.startCount()) {  // another level: its walls come as they are needed
        release();
        m_Walls.resize(game.walls().size());
        m_Level = game.startCount();
    }
    const WallGame::Arena& arena = game.arena();
    const SilhouetteGrid& grid = arena.grid;
    const GameCamera camera(arena, static_cast<float>(width) / static_cast<float>(height));
    const float start = kStartDistance * camera.distance;

    const GLboolean culling = glIsEnabled(GL_CULL_FACE);
    glViewport(0, 0, width, height);
    glClearColor(kBackground.R, kBackground.G, kBackground.B, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    GameShader::Settings& s = m_Shader->settings;
    s = GameShader::Settings();
    s.unit = arena.height;
    s.middle = arena.middle;
    s.laneHalfWidth = 0.5f * grid.cell * static_cast<float>(grid.width - 1);
    s.shadowX = 0.30f * arena.height + 0.2f * s.laneHalfWidth;
    s.shadowZ = 0.12f * arena.height + 0.5f * arena.depth;
    s.background = kBackground;
    s.fadeStart = camera.distance + 0.45f * start;
    s.fadeEnd = camera.distance + 1.05f * start;
    s.misfitColor = kMisfit;
    Engine::Matrix identity;
    identity.identity();
    auto use = [&](GameShader::Part part, const Color& color, float alpha) {
        s.part = part;
        s.color = color;
        s.alpha = alpha;
        m_Shader->modelTransform(identity);
        m_Shader->activate(camera);
    };

    // ---- the floor
    use(GameShader::Part::Floor, kFloor, 1.0f);
    const float side = 6.0f * camera.distance, back = arena.middle.Z - 1.2f * start, front = arena.middle.Z + camera.distance;
    glBegin(GL_TRIANGLE_STRIP);
    glVertex3f(arena.middle.X - side, arena.floor, back);
    glVertex3f(arena.middle.X - side, arena.floor, front);
    glVertex3f(arena.middle.X + side, arena.floor, back);
    glVertex3f(arena.middle.X + side, arena.floor, front);
    glEnd();

    // ---- the walls, the farthest first
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < game.walls().size(); ++i)
        if (game.visible(game.walls()[i])) order.push_back(i);
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return game.distance(game.walls()[a]) > game.distance(game.walls()[b]);
    });
    auto drawWall = [&](std::size_t i) {
        const WallGame::Wall& wall = game.walls()[i];
        const float distance = game.distance(wall);
        const WallBuffers& buffers = buffersOf(game, i);
        useHoleOf(game, i);
        s.shiftZ = arena.middle.Z - distance * start;
        Color color = kWall;
        float alpha = 1.0f - smoothstep(0.92f, 1.0f, distance);
        if (wall.scored) {  // through: it shows the result and fades, so that the character stays visible
            color = wall.passed ? kPassed : kHit;
            const float since = -distance * wall.spec.approach / WallGame::kFadeTime;
            alpha = 0.75f * (1.0f - smoothstep(0.0f, 1.0f, since));
        }
        use(GameShader::Part::Rim, color, alpha);
        glBindVertexArray(buffers.vertexArray);
        glDrawArrays(GL_TRIANGLES, 0, buffers.vertexCount);
        glBindVertexArray(0);
        use(GameShader::Part::Face, color, alpha);
        drawWallQuad(grid, 0.5f * kWallThickness * arena.height);
        s.shiftZ = 0.0f;
    };
    for (std::size_t i : order)
        if (!game.walls()[i].scored) drawWall(i);

    // ---- the character, red where it is outside the hole: the next one, or the one that just hit it
    const int next = game.nextWall(), last = game.lastWall();
    const bool coming = next >= 0 && game.visible(game.walls()[static_cast<std::size_t>(next)]);
    const float distance = coming ? game.distance(game.walls()[static_cast<std::size_t>(next)]) : 1.0f;
    s.misfit = 0.0f;
    if (showMisfit && last >= 0 && game.visible(game.walls()[static_cast<std::size_t>(last)])) {
        const WallGame::Wall& wall = game.walls()[static_cast<std::size_t>(last)];
        useHoleOf(game, static_cast<std::size_t>(last));
        if (!wall.passed) s.misfit = 1.0f - smoothstep(0.3f, 1.0f, -game.distance(wall) * wall.spec.approach / WallGame::kFadeTime);
    } else if (showMisfit && coming) {
        useHoleOf(game, static_cast<std::size_t>(next));
        s.misfit = 0.85f * (1.0f - smoothstep(0.45f, 0.85f, distance));
    }
    const bool fits = game.wouldPass(game.scoreNow());
    const Color targetColor = fits ? kTargetFits : kTargetMisses;
    const float targetAlpha = 1.0f - smoothstep(0.85f, 1.0f, distance);
    const float misfit = s.misfit;
    if (showTarget && coming) {  // behind the character's front half, so that it stays readable
        GameShader::Settings before = s;
        useHoleOf(game, static_cast<std::size_t>(next));
        glDepthMask(GL_FALSE);
        use(GameShader::Part::TargetFill, targetColor, 0.22f * targetAlpha);
        drawWallQuad(grid, arena.middle.Z);
        glDepthMask(GL_TRUE);
        s = before;
    }
    s.part = GameShader::Part::Character;
    s.color = characterColor(meshPath);
    s.alpha = 1.0f;
    s.misfit = misfit;
    BaseShader* shader = model.shader();
    model.shader(m_Shader.get());
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    model.draw(camera);
    glDisable(GL_CULL_FACE);
    model.shader(shader);

    // ---- in front of the character: the target's outline and the walls that are through
    if (showTarget && coming) {
        useHoleOf(game, static_cast<std::size_t>(next));
        glDisable(GL_DEPTH_TEST);
        use(GameShader::Part::TargetLine, targetColor, targetAlpha);
        drawWallQuad(grid, arena.middle.Z);
        glEnable(GL_DEPTH_TEST);
    }
    for (std::size_t i : order)
        if (game.walls()[i].scored) drawWall(i);

    if (culling) glEnable(GL_CULL_FACE);
}
