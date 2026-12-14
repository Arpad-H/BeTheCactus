#include <GL/glew.h>

#include "GameRun.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <memory>
#include <system_error>
#include <vector>

#include <imgui.h>
#include <imgui_impl_opengl3.h>

#include "AssetPath.h"
#include "DeformableModel.h"
#include "GameOverlay.h"
#include "GameScene.h"
#include "ImageFile.h"
#include "Metrics.h"
#include "MocapDriver.h"
#include "ModelFactory.h"
#include "OffscreenTarget.h"
#include "SessionLog.h"
#include "WallGame.h"

namespace {

using Clock = std::chrono::steady_clock;

double milliseconds(Clock::time_point from) { return std::chrono::duration<double, std::milli>(Clock::now() - from).count(); }

// The face of a wall: the wall dark, the hole light with the shape it was made from in white, the
// character green inside the hole and red in the wall.
bool writeWallImage(const std::string& path, const WallGame::Wall& wall, const std::vector<std::vector<int>>& silhouette) {
    const Hole& hole = wall.hole;
    const int width = hole.grid.width, height = hole.grid.height;
    std::vector<bool> covered(hole.grid.size(), false);
    for (const std::vector<int>& part : silhouette)
        for (int k : part) covered[static_cast<std::size_t>(k)] = true;
    std::vector<uint8_t> rgb(static_cast<std::size_t>(width) * height * 3);
    for (int j = 0; j < height; ++j) {
        for (int i = 0; i < width; ++i) {
            const std::size_t k = static_cast<std::size_t>(j) * width + i;
            const bool inHole = hole.depth[k] >= 0.0f, inShape = hole.depth[k] >= hole.margin, character = covered[k];
            uint8_t c[3] = { 60, 66, 84 };
            if (character && inHole) c[0] = 70, c[1] = 170, c[2] = 90;
            else if (character) c[0] = 230, c[1] = 50, c[2] = 40;
            else if (inShape) c[0] = c[1] = c[2] = 255;
            else if (inHole) c[0] = 205, c[1] = 212, c[2] = 225;
            std::copy(c, c + 3, &rgb[(static_cast<std::size_t>(height - 1 - j) * width + i) * 3]);
        }
    }
    return writePng(path, width, height, rgb);
}

// Draws the game as the window does, but into pictures.
class Film {
public:
    Film(const std::string& dir, int width, int height) : m_Dir(dir), m_Width(width), m_Height(height), m_Target(width, height, 4) {
        ImGui::CreateContext();
        ImGui::GetIO().IniFilename = nullptr;  // no window layout to keep
        ImGui_ImplOpenGL3_Init("#version 410");
        m_Overlay = std::make_unique<GameOverlay>();
    }
    ~Film() {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui::DestroyContext();
    }
    Film(const Film&) = delete;
    Film& operator=(const Film&) = delete;

    bool ready() const { return m_Target.complete(); }
    void draw(const WallGame& game, DeformableModel& model, const MocapDriver& driver, float step) {
        m_Target.bind();
        m_Scene.draw(game, model, driver.meshPath(), m_Width, m_Height);
        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(static_cast<float>(m_Width), static_cast<float>(m_Height));
        io.DeltaTime = step;
        ImGui_ImplOpenGL3_NewFrame();
        ImGui::NewFrame();
        m_Overlay->draw(game, driver, io.DisplaySize.x, io.DisplaySize.y, true);
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glFinish();  // so that the time it took includes the GPU's work
        if (const GLenum problem = glGetError()) std::fprintf(stderr, "OpenGL error 0x%x while drawing\n", static_cast<unsigned int>(problem));
    }
    bool save() {  // what was drawn last, as the next picture
        char name[32];
        std::snprintf(name, sizeof name, "/frame_%05d.png", ++m_Pictures);
        if (writePng(m_Dir + name, m_Width, m_Height, m_Target.pixels())) return true;
        std::fprintf(stderr, "Cannot write %s%s\n", m_Dir.c_str(), name);
        return false;
    }
    int pictures() const { return m_Pictures; }

private:
    std::string m_Dir;
    int m_Width, m_Height, m_Pictures = 0;
    OffscreenTarget m_Target;
    GameScene m_Scene;
    std::unique_ptr<GameOverlay> m_Overlay;
};

// How one variant got through the level. Fit and fill are in %.
struct Result {
    std::string variant;
    int walls = 0, passed = 0;
    double fitMean = 0.0, fitLow = 100.0, fillMean = 0.0, fillLow = 100.0;
    ShapeSummary shape;  // over every frame while the walls came
    double solveMs = 0.0;
};

void printResults(const std::vector<Result>& results) {
    std::printf("\n%-6s | %-8s | %-15s | %-15s | %-15s | %-18s | %-13s | %-30s | %s\n", "", "passed", "fit mean/lowest",
                "fill", "volume %", "isometric mean/max", "conformal deg", "self-intersections", "solve ms");
    for (const Result& r : results) {
        char passed[24], crossings[40];
        std::snprintf(passed, sizeof passed, "%d of %d", r.passed, r.walls);
        std::snprintf(crossings, sizeof crossings, "%.1f %% of frames, at most %d", 100.0 * r.shape.crossingShare(), r.shape.mostCrossings);
        std::printf("%-6s | %-8s | %6.2f / %6.2f | %6.2f / %6.2f | %6.2f - %6.2f | %8.4f / %7.4f | %5.2f / %5.2f | %-30s | %8.3f\n",
                    r.variant.c_str(), passed, r.fitMean, r.fitLow, r.fillMean, r.fillLow, r.shape.volumeLow, r.shape.volumeHigh,
                    r.shape.isometricMean, r.shape.isometricHigh, r.shape.conformalMean, r.shape.conformalHigh, crossings, r.solveMs);
    }
    std::printf("(fit and fill at the walls' arrival, the shape and the solve time over all frames while the walls came)\n");
}

}  // namespace

int runGame(const PlaybackOptions& options) {
    std::string error;
    WallLevel level;
    if (!level.load(resolveLevelPath(options.level), error)) {
        std::fprintf(stderr, "Cannot read the level %s: %s\n", options.level.c_str(), error.c_str());
        return 1;
    }
    std::ofstream csv;
    if (!options.csvPath.empty()) {
        csv.open(utf8ToPath(options.csvPath), std::ios::binary);
        if (!csv) {
            std::fprintf(stderr, "Cannot write %s\n", options.csvPath.c_str());
            return 1;
        }
        csv << "variant,frame,time_s,next_wall,volume_pct,isometric,conformal_deg,self_intersections";
        for (std::size_t i = 0; i < level.walls.size(); ++i) csv << ",fit_" << i + 1 << ",fill_" << i + 1;
        csv << "\n";
    }
    SessionLog log;
    if (!options.logFolder.empty() && !log.start(options.logFolder, 0, error)) {
        std::fprintf(stderr, "Cannot write the log: %s\n", error.c_str());
        return 1;
    }
    if (!options.imageDir.empty()) {
        std::error_code ignored;  // a folder that cannot be made shows up as a file that cannot be written
        std::filesystem::create_directories(utf8ToPath(options.imageDir), ignored);
    }

    std::vector<std::string> variants = options.variants;
    std::unique_ptr<Film> film;
    if (!options.filmDir.empty()) {
        std::error_code ignored;
        std::filesystem::create_directories(utf8ToPath(options.filmDir), ignored);
        film = std::make_unique<Film>(options.filmDir, options.filmWidth, options.filmHeight);
        if (!film->ready()) {
            std::fprintf(stderr, "Cannot draw pictures of %d x %d pixels\n", options.filmWidth, options.filmHeight);
            return 1;
        }
        if (variants.size() > 1) std::fprintf(stderr, "A film shows one deformer: %s\n", variants.front().c_str());
        variants.resize(1);
    }

    const std::string meshPath = ResolveMeshPath(options.mesh);
    bool first = true;
    std::vector<Result> results;
    for (const std::string& variant : variants) {
        std::unique_ptr<DeformableModel> model;
        try {
            model = CreateModelQuietly(variant, meshPath);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "Cannot load %s: %s\n", meshPath.c_str(), e.what());
            return 1;
        }
        MocapDriver driver;
        driver.setIterationsPerFrame(options.iterations);
        driver.setModel(model.get(), meshPath);
        if (!driver.loadClip(options.clip, error)) {
            std::fprintf(stderr, "Cannot read %s: %s\n", options.clip.c_str(), error.c_str());
            return 1;
        }
        if (!applyDriverOptions(driver, options, error)) {
            std::fprintf(stderr, "%s\n", error.c_str());
            return 1;
        }
        driver.setActive(true);
        WallGame game;
        const std::string holes = options.holes.empty() ? variant : options.holes;
        if (!game.start(level, driver, *model, holes, error)) {
            std::fprintf(stderr, "Cannot play %s: %s\n", level.name.c_str(), error.c_str());
            return 1;
        }
        const bool withClip = level.timing == WallLevel::Timing::Clip;
        if (first) {
            first = false;
            printPlaybackSetup(driver, *model, meshPath);
            std::printf("Level:   %s (%s): %zu walls, %s; passed from fit %.0f %% and fill %.0f %%\n", level.name.c_str(),
                        pathToUtf8(utf8ToPath(level.path).filename()).c_str(), level.walls.size(),
                        withClip ? "each comes with its frame of the clip" : "one after the other", level.pass, level.fill);
            std::printf("Iterations per frame: %d (ARAP; LBS has none)\n", options.iterations);
        }

        const Clock::time_point holesStart = Clock::now();
        const float step = driver.clip()->frameTime();
        while (game.phase() == WallGame::Phase::Preparing) {
            if (film) {
                film->draw(game, *model, driver, step);
                if (!film->save()) return 1;
            }
            game.update(0.0f);
        }
        std::printf("\n%s: %zu holes made in %.0f ms%s\n%5s %7s %8s %10s  %-17s %-17s\n", variant.c_str(), game.walls().size(),
                    milliseconds(holesStart), holes == variant ? "" : (", of the shape " + holes + " gives").c_str(), "wall", "hole of",
                    "margin", "arrives at", "fit (worst part)", "fill (worst part)");

        Result result;
        result.variant = variant;
        double gameMs = 0.0, gameMaxMs = 0.0;
        std::vector<double> frameMs;  // with a film: solving, scoring and drawing
        int frames = 0;
        SessionLog::Round round;
        round.character = fileStem(meshPath);
        round.deformer = variant;
        round.level = fileStem(level.path);
        log.beginRound(round);
        while (game.phase() == WallGame::Phase::Running) {
            std::vector<bool> before;
            for (const WallGame::Wall& wall : game.walls()) before.push_back(wall.scored);
            const Clock::time_point frameStart = Clock::now();
            const bool newPose = driver.update(step);
            const Clock::time_point start = Clock::now();
            game.update(step);
            const double ms = milliseconds(start);
            gameMs += ms;
            gameMaxMs = std::max(gameMaxMs, ms);
            log.update(game, driver, *model, 0.0f, newPose);  // there are no images to measure
            if (film) {
                film->draw(game, *model, driver, step);
                frameMs.push_back(milliseconds(frameStart));
                if (frames % options.filmEvery == 0 && !film->save()) return 1;
            }
            ++frames;
            const ShapeMeasures shape = measureShape(*model);
            result.shape.add(shape);
            result.solveMs += model->lastSolveStats().setupMs + model->lastSolveStats().iterateMs;

            for (std::size_t i = 0; i < game.walls().size(); ++i) {
                const WallGame::Wall& wall = game.walls()[i];
                if (!wall.scored || before[i]) continue;
                const WallGame::Score& score = wall.score;
                ++result.walls;
                if (wall.passed) ++result.passed;
                result.fitMean += 100.0 * score.fit;
                result.fillMean += 100.0 * score.fill;
                result.fitLow = std::min(result.fitLow, 100.0 * score.fit);
                result.fillLow = std::min(result.fillLow, 100.0 * score.fill);
                auto part = [&](float share, int p) { return share < 1.0f ? game.parts()[static_cast<std::size_t>(p)].joint.c_str() : ""; };
                std::printf("%5zu %7d %7.1f%% %9.2fs %7.2f%% %-9s %7.2f%% %-9s %s\n", i + 1, wall.spec.frame, wall.spec.margin, wall.arrival,
                            100.0f * score.fit, part(score.fit, score.worst), 100.0f * score.fill, part(score.fill, score.emptiest),
                            wall.passed ? "passed" : (100.0f * score.fit < level.pass ? "hit the wall" : "left a gap"));
                if (options.imageDir.empty()) continue;
                char name[64];
                std::snprintf(name, sizeof name, "/%s_wall%02zu.png", variant.c_str(), i + 1);
                if (!writeWallImage(options.imageDir + name, wall, game.silhouette())) {
                    std::fprintf(stderr, "Cannot write %s%s\n", options.imageDir.c_str(), name);
                    return 1;
                }
            }
            if (csv.is_open()) {
                csv << variant << ',' << driver.player().frame() << ',' << game.clock() << ',' << game.nextWall() + 1;
                char cells[96];
                std::snprintf(cells, sizeof cells, ",%.4f,%.6f,%.4f,%d", shape.volume, shape.isometric, shape.conformal, shape.selfIntersections);
                csv << cells;
                for (const WallGame::Wall& wall : game.walls()) {
                    const WallGame::Score score = game.scoreIn(wall);
                    std::snprintf(cells, sizeof cells, ",%.5f,%.5f", score.fit, score.fill);
                    csv << cells;
                }
                csv << "\n";
            }
        }
        result.fitMean /= std::max(result.walls, 1);
        result.fillMean /= std::max(result.walls, 1);
        result.solveMs /= std::max(frames, 1);
        results.push_back(result);
        std::printf("%s: passed %d of %d, average fit %.2f %%, lowest %.2f %%; the game took %.2f ms per frame (at most %.2f)\n",
                    variant.c_str(), result.passed, result.walls, result.fitMean, result.fitLow, gameMs / std::max(frames, 1), gameMaxMs);
        if (film && !frameMs.empty()) {
            for (int i = 0; i < static_cast<int>(2.0f / step); ++i) {  // the result at the end, for two seconds
                driver.update(step);
                game.update(step);
                film->draw(game, *model, driver, step);
                if (i % options.filmEvery == 0 && !film->save()) return 1;
            }
            const std::size_t slow = static_cast<std::size_t>(std::count_if(frameMs.begin(), frameMs.end(), [](double ms) { return ms > 1000.0 / 60.0; }));
            double sum = 0.0;
            for (double ms : frameMs) sum += ms;
            std::sort(frameMs.begin(), frameMs.end());
            std::printf("Film: %d pictures of %d x %d in %s, one for every %.0f ms\n", film->pictures(), options.filmWidth, options.filmHeight,
                        options.filmDir.c_str(), 1000.0 * step * options.filmEvery);
            std::printf("A frame took %.1f ms (95 %%: %.1f, at most %.1f) to solve, score and draw; %zu of %zu took longer than at 60 fps\n",
                        sum / static_cast<double>(frameMs.size()), frameMs[(frameMs.size() - 1) * 95 / 100], frameMs.back(), slow, frameMs.size());
        }
        game.stop();  // before the model goes
        driver.setActive(false);
    }
    printResults(results);
    if (csv.is_open()) std::printf("Wrote %s\n", options.csvPath.c_str());
    if (log.on()) std::printf("%s %s\n", log.failed() ? "The log is incomplete:" : "Wrote the log", log.folder().c_str());
    return 0;
}
