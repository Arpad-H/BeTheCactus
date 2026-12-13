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

#include "AssetPath.h"
#include "DeformableModel.h"
#include "ImageFile.h"
#include "MocapDriver.h"
#include "ModelFactory.h"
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
        csv << "variant,frame,time_s,next_wall";
        for (std::size_t i = 0; i < level.walls.size(); ++i) csv << ",fit_" << i + 1 << ",fill_" << i + 1;
        csv << "\n";
    }
    if (!options.imageDir.empty()) {
        std::error_code ignored;  // a folder that cannot be made shows up as a file that cannot be written
        std::filesystem::create_directories(utf8ToPath(options.imageDir), ignored);
    }

    const std::string meshPath = ResolveMeshPath(options.mesh);
    bool first = true;
    for (const std::string& variant : options.variants) {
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
        if (!game.start(level, driver, *model, variant, error)) {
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
            std::printf("Iterations per frame: %d\n", options.iterations);
        }

        const Clock::time_point holesStart = Clock::now();
        while (game.phase() == WallGame::Phase::Preparing) game.update(0.0f);
        std::printf("\n%s: %zu holes made in %.0f ms\n%5s %7s %8s %10s  %-17s %-17s\n", variant.c_str(), game.walls().size(),
                    milliseconds(holesStart), "wall", "hole of", "margin", "arrives at", "fit (worst part)", "fill (worst part)");

        const float step = driver.clip()->frameTime();
        double gameMs = 0.0, gameMaxMs = 0.0, worst = 1.0;
        int frames = 0;
        while (game.phase() == WallGame::Phase::Running) {
            std::vector<bool> before;
            for (const WallGame::Wall& wall : game.walls()) before.push_back(wall.scored);
            driver.update(step);
            const Clock::time_point start = Clock::now();
            game.update(step);
            const double ms = milliseconds(start);
            gameMs += ms;
            gameMaxMs = std::max(gameMaxMs, ms);
            ++frames;

            for (std::size_t i = 0; i < game.walls().size(); ++i) {
                const WallGame::Wall& wall = game.walls()[i];
                if (!wall.scored || before[i]) continue;
                const WallGame::Score& score = wall.score;
                worst = std::min(worst, static_cast<double>(score.fit));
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
                char cells[48];
                for (const WallGame::Wall& wall : game.walls()) {
                    const WallGame::Score score = game.scoreIn(wall);
                    std::snprintf(cells, sizeof cells, ",%.5f,%.5f", score.fit, score.fill);
                    csv << cells;
                }
                csv << "\n";
            }
        }
        std::printf("%s: passed %d of %zu, average fit %.2f %%, lowest %.2f %%; the game took %.2f ms per frame (at most %.2f)\n",
                    variant.c_str(), game.passedCount(), game.walls().size(), 100.0f * game.averageFit(), 100.0 * worst,
                    gameMs / std::max(frames, 1), gameMaxMs);
        game.stop();  // before the model goes
        driver.setActive(false);
    }
    if (csv.is_open()) std::printf("Wrote %s\n", options.csvPath.c_str());
    return 0;
}
