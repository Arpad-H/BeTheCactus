#include "Playback.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <system_error>
#include <memory>

#include "AssetPath.h"
#include "DeformableModel.h"
#include "Metrics.h"
#include "MocapDriver.h"
#include "ModelFactory.h"

namespace {

using Clock = std::chrono::steady_clock;

struct VariantResult {
    std::string variant;
    int frames = 0;
    double seconds = 0.0;                         // wall time of the whole run
    double firstMs = 0.0;                         // first frame, includes the factorization
    double meanMs = 0.0, p95Ms = 0.0, maxMs = 0.0;  // the other frames
    double volumeMin = 0.0, volumeMax = 0.0;      // % of the rest volume
    double isoMean = 0.0, isoMax = 0.0;
    double confMean = 0.0, confMax = 0.0;         // degrees
    double jumpMax = 0.0;                         // largest vertex move between two frames (from frame 2 on), % of the diagonal
    int jumpFrame = 0;
    int jumpVertex = 0;
    Vector jumpRest;                              // rest position of that vertex
    double targetJumpMax = 0.0;                   // the same for the targets (the input), from frame 2 on
    double dispMax = 0.0;                         // largest distance from the rest pose, % of the diagonal
};

double percentile(std::vector<double> values, double p) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const std::size_t rank = static_cast<std::size_t>(std::ceil(p * static_cast<double>(values.size())));
    return values[std::clamp<std::size_t>(rank, 1, values.size()) - 1];
}

// The mesh in solver vertex ids (the ids binding files use), so a vertex's line number is its id + 1.
bool writeObj(const std::string& utf8Path, const DeformableModel& model, const std::vector<Vector>& positions) {
    std::ofstream out(utf8ToPath(utf8Path), std::ios::binary);
    if (!out) return false;
    char line[96];
    for (const Vector& p : positions) {
        std::snprintf(line, sizeof line, "v %.6f %.6f %.6f\n", p.X, p.Y, p.Z);
        out << line;
    }
    for (int t = 0; t < model.getTriangleCount(); ++t) {
        const DeformableModel::Triangle tri = model.getTriangle(t);
        out << "f " << tri.x + 1 << ' ' << tri.y + 1 << ' ' << tri.z + 1 << '\n';
    }
    return static_cast<bool>(out);
}

}  // namespace

bool applyDriverOptions(MocapDriver& driver, const PlaybackOptions& options, std::string& error) {
    const bool usable = options.bindingPath.empty() || driver.loadBinding(options.bindingPath, error);
    if (!usable) error = "Cannot use the binding " + options.bindingPath + ": " + error;
    if (options.mapping == "mirror") driver.setMapping(MocapMapping::Mirror);
    if (options.mapping == "anatomical") driver.setMapping(MocapMapping::Anatomical);
    if (options.scale > 0.0f) driver.setScale(options.scale);
    if (options.followTurns) driver.setIgnoreTurns(false);
    return usable;
}

void printPlaybackSetup(const MocapDriver& driver, const DeformableModel& model, const std::string& meshPath) {
    const MotionClip& clip = *driver.clip();
    const MocapBinding& b = driver.binding();
    std::printf("Clip:    %s: %d joints, %d frames at %.1f fps (%.1f s)\n",
                pathToUtf8(utf8ToPath(driver.clipPath()).filename()).c_str(), clip.skeleton().size(),
                clip.frameCount(), 1.0 / clip.frameTime(), clip.duration());
    std::printf("Mesh:    %s, %d solver vertices\n", pathToUtf8(utf8ToPath(meshPath).filename()).c_str(),
                model.mergedVertexCount());
    std::printf("Axes:    %s; %s mapping; body turns %s\n", driver.axesDescription().c_str(), mappingName(b.mapping),
                b.ignoreTurns ? "ignored" : "followed");
    std::printf("Scale:   %.4f (automatic %.4f x %.2f)\n", driver.motionScale(), driver.autoScale(), b.scale);
    std::printf("Binding: %s: %zu locked", driver.bindingOrigin().c_str(), b.locked.size());
    for (const BindingGroup& g : b.groups)
        std::printf("; %s (%s, %zu vertices)", g.joint.c_str(), groupModeName(g.mode), g.vertices.size());
    std::printf("\n");
    for (const std::string& w : driver.warnings()) std::printf("Warning: %s\n", w.c_str());
}

int runPlayback(const PlaybackOptions& options) {
    const std::string meshPath = ResolveMeshPath(options.mesh);
    std::ofstream csv;
    if (!options.csvPath.empty()) {
        csv.open(utf8ToPath(options.csvPath), std::ios::binary);
        if (!csv) {
            std::fprintf(stderr, "Cannot write %s\n", options.csvPath.c_str());
            return 1;
        }
        csv << "variant,frame,time_s,solve_ms,refactored,volume_pct,isometric,conformal_deg,max_jump_pct,max_jump_vertex,"
               "target_jump_pct,max_disp_pct\n";
    }
    if (!options.objFrames.empty()) {
        std::error_code ignored;  // a folder that cannot be made shows up as a file that cannot be written
        std::filesystem::create_directories(utf8ToPath(options.objDir), ignored);
    }

    MocapDriver driver;
    driver.setIterationsPerFrame(options.iterations);
    std::vector<VariantResult> results;
    std::string error;
    bool first = true;

    for (const std::string& variant : options.variants) {
        std::unique_ptr<DeformableModel> model;
        try {
            model = CreateModelQuietly(variant, meshPath);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "Cannot load %s: %s\n", meshPath.c_str(), e.what());
            return 1;
        }
        driver.setModel(model.get(), meshPath);

        if (first) {
            first = false;
            if (!driver.loadClip(options.clip, error)) {
                std::fprintf(stderr, "Cannot read %s: %s\n", options.clip.c_str(), error.c_str());
                return 1;
            }
            if (!applyDriverOptions(driver, options, error)) {
                std::fprintf(stderr, "%s\n", error.c_str());
                return 1;
            }
            printPlaybackSetup(driver, *model, meshPath);
            if (!options.saveBindingPath.empty()) {
                if (!driver.saveBinding(options.saveBindingPath, error)) {
                    std::fprintf(stderr, "Cannot save the binding to %s: %s\n", options.saveBindingPath.c_str(), error.c_str());
                    return 1;
                }
                std::printf("Saved the binding to %s\n", options.saveBindingPath.c_str());
            }
            if (!driver.ready()) {
                std::fprintf(stderr, "Nothing to drive: no binding group follows a joint of this clip.\n");
                return 1;
            }
            std::printf("Iterations per frame: %d (ARAP; LBS has none)\n\n", options.iterations);
        }

        driver.setActive(true);
        const MotionClip& clip = *driver.clip();
        const int frames = options.frames > 0 ? std::min(options.frames, clip.frameCount()) : clip.frameCount();
        const std::vector<Vector> rest = model->restPositions();
        Vector lo = rest[0], hi = rest[0];
        for (const Vector& v : rest) {
            lo = Vector(std::min(lo.X, v.X), std::min(lo.Y, v.Y), std::min(lo.Z, v.Z));
            hi = Vector(std::max(hi.X, v.X), std::max(hi.Y, v.Y), std::max(hi.Z, v.Z));
        }
        const double diagonal = (hi - lo).length();
        const double restVolume = calculateMeshVolume(*model, rest);

        VariantResult r;
        r.variant = variant;
        r.frames = frames;
        r.volumeMin = 1e300;
        r.volumeMax = -1e300;
        std::vector<double> solveMs;
        std::vector<Vector> previous = rest;
        std::vector<Vector> previousTargets;
        Pose pose;
        const Clock::time_point start = Clock::now();
        for (int f = 0; f < frames; ++f) {
            clip.computePose(f, pose);
            driver.applyPose(pose);
            const DeformableModel::SolveStats& stats = model->lastSolveStats();
            const double ms = stats.setupMs + stats.iterateMs;
            const std::vector<Vector>& current = model->currentPositions();

            const double volume = restVolume > 0.0 ? 100.0 * calculateMeshVolume(*model, current) / restVolume : 0.0;
            const double iso = calculateIsometricDistortion(*model, current, rest);
            const double conf = calculateConformalDistortion(*model, current, rest);
            double jump = 0.0, disp = 0.0, targetJump = 0.0;
            int jumpVertex = 0;
            for (std::size_t i = 0; i < current.size(); ++i) {
                const double step = (current[i] - previous[i]).length();
                if (step > jump) {
                    jump = step;
                    jumpVertex = static_cast<int>(i);
                }
                disp = std::max(disp, static_cast<double>((current[i] - rest[i]).length()));
            }
            const std::vector<Vector>& targets = driver.targets();
            for (std::size_t k = 0; k < targets.size(); ++k) {
                const Vector& before = previousTargets.empty() ? rest[driver.handles()[k]] : previousTargets[k];
                targetJump = std::max(targetJump, static_cast<double>((targets[k] - before).length()));
            }
            jump *= 100.0 / diagonal;
            disp *= 100.0 / diagonal;
            targetJump *= 100.0 / diagonal;
            previous = current;
            previousTargets = targets;

            if (f == 0) r.firstMs = ms;
            else solveMs.push_back(ms);
            r.volumeMin = std::min(r.volumeMin, volume);
            r.volumeMax = std::max(r.volumeMax, volume);
            r.isoMean += iso;
            r.isoMax = std::max(r.isoMax, iso);
            r.confMean += conf;
            r.confMax = std::max(r.confMax, conf);
            if (f > 1 && jump > r.jumpMax) {  // frame 1 may jump in the data: mocopi clips start with a T-pose
                r.jumpMax = jump;
                r.jumpFrame = f;
                r.jumpVertex = jumpVertex;
            }
            if (f > 1) r.targetJumpMax = std::max(r.targetJumpMax, targetJump);
            r.dispMax = std::max(r.dispMax, disp);
            if (std::find(options.objFrames.begin(), options.objFrames.end(), f) != options.objFrames.end()) {
                const std::string path = options.objDir + "/" + variant + "_" + std::to_string(f) + ".obj";
                if (!writeObj(path, *model, current)) {
                    std::fprintf(stderr, "Cannot write %s\n", path.c_str());
                    return 1;
                }
            }
            if (csv.is_open()) {
                char row[256];
                std::snprintf(row, sizeof row, "%s,%d,%.4f,%.4f,%d,%.4f,%.6f,%.4f,%.4f,%d,%.4f,%.4f\n", variant.c_str(),
                              f, f * static_cast<double>(clip.frameTime()), ms, stats.refactored ? 1 : 0, volume, iso,
                              conf, jump, jumpVertex, targetJump, disp);
                csv << row;
            }
        }
        r.seconds = std::chrono::duration<double>(Clock::now() - start).count();
        r.jumpRest = rest[r.jumpVertex];
        r.isoMean /= std::max(frames, 1);
        r.confMean /= std::max(frames, 1);
        for (double ms : solveMs) r.meanMs += ms;
        r.meanMs /= std::max<std::size_t>(solveMs.size(), 1);
        r.p95Ms = percentile(solveMs, 0.95);
        r.maxMs = solveMs.empty() ? 0.0 : *std::max_element(solveMs.begin(), solveMs.end());
        results.push_back(r);
        std::printf("%-6s %d frames in %.1f s\n", variant.c_str(), frames, r.seconds);

        driver.setActive(false);
        driver.setModel(nullptr, meshPath);  // the model is destroyed at the end of this iteration
    }

    std::printf("\n%-6s | %-23s | %7s | %-15s | %-17s | %-15s | %-26s | %-11s | %s\n", "", "solve ms mean/p95/max",
                "1st ms", "volume %", "isometric mean/max", "conformal deg", "max jump % (frame, vertex)",
                "target jump", "max disp %");
    for (const VariantResult& r : results)
        std::printf("%-6s | %6.3f / %6.3f / %6.3f | %7.2f | %6.2f - %6.2f | %7.4f / %7.4f | %6.2f / %6.2f | %7.3f (%5d, %5d) | %11.3f | %6.2f\n",
                    r.variant.c_str(), r.meanMs, r.p95Ms, r.maxMs, r.firstMs, r.volumeMin, r.volumeMax, r.isoMean,
                    r.isoMax, r.confMean, r.confMax, r.jumpMax, r.jumpFrame, r.jumpVertex, r.targetJumpMax, r.dispMax);
    std::printf("(jump: the largest distance a vertex moves from one frame to the next, target jump the same for the\n"
                " driven targets, both from frame 2 on because mocopi clips start with a T-pose frame; disp: the\n"
                " largest distance from the rest pose; all in %% of the bounding-box diagonal. The first frame\n"
                " includes the factorization.)\n");
    for (const VariantResult& r : results)
        std::printf("%s: vertex %d jumps the most; its rest position is (%.2f, %.2f, %.2f)\n", r.variant.c_str(),
                    r.jumpVertex, r.jumpRest.X, r.jumpRest.Y, r.jumpRest.Z);
    if (csv.is_open()) std::printf("Wrote %s\n", options.csvPath.c_str());
    return 0;
}
