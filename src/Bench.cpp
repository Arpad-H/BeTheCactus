#include "Bench.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <streambuf>
#include <system_error>
#ifdef _OPENMP
#include <omp.h>
#endif

#include "AssetPath.h"
#include "DeformableModel.h"
#include "ModelFactory.h"

namespace {

using Clock = std::chrono::steady_clock;

double msBetween(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}

const int kIterationCounts[] = { 1, 2, 3, 5, 10, 20, 30 };

// The scenario of the earlier mocap test harness: the bottom band of the mesh is locked; the top,
// left and right bands are three handle regions, each moved by its own rotation and translation,
// like vertex groups that follow three joints.
const float kBand = 0.12f;  // band width as a fraction of the bounding box

// A converged pose: iterate in chunks until no vertex moves more than kTolerance * diagonal during a
// chunk, or until kMaxIterations are used up.
const int kChunk = 10;
const float kTolerance = 1e-6f;
const int kMaxIterations = 2000;

struct Region {
    int id = 0;                 // 1 top, 2 left, 3 right
    std::vector<int> vertices;  // merged ids
    Eigen::Vector3f pivot = Eigen::Vector3f::Zero();
};

struct Scenario {
    std::vector<int> lockedRaw;  // raw ids, for setVerticesLocked()
    std::vector<Region> regions;
    std::vector<int> handles;    // merged ids of all regions, region by region
    float diagonal = 0.0f;
};

// -1 free, 0 locked, 1 top, 2 left, 3 right (the first match wins)
int bandOf(const Vector& p, const Vector& lo, const Vector& hi) {
    const Vector ext = hi - lo;
    if (p.Y <= lo.Y + kBand * ext.Y) return 0;
    if (p.Y >= hi.Y - kBand * ext.Y) return 1;
    if (p.X <= lo.X + kBand * ext.X) return 2;
    if (p.X >= hi.X - kBand * ext.X) return 3;
    return -1;
}

Scenario buildScenario(const DeformableModel& model) {
    Scenario s;
    const std::vector<Vector>& rest = model.restPositions();
    Vector lo = rest[0], hi = rest[0];
    for (const Vector& v : rest) {
        lo = Vector(std::min(lo.X, v.X), std::min(lo.Y, v.Y), std::min(lo.Z, v.Z));
        hi = Vector(std::max(hi.X, v.X), std::max(hi.Y, v.Y), std::max(hi.Z, v.Z));
    }
    s.diagonal = (hi - lo).length();

    for (int r = 0; r < model.getVertexCount(); ++r)
        if (bandOf(rest[model.toMerged(r)], lo, hi) == 0) s.lockedRaw.push_back(r);

    s.regions.resize(3);
    for (int k = 0; k < 3; ++k) s.regions[k].id = k + 1;
    for (int m = 0; m < static_cast<int>(rest.size()); ++m) {
        const int band = bandOf(rest[m], lo, hi);
        if (band > 0) s.regions[band - 1].vertices.push_back(m);
    }
    for (Region& g : s.regions) {
        for (int m : g.vertices) g.pivot += rest[m].toEigenVector();
        if (!g.vertices.empty()) g.pivot /= static_cast<float>(g.vertices.size());
        s.handles.insert(s.handles.end(), g.vertices.begin(), g.vertices.end());
    }
    return s;
}

// Targets of all handles at one frame: per region a rotation of up to ~34 degrees about the region's
// centre and a translation of up to 8 % of the diagonal; a period of about 90 frames.
std::vector<Vector> targetsAt(const Scenario& s, const std::vector<Vector>& rest, int frame) {
    std::vector<Vector> out;
    out.reserve(s.handles.size());
    for (const Region& g : s.regions) {
        const float phase = 0.07f * frame + 1.3f * g.id;
        const Eigen::Vector3f axis = g.id == 1 ? Eigen::Vector3f::UnitZ()
                                   : g.id == 2 ? Eigen::Vector3f::UnitX()
                                               : Eigen::Vector3f::UnitY();
        const Eigen::Matrix3f R = Eigen::AngleAxisf(0.6f * std::sin(phase), axis).toRotationMatrix();
        const Eigen::Vector3f t =
            Eigen::Vector3f(std::sin(phase), 0.5f * std::cos(phase), 0.3f * std::sin(2.0f * phase)) * (0.08f * s.diagonal);
        for (int m : g.vertices) {
            const Eigen::Vector3f q = R * (rest[m].toEigenVector() - g.pivot) + g.pivot + t;
            out.emplace_back(q.x(), q.y(), q.z());
        }
    }
    return out;
}

struct Convergence {
    int iterations = 0;
    bool capped = false;
    double firstSetupMs = 0.0;  // setup time of the first solve: the factorization on a new handle set
};

Convergence converge(DeformableModel& model, const Scenario& s, const std::vector<Vector>& targets) {
    Convergence c;
    model.setIterations(kChunk);
    std::vector<Vector> before;
    for (;;) {
        before = model.currentPositions();
        model.solveWithTargets(s.handles, targets);
        if (c.iterations == 0) c.firstSetupMs = model.lastSolveStats().setupMs;
        c.iterations += kChunk;
        const std::vector<Vector>& cur = model.currentPositions();
        float maxStep = 0.0f;
        for (std::size_t i = 0; i < cur.size(); ++i) maxStep = std::max(maxStep, (cur[i] - before[i]).length());
        if (maxStep < kTolerance * s.diagonal) return c;
        if (c.iterations >= kMaxIterations) {
            c.capped = true;
            return c;
        }
    }
}

struct Reference {
    std::vector<std::vector<Vector>> poses;  // the converged pose of every frame
    double factorizationMs = 0.0;
    double meanIterations = 0.0;             // to converge from the previous frame's pose (frames 1..)
    int maxIterations = 0;
    int cappedFrames = 0;
};

// Follows the motion from the rest pose and converges at every frame.
Reference runReference(DeformableModel& model, const Scenario& s, const std::vector<std::vector<Vector>>& targets) {
    Reference ref;
    model.resetPositions();
    long long total = 0;
    for (std::size_t f = 0; f < targets.size(); ++f) {
        const Convergence c = converge(model, s, targets[f]);
        if (f == 0) {
            ref.factorizationMs = c.firstSetupMs;
        } else {
            total += c.iterations;
            ref.maxIterations = std::max(ref.maxIterations, c.iterations);
        }
        if (c.capped) ++ref.cappedFrames;
        ref.poses.push_back(model.currentPositions());
    }
    if (targets.size() > 1) ref.meanIterations = static_cast<double>(total) / static_cast<double>(targets.size() - 1);
    return ref;
}

// RMS and largest distance between two poses, in % of the diagonal.
void poseDistance(const std::vector<Vector>& a, const std::vector<Vector>& b, float diagonal, double& rms, double& largest) {
    double sum = 0.0;
    largest = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const double d = (a[i] - b[i]).length();
        sum += d * d;
        largest = std::max(largest, d);
    }
    rms = std::sqrt(sum / static_cast<double>(a.size())) / diagonal * 100.0;
    largest = largest / diagonal * 100.0;
}

struct Tracking {
    double solveMean = 0.0, solveP95 = 0.0;  // solver time per frame
    double frameMean = 0.0;                  // the whole solveWithTargets() call, with normals and GPU upload
    double lagMean = 0.0;                    // RMS distance to the converged pose, mean over the frames
    double lagMax = 0.0;                     // largest distance of a single vertex over all frames
};

// 'iterations' per frame. Every run starts from the converged pose of frame 0 (like a player who
// stood still before moving), so the lag shows how well the pose keeps up with the motion.
Tracking runTracking(DeformableModel& model, const Scenario& s, const std::vector<std::vector<Vector>>& targets,
                     const Reference& ref, int iterations) {
    model.resetPositions();
    converge(model, s, targets[0]);
    model.setIterations(iterations);

    Tracking t;
    std::vector<double> solveMs, frameMs;
    for (std::size_t f = 1; f < targets.size(); ++f) {
        const Clock::time_point t0 = Clock::now();
        model.solveWithTargets(s.handles, targets[f]);
        const Clock::time_point t1 = Clock::now();
        const DeformableModel::SolveStats& stats = model.lastSolveStats();
        solveMs.push_back(stats.setupMs + stats.iterateMs);
        frameMs.push_back(msBetween(t0, t1));
        double rms = 0.0, largest = 0.0;
        poseDistance(model.currentPositions(), ref.poses[f], s.diagonal, rms, largest);
        t.lagMean += rms;
        t.lagMax = std::max(t.lagMax, largest);
    }
    const double n = static_cast<double>(solveMs.size());
    t.lagMean /= n;
    for (double v : solveMs) t.solveMean += v / n;
    for (double v : frameMs) t.frameMean += v / n;
    std::sort(solveMs.begin(), solveMs.end());
    const std::size_t p95 = static_cast<std::size_t>(std::ceil(0.95 * n));
    t.solveP95 = solveMs[std::min(solveMs.size(), std::max<std::size_t>(p95, 1)) - 1];
    return t;
}

// The models print their sizes when they are built; keep that out of the tables.
class QuietCout {
public:
    QuietCout() : m_Old(std::cout.rdbuf(nullptr)) {}
    ~QuietCout() {
        std::cout.rdbuf(m_Old);
        std::cout.clear();
    }
    QuietCout(const QuietCout&) = delete;
    QuietCout& operator=(const QuietCout&) = delete;

private:
    std::streambuf* m_Old;
};

std::unique_ptr<DeformableModel> createQuietly(const std::string& variant, const std::string& path) {
    QuietCout quiet;
    return CreateModel(variant, path.c_str());
}

std::string resolveMesh(const std::string& name) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(utf8ToPath(name), ec)) return name;
    return assetPath(name);
}

void benchMesh(const std::string& path, const std::vector<std::string>& variants, int frames) {
    const std::string name = pathToUtf8(utf8ToPath(path).filename());

    // libigl is the reference for the comparison of the converged poses, so it always runs.
    std::unique_ptr<DeformableModel> libigl;
    try {
        libigl = createQuietly("arap", path);
    } catch (const std::exception&) {
        std::printf("\n== %s: cannot load the mesh\n", name.c_str());
        return;
    }
    if (libigl->restPositions().empty()) {
        std::printf("\n== %s: no vertices\n", name.c_str());
        return;
    }
    const Scenario s = buildScenario(*libigl);
    if (s.lockedRaw.empty() || s.handles.empty()) {
        std::printf("\n== %s: no locked vertices or no handles, skipped\n", name.c_str());
        return;
    }
    libigl->setVerticesLocked(s.lockedRaw);

    std::vector<std::vector<Vector>> targets;
    targets.reserve(frames);
    for (int f = 0; f < frames; ++f) targets.push_back(targetsAt(s, libigl->restPositions(), f));

    std::printf("\n== %s: %d solver vertices, %zu locked, handles %zu + %zu + %zu (top, left, right), %d frames\n",
                name.c_str(), libigl->mergedVertexCount(), libigl->getLockedIndices().size(),
                s.regions[0].vertices.size(), s.regions[1].vertices.size(), s.regions[2].vertices.size(), frames);
    std::fflush(stdout);

    const Reference libiglRef = runReference(*libigl, s, targets);

    for (const std::string& variant : variants) {
        DeformableModel* model = libigl.get();
        const Reference* ref = &libiglRef;
        std::unique_ptr<DeformableModel> own;
        Reference ownRef;
        if (variant != "arap") {
            own = createQuietly(variant, path);
            own->setVerticesLocked(s.lockedRaw);
            ownRef = runReference(*own, s, targets);
            model = own.get();
            ref = &ownRef;
        }

        std::printf("\n%s: factorization %.2f ms; converging takes %.0f iterations per frame (max %d)",
                    variant.c_str(), ref->factorizationMs, ref->meanIterations, ref->maxIterations);
        if (ref->cappedFrames > 0)
            std::printf(" [%d frames stopped at %d iterations]", ref->cappedFrames, kMaxIterations);
        if (variant != "arap") {
            double vsLibigl = 0.0;
            for (std::size_t f = 0; f < targets.size(); ++f) {
                double rms = 0.0, largest = 0.0;
                poseDistance(ref->poses[f], libiglRef.poses[f], s.diagonal, rms, largest);
                vsLibigl += rms / static_cast<double>(targets.size());
            }
            std::printf("; converged pose vs libigl %.4f %%", vsLibigl);
        }
        std::printf("\n  iterations   solve ms (mean / p95)   frame ms   lag %% of diagonal (mean / max)\n");
        for (int iterations : kIterationCounts) {
            const Tracking t = runTracking(*model, s, targets, *ref, iterations);
            std::printf("  %10d   %8.3f / %8.3f   %8.3f   %10.4f / %8.4f\n", iterations, t.solveMean, t.solveP95,
                        t.frameMean, t.lagMean, t.lagMax);
            std::fflush(stdout);
        }
    }
}

}  // namespace

void runBenchmark(const BenchOptions& options) {
    std::vector<std::string> variants = options.variants;
    if (variants.empty()) variants = { "eigen", "sr", "ae", "arap" };
    std::vector<std::string> meshes;
    for (const std::string& m : options.meshes) meshes.push_back(resolveMesh(m));
    if (meshes.empty()) meshes.push_back(assetPath("cactus.obj"));
    const int frames = std::max(2, options.frames);

#ifdef _OPENMP
    std::printf("Moving-target benchmark (OpenMP threads: %d)\n", omp_get_max_threads());
#else
    std::printf("Moving-target benchmark (OpenMP off)\n");
#endif
    std::printf("Locked: the bottom %.0f %% of the mesh. Handles: the top, left and right %.0f %%, each moved by its own\n"
                "rotation and translation. Every run starts from the converged pose of frame 0; the lag is the distance\n"
                "to the converged pose of the same frame. Solve = solver only; frame = also normals and GPU upload.\n",
                kBand * 100.0f, kBand * 100.0f);
    for (const std::string& mesh : meshes) benchMesh(mesh, variants, frames);
}
