#include "WallGame.h"

#include <algorithm>
#include <cmath>
#include <exception>

#include "DeformableModel.h"
#include "ModelFactory.h"

namespace {

// The walls' face around the rest shape, in character heights. Over Sample.BVH no character reaches more
// than 0.22 heights sideways or 0.06 up from its rest shape.
const float kSideRoom = 0.35f;
const float kTopRoom = 0.30f;
const float kGroundClearance = 0.08f;  // under a character that does not stand on its locked vertices
const int kPointsPerHeight = 256;      // sample points over the character's height

const double kLeadIn = 1.0;   // seconds before the first wall appears
const double kLeadOut = 2.0;  // seconds from the last wall's arrival until the level is finished

}  // namespace

WallGame::WallGame() = default;
WallGame::~WallGame() = default;

bool WallGame::start(const WallLevel& level, MocapDriver& driver, DeformableModel& model, const std::string& variant,
                     std::string& error) {
    stop();
    const std::string clipPath = findLevelClip(level, driver.clipPath());
    if (clipPath.empty()) {
        error = "its clip " + level.clip + " is not loaded, not next to the level and not in assets/mocap/";
        return false;
    }
    const bool withClip = level.timing == WallLevel::Timing::Clip;
    if (!driver.live() && (withClip ? driver.clipPath() != clipPath : !driver.hasClip()) && !driver.loadClip(clipPath, error)) {
        error = "cannot read " + level.clip + ": " + error;
        return false;
    }
    if (!driver.ready()) {
        error = driver.warnings().empty() ? "nothing drives the character" : driver.warnings().front();
        return false;
    }

    std::unique_ptr<DeformableModel> copyModel;
    try {
        copyModel = CreateModelQuietly(variant, driver.meshPath());
    } catch (const std::exception& e) {
        error = std::string("cannot load the mesh again: ") + e.what();
        return false;
    }
    auto copy = std::make_unique<MocapDriver>();
    copy->setModel(copyModel.get(), driver.meshPath());
    if (!copy->loadClip(clipPath, error)) {
        error = "cannot read " + level.clip + ": " + error;
        return false;
    }
    if (!copy->follow(driver) || !copy->ready()) {
        error = copy->warnings().empty() ? "the binding does not fit the mesh" : copy->warnings().front();
        return false;
    }
    const int frames = copy->clip()->frameCount();
    for (const WallSpec& spec : level.walls) {
        if (std::max(spec.frame, withClip ? spec.at : 0) < frames) continue;
        error = "a wall uses frame " + std::to_string(std::max(spec.frame, spec.at)) + ", but " + level.clip + " has only " +
                std::to_string(frames) + " frames (0 to " + std::to_string(frames - 1) + ")";
        return false;
    }
    copy->setActive(true);

    m_Level = level;
    m_Driver = &driver;
    m_Model = &model;
    m_CopyModel = std::move(copyModel);
    m_Copy = std::move(copy);
    m_ClipLocked = withClip && !driver.live();
    m_ClipLoops = driver.player().loop();
    makeArena();
    makeParts();
    m_Walls.clear();
    double previous = 0.0;
    for (const WallSpec& spec : level.walls) {
        Wall wall;
        wall.spec = spec;
        if (withClip) {
            wall.arrival = spec.at * static_cast<double>(m_Copy->clip()->frameTime());
        } else {
            wall.arrival = previous + spec.approach;
            previous = wall.arrival + spec.pause;
        }
        m_Walls.push_back(std::move(wall));
    }
    m_HolesMade = 0;
    m_ScoreNow = Score();
    m_Silhouette.clear();
    m_Clock = std::max(0.0, m_Walls.front().arrival - m_Walls.front().spec.approach - kLeadIn);
    if (m_ClipLocked) {  // the character waits in the pose the level starts with
        m_Driver->player().pause();
        m_Driver->player().seek(static_cast<int>(m_Clock / m_Copy->clip()->frameTime()));
    }
    m_Phase = Phase::Preparing;
    ++m_StartCount;
    return true;
}

void WallGame::stop() {
    if (m_ClipLocked) m_Driver->player().setLoop(m_ClipLoops);
    m_Phase = Phase::Off;
    m_ClipLocked = false;
    m_Walls.clear();
    m_Copy.reset();
    m_CopyModel.reset();
    m_Driver = nullptr;
    m_Model = nullptr;
}

void WallGame::makeArena() {
    const std::vector<Vector>& rest = m_Model->restPositions();
    Vector lo = rest.front(), hi = lo;
    for (const Vector& v : rest) {
        lo = Vector(std::min(lo.X, v.X), std::min(lo.Y, v.Y), std::min(lo.Z, v.Z));
        hi = Vector(std::max(hi.X, v.X), std::max(hi.Y, v.Y), std::max(hi.Z, v.Z));
    }
    m_Arena = Arena();
    m_Arena.height = std::max(hi.Y - lo.Y, 1e-6f);
    m_Arena.depth = hi.Z - lo.Z;
    m_Arena.middle = (lo + hi) * 0.5f;

    // A character that stands on its locked vertices stands on the floor, and the holes reach down to it.
    // Another one, like the starfish, hangs a little above it: its lowest parts move too.
    bool stands = false;
    for (int m : m_Driver->binding().locked) stands |= rest[m].Y < lo.Y + 0.02f * m_Arena.height;
    m_Arena.floor = stands ? lo.Y : lo.Y - kGroundClearance * m_Arena.height;

    SilhouetteGrid& grid = m_Arena.grid;
    grid.cell = m_Arena.height / kPointsPerHeight;
    grid.x0 = lo.X - kSideRoom * m_Arena.height;
    grid.y0 = m_Arena.floor;
    grid.width = static_cast<int>(std::ceil((hi.X + kSideRoom * m_Arena.height - grid.x0) / grid.cell)) + 1;
    grid.height = static_cast<int>(std::ceil((hi.Y + kTopRoom * m_Arena.height - grid.y0) / grid.cell)) + 1;
}

void WallGame::makeParts() {
    // a triangle belongs to a group if all its corners do; the others make up the body
    std::vector<int> groupOf(static_cast<std::size_t>(m_Model->mergedVertexCount()), -1);
    const std::vector<BindingGroup>& groups = m_Driver->binding().groups;
    for (std::size_t g = 0; g < groups.size(); ++g)
        for (int m : groups[g].vertices) groupOf[static_cast<std::size_t>(m)] = static_cast<int>(g);
    m_Parts.clear();
    for (const BindingGroup& group : groups) m_Parts.push_back({ group.joint, {} });
    m_Parts.push_back({ "body", {} });
    for (int t = 0; t < m_Model->getTriangleCount(); ++t) {
        const DeformableModel::Triangle tri = m_Model->getTriangle(t);
        const int g = groupOf[static_cast<std::size_t>(tri.x)];
        const bool whole = g >= 0 && groupOf[static_cast<std::size_t>(tri.y)] == g && groupOf[static_cast<std::size_t>(tri.z)] == g;
        (whole ? m_Parts[static_cast<std::size_t>(g)] : m_Parts.back()).triangles.push_back(t);
    }
    std::erase_if(m_Parts, [](const Part& part) { return part.triangles.empty(); });
}

void WallGame::makeHole(Wall& wall) {
    Pose pose;
    m_Copy->clip()->computePose(wall.spec.frame, pose);
    m_Copy->settleAt(pose);
    const std::vector<Vector>& positions = m_CopyModel->currentPositions();
    wall.hole = ::makeHole(*m_CopyModel, positions, m_Arena.grid, 0.01f * wall.spec.margin * m_Arena.height);
    wall.shape.resize(m_Parts.size());
    for (std::size_t p = 0; p < m_Parts.size(); ++p)
        m_Rasterizer.cover(*m_CopyModel, positions, m_Parts[p].triangles, m_Arena.grid, wall.shape[p]);
}

void WallGame::lookAtCharacter() {
    m_Silhouette.resize(m_Parts.size());
    m_Covered.assign(m_Arena.grid.size(), 0);
    for (std::size_t p = 0; p < m_Parts.size(); ++p) {
        m_Rasterizer.cover(*m_Model, m_Model->currentPositions(), m_Parts[p].triangles, m_Arena.grid, m_Silhouette[p]);
        for (int k : m_Silhouette[p]) m_Covered[static_cast<std::size_t>(k)] = 1;
    }
}

WallGame::Score WallGame::scoreIn(const Wall& wall) const {
    Score score;
    if (m_Silhouette.size() != m_Parts.size() || wall.shape.size() != m_Parts.size()) return score;
    score.fit = score.fill = 1.0f;
    for (std::size_t p = 0; p < m_Parts.size(); ++p) {
        const float inside = shareInside(m_Silhouette[p], wall.hole);
        if (inside < score.fit) {
            score.fit = inside;
            score.worst = static_cast<int>(p);
        }
        const std::vector<int>& shape = wall.shape[p];
        if (shape.empty()) continue;
        const auto points = std::count_if(shape.begin(), shape.end(), [&](int k) { return m_Covered[static_cast<std::size_t>(k)] != 0; });
        const float covered = static_cast<float>(points) / static_cast<float>(shape.size());
        if (covered < score.fill) {
            score.fill = covered;
            score.emptiest = static_cast<int>(p);
        }
    }
    return score;
}

void WallGame::begin() {
    m_Copy.reset();  // the holes are made
    m_CopyModel.reset();
    if (m_ClipLocked) m_Driver->player().setLoop(false);
    if (m_Driver->hasClip() && !m_Driver->live()) {
        if (!m_ClipLocked) m_Driver->player().seek(0);
        m_Driver->player().play();
    }
    m_Phase = Phase::Running;
}

bool WallGame::arrived(const Wall& wall) const {
    return m_ClipLocked ? m_Driver->player().frame() >= wall.spec.at : m_Clock >= wall.arrival;
}

void WallGame::update(float dt) {
    if (m_Phase == Phase::Off) return;
    if (m_Phase == Phase::Preparing) {
        makeHole(m_Walls[static_cast<std::size_t>(m_HolesMade)]);
        if (++m_HolesMade == static_cast<int>(m_Walls.size())) begin();
        return;
    }
    if (m_ClipLocked && m_Driver->live()) {  // the live stream took over: the walls come on the clock from here on
        m_Driver->player().setLoop(m_ClipLoops);
        m_ClipLocked = false;
    }
    // with the clip: the clip's time, so that the walls stay with it; at the end of the clip it goes on alone
    if (m_ClipLocked && m_Driver->player().playing()) m_Clock = m_Driver->player().time();
    else m_Clock += dt;

    lookAtCharacter();
    for (Wall& wall : m_Walls) {
        if (wall.scored || !arrived(wall)) continue;
        wall.score = scoreIn(wall);
        wall.passed = wouldPass(wall.score);
        wall.scored = true;
    }
    const int next = nextWall();
    if (next >= 0) m_ScoreNow = scoreIn(m_Walls[static_cast<std::size_t>(next)]);
    else if (m_Phase == Phase::Running && m_Clock >= m_Walls.back().arrival + kLeadOut) m_Phase = Phase::Finished;
}

bool WallGame::visible(const Wall& wall) const {
    return m_Phase == Phase::Running && distance(wall) <= 1.0f && m_Clock - wall.arrival <= kFadeTime;
}

int WallGame::nextWall() const {
    for (std::size_t i = 0; i < m_Walls.size(); ++i)
        if (!m_Walls[i].scored) return static_cast<int>(i);
    return -1;
}

int WallGame::lastWall() const {
    int last = -1;
    for (std::size_t i = 0; i < m_Walls.size(); ++i)
        if (m_Walls[i].scored) last = static_cast<int>(i);
    return last;
}

int WallGame::passedCount() const {
    return static_cast<int>(std::count_if(m_Walls.begin(), m_Walls.end(), [](const Wall& w) { return w.scored && w.passed; }));
}

float WallGame::averageFit() const {
    float sum = 0.0f;
    int count = 0;
    for (const Wall& wall : m_Walls) {
        if (!wall.scored) continue;
        sum += wall.score.fit;
        ++count;
    }
    return count > 0 ? sum / static_cast<float>(count) : 0.0f;
}
