#include "SessionLog.h"

#include <algorithm>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <system_error>
#include <utility>

#include "AssetPath.h"
#include "DeformableModel.h"
#include "MocapDriver.h"
#include "MocopiReceiver.h"
#include "WallGame.h"

namespace {

const char* const kKeyColumns = "session,participant,round,kind,study_round,character,deformer,level";
const char* const kRoundColumns =
    ",study,source,binding,calibrated_at,started,seconds,ended,walls,reached,passed,mean_fit_pct,mean_fill_pct,needs_fit_pct,needs_fill_pct,"
    "poses,volume_low_pct,volume_high_pct,isometric_mean,isometric_max,conformal_mean_deg,conformal_max_deg,crossing_poses_pct,"
    "most_crossings,solve_mean_ms,solve_max_ms,delay_mean_ms,delay_max_ms,received,lost,display_fps,display_longest_ms";
const char* const kWallColumns = ",wall,hole_frame,margin_pct,approach_s,arrival_s,fit_pct,worst_part,fill_pct,emptiest_part,passed";
const char* const kFrameColumns =
    ",time_s,source_frame,next_wall,fit_pct,fill_pct,volume_pct,isometric,conformal_deg,self_intersections,iterations,solve_ms,delay_ms";

// One row of a table, cell by cell.
class Row {
public:
    Row() = default;
    explicit Row(std::string beginning) : m_Text(std::move(beginning)), m_First(false) {}

    Row& text(const std::string& value) {
        next();
        if (value.find_first_of(",\"\r\n") == std::string::npos) {
            m_Text += value;
            return *this;
        }
        m_Text += '"';
        for (const char c : value) {
            if (c == '"') m_Text += '"';
            m_Text += c;
        }
        m_Text += '"';
        return *this;
    }
    Row& number(double value, int decimals) {
        char cell[64];
        std::snprintf(cell, sizeof cell, "%.*f", decimals, value);
        next();
        m_Text += cell;
        return *this;
    }
    Row& count(long long value) {
        next();
        m_Text += std::to_string(value);
        return *this;
    }
    Row& nothing() {
        next();
        return *this;
    }
    const std::string& str() const { return m_Text; }

private:
    void next() {
        if (!m_First) m_Text += ',';
        m_First = false;
    }
    std::string m_Text;
    bool m_First = true;
};

std::string localTime(const char* format) {
    const std::time_t now = std::time(nullptr);
    char text[32];
    std::strftime(text, sizeof text, format, std::localtime(&now));
    return text;
}

// How the name of a participant's session folder ends.
std::string folderEnding(int participant) {
    char text[16];
    std::snprintf(text, sizeof text, "_p%02d", participant);
    return text;
}

}  // namespace

void SessionLog::Average::add(double value) {
    ++count;
    sum += value;
    highest = std::max(highest, value);
}

std::string SessionLog::defaultFolder() {
    // assetDir() ends with a '/': its parent is the folder itself
    return pathToUtf8(utf8ToPath(assetDir()).parent_path().parent_path() / "sessions");
}

int SessionLog::sessionsOf(const std::string& utf8Folder, int participant) {
    int count = 0;
    std::error_code ec;
    const std::string ending = folderEnding(participant);
    for (const auto& entry : std::filesystem::directory_iterator(utf8ToPath(utf8Folder), ec))
        if (entry.is_directory(ec) && pathToUtf8(entry.path().filename()).ends_with(ending)) ++count;
    return count;
}

bool SessionLog::start(const std::string& utf8Folder, int participant, std::string& error) {
    stop();
    const std::string time = localTime("%Y-%m-%d_%H-%M-%S"), ending = participant > 0 ? folderEnding(participant) : std::string();
    std::error_code ec;
    std::filesystem::path folder;
    for (int i = 1;; ++i) {  // a second session in the same second gets a number
        const std::string name = time + (i > 1 ? "-" + std::to_string(i) : std::string()) + ending;
        folder = std::filesystem::absolute(utf8ToPath(utf8Folder), ec) / name;
        if (!ec && std::filesystem::create_directories(folder, ec) && !ec) {
            m_Session = name;
            break;
        }
        if (ec || i == 100) {
            error = "cannot make the folder " + pathToUtf8(folder);
            return false;
        }
    }
    auto open = [&](std::ofstream& table, const char* name, const char* columns) {
        table.clear();
        table.open(folder / name, std::ios::binary | std::ios::trunc);
        table << kKeyColumns << columns << '\n';
        table.flush();
        if (table) return true;
        error = "cannot write " + pathToUtf8(folder / name);
        return false;
    };
    if (!open(m_Rounds, "rounds.csv", kRoundColumns) || !open(m_Walls, "walls.csv", kWallColumns) ||
        !open(m_Frames, "frames.csv", kFrameColumns)) {
        stop();
        return false;
    }
    m_Folder = pathToUtf8(folder);
    m_Participant = participant;
    m_Failed = false;
    m_Number = 0;
    m_Flushed = Clock::now();
    return true;
}

void SessionLog::stop() {
    for (std::ofstream* table : {&m_Rounds, &m_Walls, &m_Frames})
        if (table->is_open()) table->close();
    m_Open = m_Running = false;
}

void SessionLog::flush() {
    for (std::ofstream* table : {&m_Rounds, &m_Walls, &m_Frames}) {
        table->flush();
        if (!*table) m_Failed = true;
    }
    m_Flushed = Clock::now();
}

void SessionLog::beginRound(const Round& round) {
    if (!on()) return;
    m_Round = round;
    m_Open = true;
    m_Running = false;
}

void SessionLog::startRunning(const WallGame& game, const MocapDriver& driver) {
    m_Running = true;
    ++m_Number;
    Row key;
    key.text(m_Session);
    if (m_Participant > 0) key.count(m_Participant);
    else key.nothing();
    key.count(m_Number).text(m_Round.kind);
    if (m_Round.studyRound > 0) key.count(m_Round.studyRound);
    else key.nothing();
    key.text(m_Round.character).text(m_Round.deformer).text(m_Round.level);
    m_Key = key.str();

    m_Source = driver.live() ? "live" : pathToUtf8(utf8ToPath(driver.clipPath()).filename());
    m_Binding = driver.bindingOrigin() + (driver.bindingEdited() ? ", edited" : "");
    m_CalibratedAt = driver.referenceFrame() >= 0 ? std::to_string(driver.referenceFrame()) : std::string();
    m_Started = localTime("%Y-%m-%d %H:%M:%S");
    m_StartClock = game.clock();
    m_Received = m_Lost = 0;
    if (driver.live()) {
        const MocopiReceiver::Stats stats = driver.receiver()->stats();
        m_Received = stats.frames;
        m_Lost = stats.lost;
    }
    m_WallsWritten = 0;
    m_Shape = ShapeSummary();
    m_Solve = m_Delay = m_Image = Average();
    m_Waiting.clear();
    m_SourceFrame = -1;
}

void SessionLog::update(const WallGame& game, const MocapDriver& driver, const DeformableModel& model, float dt, bool newPose) {
    if (!m_Open) return;
    finishFrame(driver);  // the last pose is on the screen by now
    const WallGame::Phase phase = game.phase();
    if (phase == WallGame::Phase::Off || phase == WallGame::Phase::Preparing) return;
    // 'dt' is how long the last image took. The image in which the walls begin to come also makes the last hole,
    // which takes long with some deformers. So neither its time nor the delay of its pose counts.
    const bool firstImage = !m_Running;
    if (firstImage) startRunning(game, driver);
    else if (!m_FirstImage) m_Image.add(1000.0 * dt);
    m_FirstImage = firstImage;

    if (phase == WallGame::Phase::Running && newPose) {
        const ShapeMeasures shape = measureShape(model);
        const double solveMs = model.lastSolveStats().setupMs + model.lastSolveStats().iterateMs;
        m_Shape.add(shape);
        m_Solve.add(solveMs);
        Row row(m_Key);
        row.number(game.clock(), 3).count(driver.sourceFrame());
        if (const int next = game.nextWall(); next >= 0)
            row.count(next + 1).number(100.0 * game.scoreNow().fit, 2).number(100.0 * game.scoreNow().fill, 2);
        else
            row.nothing().nothing().nothing();
        row.number(shape.volume, 3).number(shape.isometric, 6).number(shape.conformal, 4).count(shape.selfIntersections);
        row.count(m_Round.deformer == "lbs" ? 0 : driver.iterationsPerFrame()).number(solveMs, 3);
        m_Waiting = row.str();
        // while the stream sends nothing, the pose of the last frame settles: that is no new frame
        m_WaitingForDelay = driver.live() && driver.sourceFrame() != m_SourceFrame && !firstImage;
        m_SourceFrame = driver.sourceFrame();
    }
    bool wallWritten = false;
    for (; m_WallsWritten < game.walls().size() && game.walls()[m_WallsWritten].scored; ++m_WallsWritten) {
        writeWall(game, m_WallsWritten);
        wallWritten = true;
    }
    if (phase == WallGame::Phase::Finished) endRound(game, driver);
    else if (wallWritten || Clock::now() - m_Flushed > std::chrono::seconds(1)) flush();  // little is lost if the program is killed
}

void SessionLog::finishFrame(const MocapDriver& driver) {
    if (m_Waiting.empty()) return;
    m_Frames << m_Waiting << ',';
    if (m_WaitingForDelay && driver.lastShown().frame == m_SourceFrame) {
        const float delay = driver.lastShown().delayMs;
        m_Delay.add(delay);
        char cell[32];
        std::snprintf(cell, sizeof cell, "%.2f", delay);
        m_Frames << cell;
    }
    m_Frames << '\n';
    m_Waiting.clear();
}

void SessionLog::writeWall(const WallGame& game, std::size_t index) {
    const WallGame::Wall& wall = game.walls()[index];
    const WallGame::Score& score = wall.score;
    auto part = [&](float share, int p) { return share < 1.0f ? game.parts()[static_cast<std::size_t>(p)].joint : std::string(); };
    Row row(m_Key);
    row.count(static_cast<long long>(index) + 1).count(wall.spec.frame).number(wall.spec.margin, 2).number(wall.spec.approach, 2);
    row.number(wall.arrival, 3).number(100.0 * score.fit, 3).text(part(score.fit, score.worst));
    row.number(100.0 * score.fill, 3).text(part(score.fill, score.emptiest)).text(wall.passed ? "yes" : "no");
    m_Walls << row.str() << '\n';
}

void SessionLog::endRound(const WallGame& game, const MocapDriver& driver) {
    if (!m_Open) return;
    m_Open = false;
    if (!m_Running) return;
    m_Running = false;
    finishFrame(driver);

    const std::size_t walls = game.walls().size();
    Row row(m_Key);
    row.text(m_Round.study).text(m_Source).text(m_Binding).text(m_CalibratedAt).text(m_Started).number(game.clock() - m_StartClock, 2);
    row.text(m_WallsWritten == walls ? "finished" : "stopped");
    row.count(static_cast<long long>(walls)).count(static_cast<long long>(m_WallsWritten)).count(game.passedCount());
    if (m_WallsWritten > 0) {
        double fill = 0.0;
        for (std::size_t i = 0; i < m_WallsWritten; ++i) fill += game.walls()[i].score.fill;
        row.number(100.0 * game.averageFit(), 3).number(100.0 * fill / static_cast<double>(m_WallsWritten), 3);
    } else {
        row.nothing().nothing();
    }
    row.number(game.level().pass, 1).number(game.level().fill, 1).count(m_Shape.poses);
    if (m_Shape.poses > 0) {
        row.number(m_Shape.volumeLow, 3).number(m_Shape.volumeHigh, 3).number(m_Shape.isometricMean, 6).number(m_Shape.isometricHigh, 6);
        row.number(m_Shape.conformalMean, 4).number(m_Shape.conformalHigh, 4).number(100.0 * m_Shape.crossingShare(), 2);
        row.count(m_Shape.mostCrossings).number(m_Solve.mean(), 3).number(m_Solve.highest, 3);
    } else {
        for (int i = 0; i < 10; ++i) row.nothing();
    }
    if (m_Delay.count > 0) row.number(m_Delay.mean(), 2).number(m_Delay.highest, 2);
    else row.nothing().nothing();
    if (m_Source == "live" && driver.receiver()) {
        const MocopiReceiver::Stats stats = driver.receiver()->stats();
        row.count(static_cast<long long>(stats.frames - m_Received)).count(static_cast<long long>(stats.lost - m_Lost));
    } else {
        row.nothing().nothing();
    }
    if (m_Image.sum > 0.0) row.number(1000.0 / m_Image.mean(), 1).number(m_Image.highest, 1);
    else row.nothing().nothing();
    m_Rounds << row.str() << '\n';
    flush();
}
