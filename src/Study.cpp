#include "Study.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include <utility>

#include "AssetPath.h"
#include "ModelFactory.h"
#include "WallLevel.h"

namespace {

bool isFile(const std::string& utf8Path) {
    std::error_code ec;
    return std::filesystem::is_regular_file(utf8ToPath(utf8Path), ec);
}

// A balanced Latin square of 'size' things: in its rows, each thing is equally often at each place and
// equally often right after each other thing. With an odd size that takes twice as many rows as things.
std::vector<std::vector<std::size_t>> latinSquare(std::size_t size) {
    std::vector<std::size_t> first{0};
    for (std::size_t low = 1, high = size - 1; first.size() < size;) {
        first.push_back(low++);
        if (first.size() < size) first.push_back(high--);
    }
    std::vector<std::vector<std::size_t>> rows;
    for (std::size_t r = 0; r < size; ++r) {
        rows.push_back(first);
        for (std::size_t& thing : rows.back()) thing = (thing + r) % size;
    }
    if (size % 2 == 1 && size > 1)
        for (std::size_t r = 0; r < size; ++r) {
            const std::vector<std::size_t> row = rows[r];
            rows.emplace_back(row.rbegin(), row.rend());
        }
    return rows;
}

// A round by its numbers: 'outer' is what a block has in common, 'inner' what changes inside it.
struct Cell {
    std::size_t outer, inner, level, block, place;
};

std::string counted(std::size_t count, const std::string& thing) { return std::to_string(count) + " " + thing + (count == 1 ? "" : "s"); }

// The order of participant 'p' (from 0), see Study::rounds().
std::vector<Cell> makeOrder(std::size_t p, std::size_t outerCount, std::size_t innerCount, std::size_t levelCount) {
    const std::vector<std::vector<std::size_t>> outer = latinSquare(outerCount), inner = latinSquare(innerCount);
    // the participant's number, split into a row of the outer square and how often all its rows came up
    const std::size_t row = p % outer.size(), turn = p / outer.size();
    const std::size_t levelShift = row / inner.size() + turn % inner.size() + turn / inner.size();
    std::vector<Cell> cells;
    for (std::size_t block = 0; block < outer.front().size(); ++block) {
        const std::vector<std::size_t>& order = inner[(row + turn + block) % inner.size()];
        for (std::size_t place = 0; place < order.size(); ++place)
            cells.push_back({outer[row][block], order[place], (order[place] + block + levelShift) % levelCount, block, place});
    }
    return cells;
}

}  // namespace

bool Study::load(const std::string& utf8Path, std::string& error) {
    std::ifstream in(utf8ToPath(utf8Path), std::ios::binary);
    if (!in) {
        error = "cannot open the file";
        return false;
    }
    Study study;
    study.path = utf8Path;
    std::string line;
    int lineNumber = 0;
    auto fail = [&](const std::string& what) {
        error = "line " + std::to_string(lineNumber) + ": " + what;
        return false;
    };
    auto checkMesh = [&](const std::string& mesh) { return isFile(ResolveMeshPath(mesh)) || fail("there is no mesh '" + mesh + "'"); };
    auto checkLevel = [&](const std::string& level) {
        WallLevel loaded;
        std::string problem;
        return loaded.load(resolveLevelPath(level), problem) || fail("the level '" + level + "' cannot be read: " + problem);
    };
    auto add = [&](std::vector<std::string>& list, const std::string& value) {
        if (std::find(list.begin(), list.end(), value) != list.end()) return fail("'" + value + "' is there twice");
        list.push_back(value);
        return true;
    };

    while (std::getline(in, line)) {
        ++lineNumber;
        if (const std::size_t hash = line.find('#'); hash != std::string::npos) line.erase(hash);
        std::istringstream words(line);
        std::string key, value;
        if (!(words >> key)) continue;
        std::getline(words >> std::ws, value);  // the rest of the line: names may contain spaces
        while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back()))) value.pop_back();
        if (value.empty()) return fail("missing value after '" + key + "'");

        if (key == "version") {
            if (value != "1") return fail("unsupported version '" + value + "' (this program reads version 1)");
        } else if (key == "name") {
            study.name = value;
        } else if (key == "character") {
            if (!checkMesh(value) || !add(study.characters, value)) return false;
        } else if (key == "deformer") {
            if (!IsModelType(value)) return fail("expected eigen, sr, ae, arap or lbs, found '" + value + "'");
            if (!add(study.deformers, value)) return false;
        } else if (key == "level") {
            if (!checkLevel(value) || !add(study.levels, value)) return false;
        } else if (key == "iterations") {
            const char* const end = value.data() + value.size();
            const std::from_chars_result result = std::from_chars(value.data(), end, study.iterations);
            if (result.ec != std::errc() || result.ptr != end || study.iterations < 1 || study.iterations > 100)
                return fail("expected a number from 1 to 100, found '" + value + "'");
        } else if (key == "blocks") {
            if (value != "characters" && value != "deformers") return fail("expected 'characters' or 'deformers', found '" + value + "'");
            study.blocksOfCharacters = value == "characters";
        } else if (key == "practice") {
            if (!checkMesh(value)) return false;
            study.practiceCharacter = value;
        } else if (key == "practice_level") {
            if (!checkLevel(value)) return false;
            study.practiceLevel = value;
        } else {
            return fail("unknown keyword '" + key + "'");
        }
    }
    for (const auto& [list, key] : {std::pair(&study.characters, "character"), std::pair(&study.deformers, "deformer"), std::pair(&study.levels, "level")}) {
        if (!list->empty()) continue;
        error = std::string("the file has no '") + key + "' line";
        return false;
    }
    if (study.practiceCharacter.empty() && !study.practiceLevel.empty()) {
        error = "'practice_level' needs a 'practice' line";
        return false;
    }
    if (study.practiceLevel.empty()) study.practiceLevel = study.levels.front();
    if (study.name.empty()) study.name = fileStem(utf8Path);
    *this = std::move(study);
    return true;
}

std::vector<StudyRound> Study::rounds(int participant) const {
    std::vector<StudyRound> rounds;
    const std::size_t outer = blocksOfCharacters ? characters.size() : deformers.size();
    const std::size_t inner = blocksOfCharacters ? deformers.size() : characters.size();
    for (const Cell& cell : makeOrder(static_cast<std::size_t>(std::max(participant, 1) - 1), outer, inner, levels.size())) {
        StudyRound round;
        round.character = characters[blocksOfCharacters ? cell.outer : cell.inner];
        round.deformer = deformers[blocksOfCharacters ? cell.inner : cell.outer];
        round.level = levels[cell.level];
        round.place = static_cast<int>(rounds.size()) + 1;
        rounds.push_back(std::move(round));
    }
    if (!practiceCharacter.empty())
        rounds.insert(rounds.begin(), StudyRound{practiceCharacter, rounds.front().deformer, practiceLevel, 0});
    return rounds;
}

int Study::evenAfter() const {
    const std::size_t outer = blocksOfCharacters ? characters.size() : deformers.size();
    const std::size_t inner = blocksOfCharacters ? deformers.size() : characters.size();
    const std::size_t level = levels.size();
    // How often each combination came up. Each table has one entry for each combination that can come up.
    std::vector<int> outerAt(outer * outer), innerAt(inner * outer * inner), innerInOuterAt(outer * inner * inner),
        levelOfOuter(outer * level), levelOfInner(inner * level), levelOfPair(outer * inner * level), levelAt(level * outer * inner),
        outerAfter(outer * (outer - 1)), innerAfter(inner * (inner - 1));
    auto pair = [](std::size_t a, std::size_t b, std::size_t count) { return a * (count - 1) + (b > a ? b - 1 : b); };  // two different ones
    const std::size_t everyCombination = latinSquare(outer).size() * latinSquare(inner).size() * level;
    for (std::size_t p = 0; p < everyCombination; ++p) {
        const std::vector<Cell> order = makeOrder(p, outer, inner, level);
        for (std::size_t i = 0; i < order.size(); ++i) {
            const Cell& c = order[i];
            if (c.place > 0) ++innerAfter[pair(c.inner, order[i - 1].inner, inner)];
            else if (c.block > 0) ++outerAfter[pair(c.outer, order[i - 1].outer, outer)];
            ++outerAt[c.outer * outer + c.block];
            ++innerAt[(c.inner * outer + c.block) * inner + c.place];
            ++innerInOuterAt[(c.outer * inner + c.inner) * inner + c.place];
            ++levelOfOuter[c.outer * level + c.level];
            ++levelOfInner[c.inner * level + c.level];
            ++levelOfPair[(c.outer * inner + c.inner) * level + c.level];
            ++levelAt[(c.level * outer + c.block) * inner + c.place];
        }
        const std::vector<int>* const tables[] = {&outerAt,      &innerAt,     &innerInOuterAt, &levelOfOuter, &levelOfInner,
                                                  &levelOfPair, &levelAt,     &outerAfter,     &innerAfter};
        if (std::all_of(std::begin(tables), std::end(tables), [](const std::vector<int>* t) {
                return std::all_of(t->begin(), t->end(), [&](int count) { return count == t->front(); });
            }))
            return static_cast<int>(p) + 1;
    }
    return 0;
}

StudyRun::StudyRun(Study study, int participant)
    : m_Study(std::move(study)), m_Participant(participant), m_Rounds(m_Study.rounds(participant)), m_Played(m_Rounds.size(), false) {}

bool StudyRun::complete() const {
    for (std::size_t i = 0; i < m_Rounds.size(); ++i)
        if (!m_Played[i] && m_Rounds[i].place > 0) return false;
    return true;
}

void StudyRun::finishRound() {
    if (m_Current == m_Rounds.size()) return;
    m_Played[m_Current] = true;
    // the next open round after this one, then those before it
    const std::size_t count = m_Rounds.size(), played = m_Current;
    m_Current = count;
    for (std::size_t i = 1; i < count && m_Current == count; ++i) {
        const std::size_t round = (played + i) % count;
        if (!m_Played[round] && m_Rounds[round].place > 0) m_Current = round;
    }
}

std::string roundTitle(const StudyRound& round) { return round.place == 0 ? "practice" : "round " + std::to_string(round.place); }

std::string resolveStudyPath(const std::string& nameOrPath) {
    if (isFile(nameOrPath)) return nameOrPath;
    const std::string listed = assetPath("studies/" + nameOrPath);
    return isFile(listed) ? listed : (isFile(listed + ".txt") ? listed + ".txt" : nameOrPath);
}

std::vector<std::string> studyFiles() {
    std::vector<std::string> files;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(utf8ToPath(assetPath("studies")), ec))
        if (entry.is_regular_file(ec) && entry.path().extension() == ".txt") files.push_back(pathToUtf8(entry.path()));
    std::sort(files.begin(), files.end());
    return files;
}

int printStudyOrders(const std::string& nameOrPath, int participants) {
    Study study;
    std::string error;
    if (!study.load(resolveStudyPath(nameOrPath), error)) {
        std::fprintf(stderr, "Cannot read the study %s: %s\n", nameOrPath.c_str(), error.c_str());
        return 1;
    }
    const int even = study.evenAfter();
    if (participants < 1) participants = even > 0 ? even : 12;
    auto text = [&](const StudyRound& round) {
        return fileStem(round.character) + " " + round.deformer + (study.levels.size() > 1 ? " " + fileStem(round.level) : std::string());
    };
    std::size_t width = 0;
    for (int p = 1; p <= participants; ++p)
        for (const StudyRound& round : study.rounds(p)) width = std::max(width, text(round).size());

    std::printf("%s: %s, %s, %s; %s for everyone%s\n\nparticipant", study.name.c_str(), counted(study.characters.size(), "character").c_str(),
                counted(study.deformers.size(), "deformer").c_str(), counted(study.levels.size(), "level").c_str(),
                counted(study.characters.size() * study.deformers.size(), "round").c_str(), study.practiceCharacter.empty() ? "" : " and a practice round");
    for (const StudyRound& round : study.rounds(1))
        std::printf("  %-*s", static_cast<int>(width), roundTitle(round).c_str());
    std::printf("\n");
    for (int p = 1; p <= participants; ++p) {
        std::printf("%11d", p);
        for (const StudyRound& round : study.rounds(p)) std::printf("  %-*s", static_cast<int>(width), text(round).c_str());
        std::printf("\n");
    }
    if (even > 0)
        std::printf("\nEven after %s and after every %d more. These were then equally often:\n"
                    "  each character and each deformer at each place, and right after each other one\n"
                    "  each %s as the first one with each %s\n"
                    "  each level at each place, and with each character and deformer\n", counted(static_cast<std::size_t>(even), "participant").c_str(), even,
                    study.blocksOfCharacters ? "deformer" : "character", study.blocksOfCharacters ? "character" : "deformer");
    else
        std::printf("\nThis order is never even.\n");
    return 0;
}
