#include "WallLevel.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>

#include "AssetPath.h"

namespace {

std::string lowerCase(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

template <typename Number>
bool parseNumber(const std::string& word, Number& out) {
    const auto result = std::from_chars(word.data(), word.data() + word.size(), out);
    return !word.empty() && result.ec == std::errc() && result.ptr == word.data() + word.size();
}

std::string fileName(const std::string& utf8Path) { return pathToUtf8(utf8ToPath(utf8Path).filename()); }

bool isFile(const std::string& utf8Path) {
    std::error_code ec;
    return std::filesystem::is_regular_file(utf8ToPath(utf8Path), ec);
}

}  // namespace

bool WallLevel::load(const std::string& utf8Path, std::string& error) {
    std::ifstream in(utf8ToPath(utf8Path), std::ios::binary);
    if (!in) {
        error = "cannot open the file";
        return false;
    }
    WallLevel level;
    level.path = utf8Path;
    WallSpec settings;  // margin, approach and pause lines set them for the walls below
    std::string line;
    int lineNumber = 0;
    auto fail = [&](const std::string& what) {
        error = "line " + std::to_string(lineNumber) + ": " + what;
        return false;
    };
    // 'key value' for a wall or for the walls below; false with a message if the value is unusable
    auto setting = [&](const std::string& key, const std::string& word, WallSpec& wall) {
        float value = 0.0f;
        const bool number = parseNumber(word, value);
        if (key == "margin") {
            if (!number || !(value > 0.0f && value <= 50.0f)) return fail("expected a margin above 0 and up to 50 (% of the height), found '" + word + "'");
            wall.margin = value;
        } else if (key == "approach") {
            if (!number || !(value >= 0.2f && value <= 60.0f)) return fail("expected an approach time from 0.2 to 60 seconds, found '" + word + "'");
            wall.approach = value;
        } else {
            if (!number || !(value >= 0.0f && value <= 60.0f)) return fail("expected a pause from 0 to 60 seconds, found '" + word + "'");
            wall.pause = value;
        }
        return true;
    };

    while (std::getline(in, line)) {
        ++lineNumber;
        if (const std::size_t hash = line.find('#'); hash != std::string::npos) line.erase(hash);
        std::istringstream words(line);
        std::string key, word;
        if (!(words >> key)) continue;

        if (key == "name" || key == "clip") {  // the rest of the line: names may contain spaces
            std::string text;
            std::getline(words >> std::ws, text);
            while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.pop_back();
            if (text.empty()) return fail("missing value after '" + key + "'");
            (key == "name" ? level.name : level.clip) = text;
            continue;
        }
        if (!(words >> word)) return fail("missing value after '" + key + "'");
        if (key == "wall") {  // wall <frame> [at <frame>] [margin <%>] [approach <s>] [pause <s>]
            WallSpec wall = settings;
            if (!parseNumber(word, wall.frame) || wall.frame < 0) return fail("expected a frame of the clip, found '" + word + "'");
            wall.at = wall.frame;
            std::string option;
            while (words >> option) {
                if (option != "at" && option != "margin" && option != "approach" && option != "pause")
                    return fail("expected 'at', 'margin', 'approach' or 'pause', found '" + option + "'");
                if (!(words >> word)) return fail("missing value after '" + option + "'");
                if (option == "at") {
                    if (!parseNumber(word, wall.at) || wall.at < 0) return fail("expected a frame of the clip, found '" + word + "'");
                } else if (!setting(option, word, wall)) {
                    return false;
                }
            }
            level.walls.push_back(wall);
            continue;
        }

        // keywords with exactly one value
        std::string extra;
        if (words >> extra) return fail("unexpected '" + extra + "' after the value of '" + key + "'");
        if (key == "version") {
            int version = 0;
            if (!parseNumber(word, version) || version != 1) return fail("unsupported version '" + word + "' (this program reads version 1)");
        } else if (key == "timing") {
            const std::string w = lowerCase(word);
            if (w == "clip") level.timing = Timing::Clip;
            else if (w == "sequence") level.timing = Timing::Sequence;
            else return fail("expected 'clip' or 'sequence', found '" + word + "'");
        } else if (key == "pass") {
            if (!parseNumber(word, level.pass) || !(level.pass > 0.0f && level.pass <= 100.0f))
                return fail("expected a share above 0 and up to 100 (%), found '" + word + "'");
        } else if (key == "fill") {
            if (!parseNumber(word, level.fill) || !(level.fill >= 0.0f && level.fill <= 100.0f))
                return fail("expected a share from 0 to 100 (%), found '" + word + "'");
        } else if (key == "margin" || key == "approach" || key == "pause") {
            if (!setting(key, word, settings)) return false;
        } else {
            return fail("unknown keyword '" + key + "'");
        }
    }
    if (level.clip.empty()) {
        error = "the file has no 'clip' line";
        return false;
    }
    if (level.walls.empty()) {
        error = "the file has no 'wall' lines";
        return false;
    }
    if (level.name.empty()) level.name = pathToUtf8(utf8ToPath(utf8Path).stem());
    if (level.timing == Timing::Clip)
        std::stable_sort(level.walls.begin(), level.walls.end(), [](const WallSpec& a, const WallSpec& b) { return a.at < b.at; });
    *this = std::move(level);
    return true;
}

std::string resolveLevelPath(const std::string& nameOrPath) {
    if (isFile(nameOrPath)) return nameOrPath;
    const std::string listed = assetPath("levels/" + nameOrPath);
    return isFile(listed) ? listed : (isFile(listed + ".txt") ? listed + ".txt" : nameOrPath);
}

std::vector<std::string> levelFiles() {
    std::vector<std::string> files;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(utf8ToPath(assetPath("levels")), ec))
        if (entry.is_regular_file(ec) && entry.path().extension() == ".txt") files.push_back(pathToUtf8(entry.path()));
    std::sort(files.begin(), files.end());
    return files;
}

std::string findLevelClip(const WallLevel& level, const std::string& loadedClip) {
    if (!loadedClip.empty() && lowerCase(fileName(loadedClip)) == lowerCase(level.clip)) return loadedClip;
    const std::string beside = pathToUtf8(utf8ToPath(level.path).parent_path() / utf8ToPath(level.clip));
    if (isFile(beside)) return beside;
    const std::string listed = assetPath("mocap/" + level.clip);
    return isFile(listed) ? listed : std::string();
}
