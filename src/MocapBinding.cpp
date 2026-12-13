#include "MocapBinding.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstring>
#include <fstream>
#include <sstream>

#include "AssetPath.h"
#include "DeformableModel.h"

namespace {

// Automatic binding, as fractions of the mesh's bounding box.
const float kBaseBand = 0.10f;   // locked: the bottom 10 % of the height
const float kSideBand = 0.15f;   // a hand tip is the highest point in the outer 15 % of the width
const float kTipRadius = 0.10f;  // a group is the sphere of 10 % of the height around its tip
const float kTrunkMargin = 1.25f;  // the trunk is taken as 25 % wider than the locked base (the cactus widens a little)

std::string lowerCase(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool parseInt(const std::string& word, int& out) {
    const auto result = std::from_chars(word.data(), word.data() + word.size(), out);
    return !word.empty() && result.ec == std::errc() && result.ptr == word.data() + word.size();
}

bool parseFloat(const std::string& word, float& out) {
    const auto result = std::from_chars(word.data(), word.data() + word.size(), out);
    return !word.empty() && result.ec == std::errc() && result.ptr == word.data() + word.size();
}

bool parseAxis(const std::string& word, SourceAxis& axis) {
    static const std::pair<const char*, SourceAxis> names[] = {
        {"auto", SourceAxis::Auto}, {"+x", SourceAxis::PosX}, {"x", SourceAxis::PosX}, {"-x", SourceAxis::NegX},
        {"+y", SourceAxis::PosY}, {"y", SourceAxis::PosY}, {"-y", SourceAxis::NegY},
        {"+z", SourceAxis::PosZ}, {"z", SourceAxis::PosZ}, {"-z", SourceAxis::NegZ},
    };
    const std::string w = lowerCase(word);
    for (const auto& [name, value] : names)
        if (w == name) { axis = value; return true; }
    return false;
}

bool parseYesNo(const std::string& word, bool& out) {
    const std::string w = lowerCase(word);
    if (w == "yes" || w == "true" || w == "1") { out = true; return true; }
    if (w == "no" || w == "false" || w == "0") { out = false; return true; }
    return false;
}

void writeIds(std::ostream& out, const std::vector<int>& ids) {
    for (int id : ids) out << ' ' << id;
}

}  // namespace

const char* mappingName(MocapMapping mapping) {
    return mapping == MocapMapping::Mirror ? "mirror" : "anatomical";
}

const char* axisName(SourceAxis axis) {
    switch (axis) {
        case SourceAxis::PosX: return "+X";
        case SourceAxis::NegX: return "-X";
        case SourceAxis::PosY: return "+Y";
        case SourceAxis::NegY: return "-Y";
        case SourceAxis::PosZ: return "+Z";
        case SourceAxis::NegZ: return "-Z";
        default: return "auto";
    }
}

const char* blendWeightsName(BlendWeights weights) {
    return weights == BlendWeights::Harmonic ? "harmonic" : "bounded";
}

const char* groupModeName(GroupMode mode) {
    switch (mode) {
        case GroupMode::Move: return "move";
        case GroupMode::Aim: return "aim";
        case GroupMode::Swing: return "swing";
        default: return "rotate";
    }
}

bool parseGroupMode(const std::string& word, GroupMode& mode) {
    const std::string w = lowerCase(word);
    if (w == "move") mode = GroupMode::Move;
    else if (w == "rotate") mode = GroupMode::Rotate;
    else if (w == "aim") mode = GroupMode::Aim;
    else if (w == "swing") mode = GroupMode::Swing;
    else return false;
    return true;
}

const std::vector<std::string>& mocopiJointNames() {
    static const std::vector<std::string> names = {
        "root", "torso_1", "torso_2", "torso_3", "torso_4", "torso_5", "torso_6", "torso_7", "neck_1", "neck_2", "head",
        "l_shoulder", "l_up_arm", "l_low_arm", "l_hand", "r_shoulder", "r_up_arm", "r_low_arm", "r_hand",
        "l_up_leg", "l_low_leg", "l_foot", "l_toes", "r_up_leg", "r_low_leg", "r_foot", "r_toes",
    };
    return names;
}

// ---------------------------------------------------------------- file

bool MocapBinding::save(const std::string& utf8Path, std::string& error) const {
    std::ofstream out(utf8ToPath(utf8Path), std::ios::binary);
    if (!out) {
        error = "cannot write the file";
        return false;
    }
    out << "# ARAP Visualizer motion-capture binding\n"
           "# Vertex ids are solver ids: render vertices at the same position count once.\n"
           "# group <joint> <move|rotate|aim|swing> <vertex ids>: the vertices follow that joint.\n"
           "# An aim or swing group may be followed by 'from <joint>' (its start joint) and 'pivot <vertex ids>',\n"
           "# a swing group by 'gain <share>' (the share of the limb's turn it makes).\n"
        << "version 1\n"
        << "mesh " << mesh << "\n"
        << "vertices " << vertexCount << "\n"
        << "mapping " << mappingName(mapping) << "\n"
        << "ignore_turns " << (ignoreTurns ? "yes" : "no") << "\n"
        << "up " << axisName(up) << "\n"
        << "facing " << axisName(facing) << "\n"
        << "scale " << scale << "\n"
        << "root " << root << "\n"
        << "lbs_weights " << blendWeightsName(lbsWeights) << "\n"
        << "locked";
    writeIds(out, locked);
    out << "\n";
    for (const BindingGroup& group : groups) {
        out << "group " << group.joint << ' ' << groupModeName(group.mode);
        writeIds(out, group.vertices);
        out << "\n";
        if (!group.from.empty()) out << "from " << group.from << "\n";
        if (!group.pivot.empty()) {
            out << "pivot";
            writeIds(out, group.pivot);
            out << "\n";
        }
        if (group.mode == GroupMode::Swing) out << "gain " << group.gain << "\n";
    }
    out.flush();
    if (!out) {
        error = "writing the file failed";
        return false;
    }
    return true;
}

bool MocapBinding::load(const std::string& utf8Path, std::string& error) {
    std::ifstream in(utf8ToPath(utf8Path), std::ios::binary);
    if (!in) {
        error = "cannot open the file";
        return false;
    }
    MocapBinding b;
    b.vertexCount = -1;
    std::string line;
    int lineNumber = 0;
    auto fail = [&](const std::string& what) {
        error = "line " + std::to_string(lineNumber) + ": " + what;
        return false;
    };

    while (std::getline(in, line)) {
        ++lineNumber;
        if (const std::size_t hash = line.find('#'); hash != std::string::npos) line.erase(hash);
        std::istringstream words(line);
        std::string key, word;
        if (!(words >> key)) continue;

        if (key == "mesh") {  // the rest of the line: file names may contain spaces
            std::getline(words >> std::ws, b.mesh);
            while (!b.mesh.empty() && std::isspace(static_cast<unsigned char>(b.mesh.back()))) b.mesh.pop_back();
            continue;
        }
        if ((key == "from" || key == "pivot" || key == "gain") && b.groups.empty())
            return fail("'" + key + "' belongs to a group: put it after a 'group' line");
        if (key == "locked" || key == "group" || key == "pivot") {
            std::vector<int>* ids = &b.locked;
            if (key == "group") {
                BindingGroup group;
                std::string mode;
                if (!(words >> group.joint >> mode)) return fail("expected 'group <joint> <move|rotate|aim|swing> <vertex ids>'");
                if (!parseGroupMode(mode, group.mode))
                    return fail("expected 'move', 'rotate', 'aim' or 'swing' after the joint name, found '" + mode + "'");
                b.groups.push_back(std::move(group));
                ids = &b.groups.back().vertices;
            } else if (key == "pivot") {
                ids = &b.groups.back().pivot;
                ids->clear();
            }
            while (words >> word) {
                int id = 0;
                if (!parseInt(word, id) || id < 0) return fail("expected a vertex id, found '" + word + "'");
                ids->push_back(id);
            }
            continue;
        }

        // keywords with exactly one value
        if (!(words >> word)) return fail("missing value after '" + key + "'");
        std::string extra;
        if (words >> extra) return fail("unexpected '" + extra + "' after the value of '" + key + "'");
        if (key == "version") {
            int version = 0;
            if (!parseInt(word, version) || version != 1) return fail("unsupported version '" + word + "' (this program reads version 1)");
        } else if (key == "vertices") {
            if (!parseInt(word, b.vertexCount) || b.vertexCount < 0) return fail("expected a vertex count, found '" + word + "'");
        } else if (key == "mapping") {
            const std::string w = lowerCase(word);
            if (w == "mirror") b.mapping = MocapMapping::Mirror;
            else if (w == "anatomical") b.mapping = MocapMapping::Anatomical;
            else return fail("expected 'mirror' or 'anatomical', found '" + word + "'");
        } else if (key == "ignore_turns") {
            if (!parseYesNo(word, b.ignoreTurns)) return fail("expected 'yes' or 'no', found '" + word + "'");
        } else if (key == "up" || key == "facing") {
            if (!parseAxis(word, key == "up" ? b.up : b.facing)) return fail("expected auto, +X, -X, +Y, -Y, +Z or -Z, found '" + word + "'");
        } else if (key == "scale") {
            if (!parseFloat(word, b.scale) || !(b.scale > 0.0f)) return fail("expected a positive scale, found '" + word + "'");
        } else if (key == "root") {
            b.root = word;
        } else if (key == "lbs_weights") {
            const std::string w = lowerCase(word);
            if (w == "bounded") b.lbsWeights = BlendWeights::Bounded;
            else if (w == "harmonic") b.lbsWeights = BlendWeights::Harmonic;
            else return fail("expected 'bounded' or 'harmonic', found '" + word + "'");
        } else if (key == "from") {
            b.groups.back().from = word;
        } else if (key == "gain") {
            float gain = 0.0f;
            if (!parseFloat(word, gain) || !(gain >= 0.0f && gain <= 4.0f)) return fail("expected a gain from 0 to 4, found '" + word + "'");
            b.groups.back().gain = gain;
        } else {
            return fail("unknown keyword '" + key + "'");
        }
    }
    if (b.vertexCount < 0) {
        error = "the file has no 'vertices' line";
        return false;
    }
    *this = std::move(b);
    return true;
}

bool MocapBinding::validate(int solverVertexCount, std::string& error) const {
    std::vector<int> owner(static_cast<std::size_t>(std::max(solverVertexCount, 0)), -1);  // -1 free, -2 locked, >= 0 group
    auto outOfRange = [&](int id) {
        error = "vertex id " + std::to_string(id) + " is out of range (the mesh has " +
                std::to_string(solverVertexCount) + " solver vertices)";
        return false;
    };
    for (int id : locked) {
        if (id >= solverVertexCount) return outOfRange(id);
        owner[id] = -2;
    }
    for (int g = 0; g < static_cast<int>(groups.size()); ++g) {
        if (groups[g].joint.empty()) {
            error = "group " + std::to_string(g + 1) + " has no joint";
            return false;
        }
        for (int id : groups[g].vertices) {
            if (id >= solverVertexCount) return outOfRange(id);
            if (owner[id] == -2) {
                error = "vertex " + std::to_string(id) + " is locked and also in the group of " + groups[g].joint;
                return false;
            }
            if (owner[id] >= 0 && owner[id] != g) {
                error = "vertex " + std::to_string(id) + " is in the groups of " + groups[owner[id]].joint + " and " + groups[g].joint;
                return false;
            }
            owner[id] = g;
        }
        for (int id : groups[g].pivot)
            if (id >= solverVertexCount) return outOfRange(id);
    }
    return true;
}

// ---------------------------------------------------------------- edits

namespace {

// The valid ids, ascending and each once.
std::vector<int> cleanIds(const std::vector<int>& ids, int vertexCount) {
    std::vector<int> out;
    out.reserve(ids.size());
    for (int id : ids)
        if (id >= 0 && (vertexCount <= 0 || id < vertexCount)) out.push_back(id);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

// 'list' without the ids in 'sortedIds'.
void removeIds(std::vector<int>& list, const std::vector<int>& sortedIds) {
    list.erase(std::remove_if(list.begin(), list.end(),
                              [&](int id) { return std::binary_search(sortedIds.begin(), sortedIds.end(), id); }),
               list.end());
}

// 'list' with the ids in 'sortedIds' added, ascending and each once.
void addIds(std::vector<int>& list, const std::vector<int>& sortedIds) {
    list.insert(list.end(), sortedIds.begin(), sortedIds.end());
    std::sort(list.begin(), list.end());
    list.erase(std::unique(list.begin(), list.end()), list.end());
}

}  // namespace

int MocapBinding::addGroup(const std::string& joint, GroupMode mode) {
    groups.push_back({ joint, mode, {} });
    return static_cast<int>(groups.size()) - 1;
}

void MocapBinding::removeGroup(int group) {
    if (group < 0 || group >= static_cast<int>(groups.size())) return;
    groups.erase(groups.begin() + group);
}

void MocapBinding::assign(int group, const std::vector<int>& ids) {
    if (group < 0 || group >= static_cast<int>(groups.size())) return;
    const std::vector<int> clean = cleanIds(ids, vertexCount);
    removeIds(locked, clean);
    for (int g = 0; g < static_cast<int>(groups.size()); ++g)
        if (g != group) removeIds(groups[g].vertices, clean);
    addIds(groups[group].vertices, clean);
}

void MocapBinding::lock(const std::vector<int>& ids) {
    const std::vector<int> clean = cleanIds(ids, vertexCount);
    for (BindingGroup& g : groups) removeIds(g.vertices, clean);
    addIds(locked, clean);
}

void MocapBinding::release(const std::vector<int>& ids) {
    const std::vector<int> clean = cleanIds(ids, vertexCount);
    removeIds(locked, clean);
    for (BindingGroup& g : groups) removeIds(g.vertices, clean);
}

void MocapBinding::setPivot(int group, const std::vector<int>& ids) {
    if (group < 0 || group >= static_cast<int>(groups.size())) return;
    groups[group].pivot = cleanIds(ids, vertexCount);
}

void MocapBinding::clear() {
    locked.clear();
    groups.clear();
}

// ---------------------------------------------------------------- automatic binding

MocapBinding makeAutoBinding(const DeformableModel& model, const std::string& meshName, MocapMapping mapping) {
    MocapBinding b;
    b.mesh = meshName;
    b.vertexCount = model.mergedVertexCount();
    b.mapping = mapping;
    const std::vector<Vector>& rest = model.restPositions();
    const int n = static_cast<int>(rest.size());
    if (n == 0) return b;

    Vector lo = rest[0], hi = rest[0];
    for (const Vector& v : rest) {
        lo = Vector(std::min(lo.X, v.X), std::min(lo.Y, v.Y), std::min(lo.Z, v.Z));
        hi = Vector(std::max(hi.X, v.X), std::max(hi.Y, v.Y), std::max(hi.Z, v.Z));
    }
    const float height = hi.Y - lo.Y;
    const float width = hi.X - lo.X;

    std::vector<char> isLocked(n, 0);
    for (int m = 0; m < n; ++m) {
        if (rest[m].Y <= lo.Y + kBaseBand * height) {
            b.locked.push_back(m);
            isLocked[m] = 1;
        }
    }
    auto highest = [&](auto inBand) {
        int best = -1;
        for (int m = 0; m < n; ++m)
            if (!isLocked[m] && inBand(rest[m]) && (best < 0 || rest[m].Y > rest[best].Y)) best = m;
        return best;
    };
    const bool mirror = mapping == MocapMapping::Mirror;
    struct Tip { int vertex; const char* joint; bool hand; };
    const Tip tips[] = {
        { highest([](const Vector&) { return true; }), "head", false },
        // -X is the left of the screen: the player's left hand in a mirror, their right hand otherwise
        { highest([&](const Vector& p) { return p.X <= lo.X + kSideBand * width; }), mirror ? "l_hand" : "r_hand", true },
        { highest([&](const Vector& p) { return p.X >= hi.X - kSideBand * width; }), mirror ? "r_hand" : "l_hand", true },
    };

    std::vector<int> tipOfGroup;
    std::vector<char> handGroup;
    for (const Tip& tip : tips) {
        if (tip.vertex < 0 || std::find(tipOfGroup.begin(), tipOfGroup.end(), tip.vertex) != tipOfGroup.end()) continue;
        b.groups.push_back({ tip.joint, tip.hand ? GroupMode::Move : GroupMode::Rotate, {} });
        tipOfGroup.push_back(tip.vertex);
        handGroup.push_back(tip.hand ? 1 : 0);
    }
    // every free vertex within the radius joins the group of the nearest tip
    const float radius = kTipRadius * height;
    for (int m = 0; m < n; ++m) {
        if (isLocked[m]) continue;
        int nearest = -1;
        float nearestDistance = radius;
        for (int g = 0; g < static_cast<int>(tipOfGroup.size()); ++g) {
            const float d = (rest[m] - rest[tipOfGroup[g]]).length();
            if (d <= nearestDistance) {
                nearestDistance = d;
                nearest = g;
            }
        }
        if (nearest >= 0) b.groups[nearest].vertices.push_back(m);
    }

    // A hand group aims with the arm, about the ring where its arm leaves the trunk: starting at the
    // tip, flood the arm through the vertices outside the trunk on that side; the ring is the arm's
    // vertices next to the trunk. The trunk is the locked base's width plus a margin.
    if (b.locked.empty()) return b;
    float baseMin = rest[b.locked.front()].X, baseMax = baseMin;
    for (int m : b.locked) {
        baseMin = std::min(baseMin, rest[m].X);
        baseMax = std::max(baseMax, rest[m].X);
    }
    const float trunkCentre = 0.5f * (baseMin + baseMax);
    const float trunkHalfWidth = kTrunkMargin * 0.5f * (baseMax - baseMin);
    std::vector<std::vector<int>> neighbours(n);
    for (int t = 0; t < model.getTriangleCount(); ++t) {
        const DeformableModel::Triangle tri = model.getTriangle(t);
        const int corner[3] = { tri.x, tri.y, tri.z };
        for (int k = 0; k < 3; ++k) {
            neighbours[corner[k]].push_back(corner[(k + 1) % 3]);
            neighbours[corner[(k + 1) % 3]].push_back(corner[k]);
        }
    }
    for (int g = 0; g < static_cast<int>(b.groups.size()); ++g) {
        if (!handGroup[g]) continue;
        const float side = rest[tipOfGroup[g]].X < trunkCentre ? -1.0f : 1.0f;
        auto outside = [&](int m) { return side * (rest[m].X - trunkCentre) > trunkHalfWidth; };
        std::vector<char> inArm(n, 0);
        std::vector<int> queue;
        for (int m : b.groups[g].vertices)
            if (outside(m)) {
                inArm[m] = 1;
                queue.push_back(m);
            }
        for (std::size_t q = 0; q < queue.size(); ++q)
            for (int next : neighbours[queue[q]])
                if (!inArm[next] && outside(next)) {
                    inArm[next] = 1;
                    queue.push_back(next);
                }
        std::vector<int> ring;
        for (int m : queue)
            if (std::any_of(neighbours[m].begin(), neighbours[m].end(), [&](int next) { return !outside(next); }))
                ring.push_back(m);
        if (ring.empty()) continue;  // the arm does not reach the trunk: the group only moves
        std::sort(ring.begin(), ring.end());
        b.groups[g].mode = GroupMode::Aim;
        b.groups[g].pivot = std::move(ring);
    }
    return b;
}

// ---------------------------------------------------------------- joint names

std::string otherSideJoint(const std::string& name) {
    if (name.rfind("l_", 0) == 0) return "r_" + name.substr(2);
    if (name.rfind("r_", 0) == 0) return "l_" + name.substr(2);
    static const std::pair<const char*, const char*> swaps[] = {
        {"Left", "Right"}, {"Right", "Left"}, {"left", "right"}, {"right", "left"},
    };
    for (const auto& [from, to] : swaps) {
        const std::size_t at = name.find(from);
        if (at != std::string::npos) return name.substr(0, at) + to + name.substr(at + std::strlen(from));
    }
    return name;
}

int findJoint(const Skeleton& skeleton, const std::string& name) {
    const int direct = skeleton.find(name);
    if (direct >= 0) return direct;
    // mocopi names first, then common names from other skeletons (CMU, Mixamo)
    static const std::vector<std::vector<const char*>> aliases = {
        {"root", "hips", "pelvis"},
        {"head"},
        {"l_hand", "lefthand", "left_hand", "lhand", "leftwrist"},
        {"r_hand", "righthand", "right_hand", "rhand", "rightwrist"},
        {"l_up_arm", "leftarm", "leftupperarm", "left_upper_arm", "lshoulder"},
        {"r_up_arm", "rightarm", "rightupperarm", "right_upper_arm", "rshoulder"},
        {"l_shoulder", "leftshoulder", "leftcollar", "lcollar"},
        {"r_shoulder", "rightshoulder", "rightcollar", "rcollar"},
    };
    const std::string wanted = lowerCase(name);
    for (const auto& names : aliases) {
        if (std::none_of(names.begin(), names.end(), [&](const char* a) { return wanted == a; })) continue;
        for (const char* alias : names) {
            const int j = skeleton.find(alias);
            if (j >= 0) return j;
        }
    }
    return -1;
}
