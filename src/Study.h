#pragma once

#include <cstddef>
#include <string>
#include <vector>

// One round of a participant: a character with a deformer in a level.
struct StudyRound {
    std::string character;  // the mesh as the study file names it
    std::string deformer;   // its command-line name
    std::string level;      // as the study file names it
    int place = 0;          // in the participant's order, from 1; 0: the practice round
};

// A study: everyone plays every character with every deformer once, each round in one of the levels. The
// participant's number alone decides the order, so nothing has to be drawn or written down before.
//
// File format (UTF-8; '#' starts a comment; the keywords in any order, each with one value):
//   version 1
//   name <text>                     shown in the window; default: the file's name
//   character <mesh>                one line for each: a path, or a path in the assets folder. The mesh's saved
//                                   or automatic binding is used.
//   deformer <eigen|sr|ae|arap|lbs> one line for each
//   level <name>                    one line for each: a path, or a file in assets/levels with or without '.txt'
//   iterations <1 to 100>           ARAP iterations for each pose; default: 10
//   blocks <characters|deformers>   the rounds with one character (the default) or one deformer follow each other
//   practice <mesh>                 a round with this character before the others, with the deformer the
//                                   participant begins with
//   practice_level <name>           its level; default: the first level
struct Study {
    std::string path;
    std::string name;
    std::vector<std::string> characters, deformers, levels;
    int iterations = 10;
    bool blocksOfCharacters = true;
    std::string practiceCharacter;  // empty: no practice round
    std::string practiceLevel;

    // Also checks that the meshes and the levels are there. Leaves the study unchanged on failure.
    bool load(const std::string& utf8Path, std::string& error);

    // The participant's rounds in their order, the practice round first. 'participant' counts from 1.
    //   The blocks follow a balanced Latin square. Inside the blocks so do the rounds: from one block to the
    //   next and from one participant to the next, they begin with the next row of the square. The levels
    //   rotate so that the deformers, the characters and the places all get each of them.
    std::vector<StudyRound> rounds(int participant) const;

    // After so many participants the order is even, and again after every so many more. 0 if it never is.
    // Even means that each of these came up equally often: each character and each deformer at each place,
    // each pair of them at each place of a block, each block right after each other one, the same for the
    // rounds inside the blocks, and each level at each place and with each character, deformer and pair.
    int evenAfter() const;
};

// One participant's way through a study. A round that was played to its end is followed by the next one that
// was not played yet (a practice round that was skipped does not come back). Any other round can be chosen
// instead, for example to repeat one that went wrong.
class StudyRun {
public:
    StudyRun(Study study, int participant);

    const Study& study() const { return m_Study; }
    int participant() const { return m_Participant; }
    const std::vector<StudyRound>& rounds() const { return m_Rounds; }
    bool played(std::size_t round) const { return m_Played[round]; }
    bool complete() const;  // every round was played, not counting the practice round
    // The round that is on or that comes next, and its index; nullptr and rounds().size() after the last one.
    const StudyRound* current() const { return m_Current < m_Rounds.size() ? &m_Rounds[m_Current] : nullptr; }
    std::size_t currentIndex() const { return m_Current; }
    void choose(std::size_t round) { if (round < m_Rounds.size()) m_Current = round; }
    void finishRound();  // the current round was played to its end

private:
    Study m_Study;
    int m_Participant;
    std::vector<StudyRound> m_Rounds;
    std::vector<bool> m_Played;
    std::size_t m_Current = 0;
};

// "round 2", or "practice": what a round is called on the screen.
std::string roundTitle(const StudyRound& round);

// A study by its path, or by its name in assets/studies, with or without '.txt'.
std::string resolveStudyPath(const std::string& nameOrPath);

// The study files in assets/studies, sorted by name.
std::vector<std::string> studyFiles();

// Prints the orders of the first participants (0: until the order is even) and after how many it is even.
// Returns the exit code: 0, or 1 if the file cannot be used.
int printStudyOrders(const std::string& nameOrPath, int participants);
