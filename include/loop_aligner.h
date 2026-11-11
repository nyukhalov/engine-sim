#ifndef ATG_ENGINE_SIM_LOOP_ALIGNER_H
#define ATG_ENGINE_SIM_LOOP_ALIGNER_H

#include <cstddef>
#include <vector>

// Lines up loops of a periodic signal (ex. an engine at different speeds) so
// that they reinforce each other instead of cancelling out when they are
// mixed while being played back at the same number of cycles per second.
//
// Loops that begin on the same crankshaft angle are not in phase yet. The
// sound reaches the listener after a delay that does not depend on the speed
// of the engine, which is a different fraction of a cycle at every speed.
class LoopAligner {
public:
    // Points per cycle at which the loops are compared
    static constexpr int Resolution = 1024;

    // Two loops that will be mixed with each other
    struct Link {
        size_t a = 0;
        size_t b = 0;
    };

    struct Alignment {
        // For each loop, the fraction of a cycle [0, 1) by which its start
        // has to be moved forward
        std::vector<double> shifts;

        // Similarity of linked loops averaged over all links, 1 = identical
        double correlationBefore = 0.0;
        double correlationAfter = 0.0;
    };

    // Averages the cycles of a loop into the shape of a single cycle, sampled
    // at Resolution points.
    static std::vector<float> cycleProfile(const std::vector<float> &loop, int cycles);

    // Finds the shifts that make linked loops as similar as possible. The
    // first loop of every group of linked loops stays where it is.
    static Alignment align(
        const std::vector<std::vector<float>> &profiles,
        const std::vector<Link> &links);

    // Moves the start of a loop forward by a fraction of a cycle and returns
    // the number of samples it was moved by.
    static size_t shift(std::vector<float> *loop, int cycles, double fraction);
};

#endif /* ATG_ENGINE_SIM_LOOP_ALIGNER_H */
