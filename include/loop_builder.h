#ifndef ATG_ENGINE_SIM_LOOP_BUILDER_H
#define ATG_ENGINE_SIM_LOOP_BUILDER_H

#include <cstddef>
#include <vector>

// Cuts seamlessly repeating clips out of a longer recording of a periodic
// signal (ex. an engine held at a constant speed).
class LoopBuilder {
public:
    struct Region {
        size_t start = 0;
        size_t end = 0;
        int cycles = 0;
    };

    struct Loop {
        std::vector<float> samples;
        size_t crossfadeLength = 0;
        float correlation = 0.0f;
    };

    // Picks the cut points of a loop from the positions (in samples) at which
    // the recorded signal began a new cycle. The loop starts on the first
    // cycle at or after minStart and spans the whole number of cycles that is
    // closest to targetLength. Returns false if the recording does not contain
    // enough cycles yet.
    static bool selectRegion(
        const std::vector<double> &cycleStarts,
        double minStart,
        double targetLength,
        Region *region);

    // Extracts samples [start, end) as a loop. So that the end of the loop
    // flows into its beginning, the samples that precede start are faded in
    // over the last samples of the loop. The beginning of the loop is left
    // untouched, which means that audio ending at start (ex. a startup sound)
    // continues into the loop exactly as it was recorded.
    //
    // For the seam to be inaudible start and end must fall on the same phase
    // of the signal. The crossfade is shortened if fewer than crossfadeLength
    // samples precede start or if it would cover more than half of the loop.
    static Loop build(
        const std::vector<float> &recording,
        size_t start,
        size_t end,
        size_t crossfadeLength);
};

#endif /* ATG_ENGINE_SIM_LOOP_BUILDER_H */
