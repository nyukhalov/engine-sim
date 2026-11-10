#include "../include/loop_builder.h"

#include <algorithm>
#include <cassert>
#include <cmath>

bool LoopBuilder::selectRegion(
    const std::vector<double> &cycleStarts,
    double minStart,
    double targetLength,
    Region *region)
{
    const size_t n = cycleStarts.size();

    size_t first = 0;
    while (first < n && cycleStarts[first] < minStart) ++first;

    if (first + 1 >= n) return false;

    const double period = cycleStarts[first + 1] - cycleStarts[first];
    if (period <= 0) return false;

    const int cycles = std::max(1, (int)std::lround(targetLength / period));
    if (first + cycles >= n) return false;

    region->start = (size_t)std::llround(cycleStarts[first]);
    region->end = (size_t)std::llround(cycleStarts[first + cycles]);
    region->cycles = cycles;

    return region->end > region->start;
}

LoopBuilder::Loop LoopBuilder::build(
    const std::vector<float> &recording,
    size_t start,
    size_t end,
    size_t crossfadeLength)
{
    assert(start < end && end <= recording.size());

    Loop loop;
    loop.samples.assign(recording.begin() + start, recording.begin() + end);

    const size_t n = end - start;
    const size_t fade = std::min({ crossfadeLength, start, n / 2 });
    loop.crossfadeLength = fade;
    if (fade == 0) return loop;

    const float *tail = loop.samples.data() + (n - fade);
    const float *lead = recording.data() + (start - fade);

    // The two signals being mixed are neither identical (a plain linear fade
    // would be exact) nor unrelated (an equal-power fade would be exact). The
    // fade is normalized using their measured correlation so that loudness
    // stays constant across the seam in either case.
    double tailPower = 0, leadPower = 0, product = 0;
    for (size_t i = 0; i < fade; ++i) {
        tailPower += (double)tail[i] * tail[i];
        leadPower += (double)lead[i] * lead[i];
        product += (double)tail[i] * lead[i];
    }

    const double denominator = std::sqrt(tailPower * leadPower);
    const double correlation = (denominator > 0)
        ? std::min(1.0, std::max(0.0, product / denominator))
        : 1.0;
    loop.correlation = (float)correlation;

    for (size_t i = 0; i < fade; ++i) {
        const double s = (double)(i + 1) / (fade + 1);
        const double a = 1 - s;
        const double b = s;
        const double gain = 1 / std::sqrt(a * a + b * b + 2 * correlation * a * b);

        loop.samples[n - fade + i] = (float)(gain * (a * tail[i] + b * lead[i]));
    }

    return loop;
}
