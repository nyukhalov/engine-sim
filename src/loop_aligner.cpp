#include "../include/loop_aligner.h"

#include <algorithm>
#include <cmath>

namespace {

    constexpr int N = LoopAligner::Resolution;

    // Passes over all loops after which the search for better shifts stops
    constexpr int MaxPasses = 16;

    // table[l] is the correlation of a and b after a was moved forward by l
    // points more than b
    std::vector<float> correlate(const std::vector<float> &a, const std::vector<float> &b) {
        std::vector<float> table(N, 0.0f);

        double energyA = 0, energyB = 0;
        for (int i = 0; i < N; ++i) {
            energyA += (double)a[i] * a[i];
            energyB += (double)b[i] * b[i];
        }

        const double scale = std::sqrt(energyA * energyB);
        if (scale <= 0) return table;

        for (int l = 0; l < N; ++l) {
            double sum = 0;
            for (int i = 0; i < N - l; ++i) sum += (double)a[i + l] * b[i];
            for (int i = N - l; i < N; ++i) sum += (double)a[i + l - N] * b[i];

            table[l] = (float)(sum / scale);
        }

        return table;
    }

    int wrap(int i) {
        return ((i % N) + N) % N;
    }

} /* namespace */

std::vector<float> LoopAligner::cycleProfile(const std::vector<float> &loop, int cycles) {
    std::vector<float> profile(N, 0.0f);
    if (loop.empty() || cycles <= 0) return profile;

    const size_t n = loop.size();
    const double cycleLength = (double)n / cycles;

    // Each point is the average of the part of the cycle that it covers
    const int subsamples = std::max(1, (int)std::ceil(cycleLength / N));

    std::vector<double> sum(N, 0.0);
    for (int cycle = 0; cycle < cycles; ++cycle) {
        for (int i = 0; i < N; ++i) {
            for (int j = 0; j < subsamples; ++j) {
                const double x = (cycle + (i + (j + 0.5) / subsamples) / N) * cycleLength;
                const size_t i0 = (size_t)x;
                const double f = x - i0;

                sum[i] += (1 - f) * loop[i0 % n] + f * loop[(i0 + 1) % n];
            }
        }
    }

    double mean = 0;
    for (const double s : sum) mean += s / N;

    for (int i = 0; i < N; ++i) {
        profile[i] = (float)((sum[i] - mean) / ((double)cycles * subsamples));
    }

    return profile;
}

LoopAligner::Alignment LoopAligner::align(
    const std::vector<std::vector<float>> &profiles,
    const std::vector<Link> &links)
{
    const size_t n = profiles.size();

    std::vector<std::vector<float>> tables;
    for (const Link &link : links) {
        tables.push_back(correlate(profiles[link.a], profiles[link.b]));
    }

    std::vector<int> shifts(n, 0);
    std::vector<bool> placed(n, false), fixed(n, false);

    // Finds the shift of a loop that suits the loops it is linked to best.
    // Returns false if none of them has been placed yet.
    const auto place = [&](size_t loop) {
        std::vector<double> score(N, 0.0);
        bool linked = false;

        for (size_t i = 0; i < links.size(); ++i) {
            const bool isA = links[i].a == loop;
            const size_t other = isA ? links[i].b : links[i].a;
            if ((!isA && links[i].b != loop) || other == loop || !placed[other]) continue;

            for (int s = 0; s < N; ++s) {
                const int l = isA ? s - shifts[other] : shifts[other] - s;
                score[s] += tables[i][wrap(l)];
            }

            linked = true;
        }

        if (linked) {
            shifts[loop] = (int)(std::max_element(score.begin(), score.end()) - score.begin());
        }

        return linked;
    };

    const auto averageCorrelation = [&](bool shifted) {
        double sum = 0;
        for (size_t i = 0; i < links.size(); ++i) {
            const int l = shifted ? shifts[links[i].a] - shifts[links[i].b] : 0;
            sum += tables[i][wrap(l)];
        }

        return links.empty() ? 0.0 : sum / links.size();
    };

    Alignment alignment;
    alignment.correlationBefore = averageCorrelation(false);

    // Start from the first loop of each group and work outwards
    for (size_t first = 0; first < n; ++first) {
        if (placed[first]) continue;

        placed[first] = fixed[first] = true;

        bool grown = true;
        while (grown) {
            grown = false;
            for (size_t i = 0; i < n; ++i) {
                if (!placed[i] && place(i)) {
                    placed[i] = true;
                    grown = true;
                }
            }
        }
    }

    // A loop was placed before some of the loops it is linked to. Now that
    // all of them are known, look for a shift that suits all of them.
    for (int pass = 0; pass < MaxPasses; ++pass) {
        bool changed = false;
        for (size_t i = 0; i < n; ++i) {
            if (fixed[i]) continue;

            const int previous = shifts[i];
            place(i);
            changed = changed || shifts[i] != previous;
        }

        if (!changed) break;
    }

    alignment.correlationAfter = averageCorrelation(true);
    for (const int s : shifts) {
        alignment.shifts.push_back((double)s / N);
    }

    return alignment;
}

size_t LoopAligner::shift(std::vector<float> *loop, int cycles, double fraction) {
    if (loop->empty() || cycles <= 0) return 0;

    const double cycleLength = (double)loop->size() / cycles;
    const size_t samples = (size_t)std::llround(fraction * cycleLength) % loop->size();

    std::rotate(loop->begin(), loop->begin() + samples, loop->end());

    return samples;
}
