#include <gtest/gtest.h>

#include "../include/loop_aligner.h"

#include <cmath>

namespace {

    constexpr double Pi = 3.14159265358979323846;

    // One cycle of a signal without any symmetry, x is in cycles
    double cycleShape(double x) {
        return 1000.0 * std::sin(2 * Pi * x) + 600.0 * std::sin(4 * Pi * x + 1.0);
    }

    // A loop that begins the given fraction of a cycle into the signal
    std::vector<float> generateLoop(size_t samples, int cycles, double phase) {
        std::vector<float> loop(samples);
        for (size_t i = 0; i < samples; ++i) {
            loop[i] = (float)cycleShape(phase + (double)i * cycles / samples);
        }

        return loop;
    }

    // Distance between two positions in a cycle
    double phaseDistance(double a, double b) {
        const double d = std::abs(a - b);
        return std::min(d, 1.0 - d);
    }

} /* namespace */

TEST(LoopAlignerTests, CycleProfileAveragesCycles) {
    // Long cycles are averaged down, short ones are interpolated
    for (const size_t samples : { (size_t)40000, (size_t)3000 }) {
        const std::vector<float> profile =
            LoopAligner::cycleProfile(generateLoop(samples, 8, 0.0), 8);

        ASSERT_EQ(profile.size(), LoopAligner::Resolution);
        for (int i = 0; i < LoopAligner::Resolution; ++i) {
            EXPECT_NEAR(profile[i], cycleShape((i + 0.5) / LoopAligner::Resolution), 5.0);
        }
    }
}

TEST(LoopAlignerTests, CycleProfileOfNothingIsSilent) {
    const std::vector<float> profile = LoopAligner::cycleProfile({}, 4);

    ASSERT_EQ(profile.size(), LoopAligner::Resolution);
    for (const float sample : profile) {
        EXPECT_EQ(sample, 0.0f);
    }
}

TEST(LoopAlignerTests, AlignsLinkedLoops) {
    // Loops of different speeds that begin at different points of the cycle
    const double phases[] = { 0.3, 0.75, 0.1, 0.5 };
    const std::vector<std::vector<float>> profiles = {
        LoopAligner::cycleProfile(generateLoop(44100, 10, phases[0]), 10),
        LoopAligner::cycleProfile(generateLoop(44100, 25, phases[1]), 25),
        LoopAligner::cycleProfile(generateLoop(30000, 40, phases[2]), 40),
        LoopAligner::cycleProfile(generateLoop(44100, 90, phases[3]), 90)
    };

    const LoopAligner::Alignment alignment =
        LoopAligner::align(profiles, { { 0, 1 }, { 1, 2 }, { 3, 2 }, { 0, 3 } });

    ASSERT_EQ(alignment.shifts.size(), 4);
    EXPECT_EQ(alignment.shifts[0], 0.0);

    // Every loop ends up at the point of the cycle where the first one begins
    for (int i = 1; i < 4; ++i) {
        EXPECT_GE(alignment.shifts[i], 0.0);
        EXPECT_LT(alignment.shifts[i], 1.0);
        EXPECT_LT(phaseDistance(std::fmod(phases[i] + alignment.shifts[i], 1.0), phases[0]), 0.002);
    }

    EXPECT_LT(alignment.correlationBefore, 0.5);
    EXPECT_NEAR(alignment.correlationAfter, 1.0, 1E-3);
}

TEST(LoopAlignerTests, EachGroupKeepsItsFirstLoop) {
    const std::vector<std::vector<float>> profiles = {
        LoopAligner::cycleProfile(generateLoop(44100, 10, 0.0), 10),
        LoopAligner::cycleProfile(generateLoop(44100, 10, 0.2), 10),
        LoopAligner::cycleProfile(generateLoop(44100, 10, 0.6), 10),
        LoopAligner::cycleProfile(generateLoop(44100, 10, 0.9), 10)
    };

    // Loop 1 is not linked to anything, loops 2 and 3 only to each other
    const LoopAligner::Alignment alignment = LoopAligner::align(profiles, { { 3, 2 } });

    EXPECT_EQ(alignment.shifts[0], 0.0);
    EXPECT_EQ(alignment.shifts[1], 0.0);
    EXPECT_EQ(alignment.shifts[2], 0.0);
    EXPECT_LT(phaseDistance(std::fmod(0.9 + alignment.shifts[3], 1.0), 0.6), 0.002);
}

TEST(LoopAlignerTests, NothingToAlign) {
    const LoopAligner::Alignment alignment = LoopAligner::align({}, {});

    EXPECT_TRUE(alignment.shifts.empty());
    EXPECT_EQ(alignment.correlationBefore, 0.0);
    EXPECT_EQ(alignment.correlationAfter, 0.0);
}

TEST(LoopAlignerTests, ShiftMovesTheStartOfTheLoop) {
    // Two cycles of five samples
    std::vector<float> loop = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9 };

    EXPECT_EQ(LoopAligner::shift(&loop, 2, 0.4), 2);
    EXPECT_EQ(loop, (std::vector<float>{ 2, 3, 4, 5, 6, 7, 8, 9, 0, 1 }));

    EXPECT_EQ(LoopAligner::shift(&loop, 2, 0.0), 0);
    EXPECT_EQ(loop, (std::vector<float>{ 2, 3, 4, 5, 6, 7, 8, 9, 0, 1 }));
}
