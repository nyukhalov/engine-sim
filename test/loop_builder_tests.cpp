#include <gtest/gtest.h>

#include "../include/loop_builder.h"
#include "../include/wav_file.h"

#include <cmath>
#include <cstdio>
#include <filesystem>

namespace {

    constexpr double Pi = 3.14159265358979323846;

    // A sine wave with a period of 100 samples and an optional linear drift
    std::vector<float> generateRecording(size_t samples, double drift = 0.0) {
        std::vector<float> recording(samples);
        for (size_t i = 0; i < samples; ++i) {
            recording[i] = (float)(1000.0 * std::sin(2 * Pi * i / 100.0) + drift * i);
        }

        return recording;
    }

} /* namespace */

TEST(LoopBuilderTests, SelectRegionUsesWholeCycles) {
    std::vector<double> cycleStarts;
    for (int i = 0; i < 20; ++i) {
        cycleStarts.push_back(37.4 + 100.0 * i);
    }

    LoopBuilder::Region region;
    ASSERT_TRUE(LoopBuilder::selectRegion(cycleStarts, 150.0, 1040.0, &region));

    EXPECT_EQ(region.start, 237);
    EXPECT_EQ(region.end, 1237);
    EXPECT_EQ(region.cycles, 10);
}

TEST(LoopBuilderTests, SelectRegionAlwaysIncludesACycle) {
    const std::vector<double> cycleStarts = { 0.0, 100.0, 200.0 };

    LoopBuilder::Region region;
    ASSERT_TRUE(LoopBuilder::selectRegion(cycleStarts, 0.0, 10.0, &region));

    EXPECT_EQ(region.start, 0);
    EXPECT_EQ(region.end, 100);
    EXPECT_EQ(region.cycles, 1);
}

TEST(LoopBuilderTests, SelectRegionWaitsForEnoughCycles) {
    const std::vector<double> cycleStarts = { 0.0, 100.0, 200.0, 300.0 };

    LoopBuilder::Region region;
    EXPECT_FALSE(LoopBuilder::selectRegion(cycleStarts, 0.0, 400.0, &region));
    EXPECT_FALSE(LoopBuilder::selectRegion(cycleStarts, 250.0, 100.0, &region));
    EXPECT_FALSE(LoopBuilder::selectRegion({}, 0.0, 100.0, &region));
}

TEST(LoopBuilderTests, PeriodicSignalIsUnchanged) {
    const std::vector<float> recording = generateRecording(2000);

    const LoopBuilder::Loop loop = LoopBuilder::build(recording, 300, 1300, 50);

    ASSERT_EQ(loop.samples.size(), 1000);
    EXPECT_EQ(loop.crossfadeLength, 50);
    EXPECT_NEAR(loop.correlation, 1.0f, 1E-4f);

    for (size_t i = 0; i < loop.samples.size(); ++i) {
        EXPECT_NEAR(loop.samples[i], recording[300 + i], 0.1f);
    }
}

TEST(LoopBuilderTests, EndOfLoopFlowsIntoItsStart) {
    // The drift makes the end of the loop differ from what precedes its start
    const std::vector<float> recording = generateRecording(2000, 0.5);

    const LoopBuilder::Loop loop = LoopBuilder::build(recording, 300, 1300, 50);

    ASSERT_EQ(loop.samples.size(), 1000);

    // Everything before the crossfade is a plain copy
    for (size_t i = 0; i < 950; ++i) {
        EXPECT_EQ(loop.samples[i], recording[300 + i]);
    }

    // Without a crossfade the seam would jump by the drift over the loop (500)
    const float seam = loop.samples.front() - loop.samples.back();
    const float original = recording[300] - recording[299];
    EXPECT_NEAR(seam, original, 15.0f);

    // The crossfade spreads that jump out evenly instead of moving it elsewhere
    for (size_t i = 950; i < 1000; ++i) {
        const float step = loop.samples[i] - loop.samples[i - 1];
        EXPECT_NEAR(step, recording[300 + i] - recording[299 + i], 25.0f);
    }
}

TEST(LoopBuilderTests, CrossfadeIsLimitedByAvailableSamples) {
    const std::vector<float> recording = generateRecording(2000);

    // Only 10 samples precede the loop
    EXPECT_EQ(LoopBuilder::build(recording, 10, 1010, 50).crossfadeLength, 10);

    // The crossfade never covers more than half of the loop
    EXPECT_EQ(LoopBuilder::build(recording, 500, 600, 400).crossfadeLength, 50);

    const LoopBuilder::Loop plain = LoopBuilder::build(recording, 0, 100, 50);
    EXPECT_EQ(plain.crossfadeLength, 0);
    for (size_t i = 0; i < 100; ++i) {
        EXPECT_EQ(plain.samples[i], recording[i]);
    }
}

TEST(WavFileTests, WriteThenRead) {
    const std::string filename =
        (std::filesystem::temp_directory_path() / "engine_sim_wav_file_test.wav").string();
    const std::vector<int16_t> written = { 0, 1, -1, 12345, -12345, INT16_MAX, INT16_MIN };

    ASSERT_TRUE(WavFile::write(filename, written, 44100));

    std::vector<int16_t> read;
    ASSERT_TRUE(WavFile::read(filename, &read));
    EXPECT_EQ(read, written);

    std::remove(filename.c_str());

    EXPECT_FALSE(WavFile::read(filename, &read));
}
