#ifndef ATG_ENGINE_SIM_AUDIO_EXPORTER_H
#define ATG_ENGINE_SIM_AUDIO_EXPORTER_H

#include "engine.h"
#include "loop_builder.h"
#include "simulator.h"
#include "transmission.h"
#include "vehicle.h"

#include <string>
#include <vector>

// Runs an engine simulation without a window or an audio device and records
// its sound as clips that can be played back by another application.
class AudioExporter {
public:
    static constexpr int SampleRate = 44100;

    struct Settings {
        double loopLength = 3.0;        // Approximate length of a loop [s]
        double crossfadeLength = 0.1;   // Length of the fade that closes a loop [s]
        double settleTime = 2.0;        // Time given to the engine to reach a steady state [s]
        double maxCrankTime = 5.0;      // Longest time the starter is kept engaged [s]
    };

    struct Clip {
        std::vector<float> samples;     // Unclipped, int16 scale
        bool looped = false;
        double rpm = 0.0;               // Measured average speed (loops only)
        int cycles = 0;                 // Engine cycles in the loop
        size_t crossfadeLength = 0;     // [samples]
        double seamCorrelation = 0.0;   // Similarity of the audio mixed by the crossfade, 1 = identical
    };

public:
    AudioExporter();
    ~AudioExporter();

    bool initialize(
        Engine *engine,
        Vehicle *vehicle,
        Transmission *transmission,
        const Settings &settings);

    // Starts the engine from rest and measures the speed that it idles at.
    // This takes as long as the engine needs to stop drifting, so it is meant
    // to be run on a copy of the engine that is not used for anything else.
    bool measureIdle(double *idleRpm);

    // Starts the engine from rest and, once it has settled, eases it to a
    // fixed speed and speed control (throttle) setting to record the loop
    // that the startup sound runs into. The startup clip ends on the exact
    // sample where the loop begins.
    bool recordStartup(double rpm, double speedControl, Clip *startup, Clip *loop);

    // Holds the engine at a fixed speed and speed control (throttle) setting.
    bool recordLoop(double rpm, double speedControl, Clip *loop);

    const std::string &getError() const { return m_error; }

private:
    bool startEngine();
    void beginRecording();
    void holdSpeed(double rpm, double speedControl);
    void simulateBlock();
    void simulate(double duration);
    double recordedTime() const;
    bool isRunningAbove(double rpm, int cycles) const;
    bool measureRpm(double start, double *rpm) const;
    bool recordLoopRegion(size_t minStart, Clip *loop, LoopBuilder::Region *region);

private:
    Settings m_settings;

    Engine *m_engine;
    Simulator *m_simulator;

    // Everything below is relative to the last call to beginRecording()
    std::vector<float> m_recording;
    std::vector<double> m_cycleStarts;  // [samples]
    long long m_steps;

    double m_lastCycleAngle;
    std::string m_error;
};

#endif /* ATG_ENGINE_SIM_AUDIO_EXPORTER_H */
