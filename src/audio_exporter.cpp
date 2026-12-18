#include "../include/audio_exporter.h"

#include "../include/constants.h"
#include "../include/exhaust_system.h"
#include "../include/impulse_response.h"
#include "../include/units.h"
#include "../include/wav_file.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {

    // Simulated time per synthesizer block. Kept short so that the engine
    // speed is checked often while waiting for it to start.
    constexpr double BlockLength = 0.01;

    // The idle speed is measured once the average speed over a window of
    // this length [s] is this close to that over the window before it. The
    // measurement is given up on after a number of windows.
    constexpr double IdleWindow = 2.0;
    constexpr double IdleTolerance = 0.02;
    constexpr int MaxIdleWindows = 15;

    // Time over which a started engine is brought to the speed of the loop
    // that follows, and time it is held there before the loop begins [s]
    constexpr double EaseTime = 0.5;
    constexpr double HoldTime = 0.5;

} /* namespace */

AudioExporter::AudioExporter() {
    m_engine = nullptr;
    m_simulator = nullptr;
    m_steps = 0;
    m_lastCycleAngle = 0.0;
}

AudioExporter::~AudioExporter() {
    // The simulator is deliberately left alone. Its destructor asserts on
    // state that Simulator::destroy() never releases, and the exporter is a
    // run-once tool that exits right after it is done.
}

bool AudioExporter::initialize(
    Engine *engine,
    Vehicle *vehicle,
    Transmission *transmission,
    const Settings &settings)
{
    m_settings = settings;
    m_engine = engine;

    m_simulator = engine->createSimulator(vehicle, transmission);
    m_simulator->setSimulationFrequency((int)engine->getSimulationFrequency());

    Synthesizer &synthesizer = m_simulator->synthesizer();
    Synthesizer::AudioParameters audioParams = synthesizer.getAudioParameters();
    audioParams.inputSampleNoise = static_cast<float>(engine->getInitialJitter());
    audioParams.airNoise = static_cast<float>(engine->getInitialNoise());
    audioParams.dF_F_mix = static_cast<float>(engine->getInitialHighFrequencyGain());
    synthesizer.setAudioParameters(audioParams);

    for (int i = 0; i < engine->getExhaustSystemCount(); ++i) {
        ImpulseResponse *response = engine->getExhaustSystem(i)->getImpulseResponse();

        std::vector<int16_t> samples;
        if (!WavFile::read(response->getFilename(), &samples) || samples.empty()) {
            m_error = "could not read impulse response (16-bit PCM WAV expected): "
                + response->getFilename();
            return false;
        }

        synthesizer.initializeImpulseResponse(
            samples.data(),
            (unsigned int)samples.size(),
            static_cast<float>(response->getVolume()),
            i);
    }

    m_lastCycleAngle = engine->getOutputCrankshaft()->getCycleAngle();
    beginRecording();

    return true;
}

bool AudioExporter::measureIdle(double *idleRpm) {
    if (!startEngine()) return false;

    // Engines can take several seconds to arrive at their idle speed, can
    // overshoot it on the way and never hold it exactly. Compare the average
    // speed of one window to the next until it stops changing.
    double previous = 0;
    for (int i = 0; i < MaxIdleWindows; ++i) {
        const double start = recordedTime() * SampleRate;
        simulate(IdleWindow);

        double rpm;
        if (!measureRpm(start, &rpm)) {
            m_error = "engine stalled while idling";
            return false;
        }

        if (i > 0 && std::abs(rpm - previous) < IdleTolerance * rpm) {
            *idleRpm = 0.5 * (previous + rpm);
            return true;
        }

        previous = rpm;
    }

    // Still drifting, the latest speed is the best guess
    *idleRpm = previous;

    return true;
}

bool AudioExporter::recordStartup(double rpm, double speedControl, Clip *startup, Clip *loop) {
    if (!startEngine()) return false;

    // Hand the engine over to the dyno at the speed that it is running at
    // and ease it to the speed of the loop from there, a jump in speed would
    // be audible. The recording keeps going, it holds everything since the
    // starter was engaged.
    double from = m_engine->getRpm();
    if (m_cycleStarts.size() >= 2) {
        measureRpm(m_cycleStarts[m_cycleStarts.size() - 2], &from);
    }

    const double start = recordedTime();
    for (double s = 0; s < 1; s = (recordedTime() - start) / EaseTime) {
        holdSpeed(from + s * (rpm - from), speedControl);
        simulateBlock();
    }

    holdSpeed(rpm, speedControl);
    simulate(HoldTime);

    LoopBuilder::Region region;
    if (!recordLoopRegion((size_t)std::llround(recordedTime() * SampleRate), loop, &region)) {
        m_error = "engine is not turning";
        return false;
    }

    *startup = Clip();
    startup->samples.assign(m_recording.begin(), m_recording.begin() + region.start);

    return true;
}

bool AudioExporter::recordLoop(double rpm, double speedControl, Clip *loop) {
    // The dyno holds the engine in whichever direction it is already turning.
    // Make sure that this is the direction in which the starter turns it, the
    // engine might be at rest if it could not be started.
    const double direction = (m_simulator->m_starterMotor.m_rotationSpeed < 0) ? -1.0 : 1.0;
    for (int i = 0; i < m_engine->getCrankshaftCount(); ++i) {
        atg_scs::RigidBody &body = m_engine->getCrankshaft(i)->m_body;
        if (body.v_theta * direction <= 0) {
            body.v_theta = direction * units::rpm(10.0);
        }
    }

    holdSpeed(rpm, speedControl);
    simulate(m_settings.settleTime);
    beginRecording();

    const size_t crossfade = (size_t)std::llround(m_settings.crossfadeLength * SampleRate);

    LoopBuilder::Region region;
    if (!recordLoopRegion(crossfade, loop, &region)) {
        m_error = "engine is not turning";
        return false;
    }

    return true;
}

bool AudioExporter::startEngine() {
    const double starterRpm = units::toRpm(m_engine->getStarterSpeed());

    m_engine->getIgnitionModule()->m_enabled = true;
    m_engine->setSpeedControl(0.0);
    m_simulator->m_dyno.m_enabled = false;
    m_simulator->m_dyno.m_hold = false;
    m_simulator->m_starterMotor.m_enabled = true;

    beginRecording();

    // The starter cannot push the engine past the starter speed, so cycles
    // that average well above it mean that the engine is running on its own.
    // A few of them in a row are required because the first ones to fire are
    // often not enough to keep the engine going.
    while (!isRunningAbove(1.2 * starterRpm, 3) && recordedTime() < m_settings.maxCrankTime) {
        simulateBlock();
    }

    if (m_cycleStarts.size() < 2) {
        m_error = "the starter could not turn the engine over";
        return false;
    }

    m_simulator->m_starterMotor.m_enabled = false;
    simulate(m_settings.settleTime);

    if (m_engine->getRpm() < 0.5 * starterRpm) {
        m_error = "engine did not keep running after the starter was disengaged";
        return false;
    }

    return true;
}

void AudioExporter::holdSpeed(double rpm, double speedControl) {
    m_engine->getIgnitionModule()->m_enabled = true;
    m_engine->setSpeedControl(speedControl);
    m_simulator->m_dyno.m_rotationSpeed = units::rpm(rpm);
    m_simulator->m_dyno.m_enabled = true;
    m_simulator->m_dyno.m_hold = true;
    m_simulator->m_starterMotor.m_enabled = false;
}

void AudioExporter::beginRecording() {
    m_recording.clear();
    m_cycleStarts.clear();
    m_steps = 0;
}

void AudioExporter::simulateBlock() {
    const double cycle = 4 * constants::pi;
    const double samplesPerStep = SampleRate * m_simulator->getTimestep();
    Crankshaft *crankshaft = m_engine->getOutputCrankshaft();

    m_simulator->startFrame(BlockLength);

    while (m_simulator->simulateStep()) {
        const double angle = crankshaft->getCycleAngle();
        const double delta = angle - m_lastCycleAngle;

        if (std::abs(delta) > 0.5 * cycle) {
            // The cycle angle wrapped around, so a new cycle began somewhere
            // in this step. Interpolate to find where.
            const double before = (delta < 0) ? cycle - m_lastCycleAngle : m_lastCycleAngle;
            const double after = (delta < 0) ? angle : cycle - angle;
            const double s = (before + after > 0) ? before / (before + after) : 0.0;

            m_cycleStarts.push_back((m_steps + s) * samplesPerStep);
        }

        m_lastCycleAngle = angle;
        ++m_steps;
    }

    m_simulator->endFrame();
    m_simulator->synthesizer().renderAudioOffline(m_recording);
}

void AudioExporter::simulate(double duration) {
    const double end = recordedTime() + duration;
    while (recordedTime() < end) {
        simulateBlock();
    }
}

double AudioExporter::recordedTime() const {
    return m_steps * m_simulator->getTimestep();
}

bool AudioExporter::isRunningAbove(double rpm, int cycles) const {
    const size_t n = m_cycleStarts.size();
    if (n < (size_t)cycles + 1) return false;

    for (size_t i = n - cycles; i < n; ++i) {
        // One cycle is two revolutions of the crankshaft
        const double period = (m_cycleStarts[i] - m_cycleStarts[i - 1]) / SampleRate;
        if (2 * 60 / period < rpm) return false;
    }

    return true;
}

bool AudioExporter::measureRpm(double start, double *rpm) const {
    const size_t n = m_cycleStarts.size();

    size_t first = 0;
    while (first < n && m_cycleStarts[first] < start) ++first;

    if (first + 1 >= n) return false;

    // One cycle is two revolutions of the crankshaft
    const double duration = (m_cycleStarts[n - 1] - m_cycleStarts[first]) / SampleRate;
    if (duration <= 0) return false;

    *rpm = (n - 1 - first) * 2 * 60 / duration;

    return true;
}

bool AudioExporter::recordLoopRegion(size_t minStart, Clip *loop, LoopBuilder::Region *region) {
    const double targetLength = m_settings.loopLength * SampleRate;
    const double timeout = recordedTime() + 3 * m_settings.loopLength + 5.0;

    while (
        !LoopBuilder::selectRegion(m_cycleStarts, (double)minStart, targetLength, region)
        || region->end > m_recording.size())
    {
        if (recordedTime() > timeout) return false;

        simulateBlock();
    }

    const size_t crossfade = (size_t)std::llround(m_settings.crossfadeLength * SampleRate);
    LoopBuilder::Loop built =
        LoopBuilder::build(m_recording, region->start, region->end, crossfade);

    const double duration = (double)(region->end - region->start) / SampleRate;

    *loop = Clip();
    loop->samples = std::move(built.samples);
    loop->looped = true;
    loop->rpm = region->cycles * 2 * 60 / duration;
    loop->cycles = region->cycles;
    loop->crossfadeLength = built.crossfadeLength;
    loop->seamCorrelation = built.correlation;

    return true;
}
