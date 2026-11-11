#include "../include/audio_exporter.h"

#include "../include/loop_aligner.h"
#include "../include/units.h"
#include "../include/wav_file.h"

#include "../scripting/include/compiler.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

    // Peak level of the loudest clip relative to full scale (-1 dBFS)
    constexpr double PeakLevel = 0.891;

    // The slowest loop is exported at the idle speed rounded up to a multiple
    // of this [RPM]
    constexpr double IdleRpmStep = 50.0;

    // An idle speed that exceeds a multiple of IdleRpmStep by less than this
    // fraction is not rounded up. An engine that is governed to idle at 600
    // RPM is measured at a fraction of a percent above or below it.
    constexpr double IdleRpmTolerance = 0.005;

    // Seed of the random numbers used by the simulation
    constexpr unsigned int RandomSeed = 1;

    struct Options {
        std::string engine;
        std::string script;
        std::string output = "export";
        std::string scriptLibrary;
        std::vector<double> rpm;
        std::vector<double> throttle = { 1.0, 0.0 };
        AudioExporter::Settings settings;
    };

    struct ExportedClip {
        std::string filename;
        std::string type;
        std::string next;           // Loop that a startup clip runs into
        double targetRpm = 0.0;
        double throttle = 0.0;
        size_t phaseShift = 0;      // [samples]
        AudioExporter::Clip clip;
    };

    void printUsage() {
        std::printf(
            "Usage: engine-sim-export --engine <engine.mr> [options]\n"
            "\n"
            "Renders the sound of an engine to WAV files: a startup sound and one seamless\n"
            "loop for each RPM and throttle position. The slowest loop is exported at the\n"
            "idle speed of the engine rounded up to 50 RPM, the startup sound runs into it.\n"
            "\n"
            "  --engine <file>       engine script that defines main(),\n"
            "                        ex. assets/engines/atg-video-2/01_subaru_ej25_eh.mr\n"
            "  --script <file>       complete script that calls main() itself, ex.\n"
            "                        assets/main.mr (alternative to --engine)\n"
            "  --out <dir>           output directory (default: export)\n"
            "  --rpm <list>          speeds above idle to export, ex. 1000,2000,3000\n"
            "                        (default: every 1000 up to the redline)\n"
            "  --throttle <list>     throttle positions from 0 to 1 to export at each\n"
            "                        speed (default: 1,0)\n"
            "  --loop-seconds <s>    approximate length of each loop (default: 3)\n"
            "  --crossfade <s>       length of the fade that closes each loop (default: 0.1)\n"
            "  --settle <s>          time the engine is given to settle before it is\n"
            "                        recorded (default: 2)\n"
            "  --es-path <dir>       directory that contains engine_sim.mr\n"
            "                        (default: found relative to the script)\n");
    }

    bool parseNumber(const std::string &s, double *value) {
        char *end = nullptr;
        *value = std::strtod(s.c_str(), &end);
        return !s.empty() && end == s.c_str() + s.size() && std::isfinite(*value);
    }

    bool parseList(const std::string &s, std::vector<double> *values) {
        values->clear();

        size_t start = 0;
        while (start <= s.size()) {
            const size_t comma = std::min(s.find(',', start), s.size());

            double value;
            if (!parseNumber(s.substr(start, comma - start), &value)) return false;

            values->push_back(value);
            start = comma + 1;
        }

        return true;
    }

    bool parseOptions(int argc, char **argv, Options *options) {
        for (int i = 1; i < argc; ++i) {
            const std::string name = argv[i];
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", name.c_str());
                return false;
            }

            const std::string value = argv[++i];
            bool valid = true;
            if (name == "--engine") options->engine = value;
            else if (name == "--script") options->script = value;
            else if (name == "--out") options->output = value;
            else if (name == "--es-path") options->scriptLibrary = value;
            else if (name == "--rpm") valid = parseList(value, &options->rpm);
            else if (name == "--throttle") valid = parseList(value, &options->throttle);
            else if (name == "--loop-seconds") valid = parseNumber(value, &options->settings.loopLength);
            else if (name == "--crossfade") valid = parseNumber(value, &options->settings.crossfadeLength);
            else if (name == "--settle") valid = parseNumber(value, &options->settings.settleTime);
            else {
                std::fprintf(stderr, "Unknown option %s\n", name.c_str());
                return false;
            }

            if (!valid) {
                std::fprintf(stderr, "Invalid value for %s: %s\n", name.c_str(), value.c_str());
                return false;
            }
        }

        if (options->engine.empty() == options->script.empty()) {
            std::fprintf(stderr, "Exactly one of --engine and --script is required\n");
            return false;
        }

        for (const double rpm : options->rpm) {
            if (rpm <= 0) {
                std::fprintf(stderr, "RPM values must be positive\n");
                return false;
            }
        }

        for (const double throttle : options->throttle) {
            if (throttle < 0 || throttle > 1) {
                std::fprintf(stderr, "Throttle positions must be between 0 and 1\n");
                return false;
            }
        }

        const AudioExporter::Settings &settings = options->settings;
        if (settings.loopLength <= 0 || settings.crossfadeLength < 0 || settings.settleTime < 0) {
            std::fprintf(stderr, "Durations cannot be negative and loops cannot be empty\n");
            return false;
        }

        return true;
    }

    // Looks for the script library (the es directory) next to the script or
    // in one of the directories above it.
    std::string findScriptLibrary(const fs::path &script) {
        std::error_code error;
        fs::path directory = fs::absolute(script, error).parent_path();

        while (!directory.empty()) {
            const fs::path library = directory / "es";
            if (fs::exists(library / "engine_sim.mr", error)) {
                return library.generic_string();
            }

            if (directory == directory.parent_path()) break;
            directory = directory.parent_path();
        }

        return "";
    }

    bool loadScript(const Options &options, es_script::Compiler::Output *output) {
        const bool wrap = options.script.empty();
        const fs::path source = wrap ? options.engine : options.script;

        std::error_code error;
        if (!fs::exists(source, error)) {
            std::fprintf(stderr, "Script not found: %s\n", source.string().c_str());
            return false;
        }

        fs::path script = source;
        if (wrap) {
            // Engine scripts only define main(), something has to call it
            script = fs::temp_directory_path() / "engine_sim_export_main.mr";

            std::ofstream file(script);
            file << "import \"engine_sim.mr\"\n"
                << "import \"" << fs::absolute(source).generic_string() << "\"\n\n"
                << "main()\n";
            if (!file.good()) {
                std::fprintf(stderr, "Could not write %s\n", script.string().c_str());
                return false;
            }
        }

        const std::string library = options.scriptLibrary.empty()
            ? findScriptLibrary(source)
            : options.scriptLibrary;

        es_script::Compiler compiler;
        compiler.initialize();
        if (!library.empty()) compiler.addSearchPath(library + "/");

        const bool compiled = compiler.compile(script.generic_string());
        if (compiled) *output = compiler.execute();
        compiler.destroy();

        if (wrap) fs::remove(script, error);

        if (!compiled) {
            std::fprintf(stderr, "Script failed to compile, see error_log.log\n");
            if (wrap) {
                std::fprintf(
                    stderr,
                    "--engine expects a script that defines main(). For other scripts, write\n"
                    "a main script like assets/main.mr and pass it with --script.\n");
            }

            return false;
        }

        if (output->engine == nullptr || output->vehicle == nullptr || output->transmission == nullptr) {
            std::fprintf(
                stderr,
                "Script did not create an engine, a vehicle and a transmission.\n"
                "Use --engine for scripts that define main() and --script for ones that call it.\n");
            return false;
        }

        return true;
    }

    // Lines up every loop with the loops that a game will mix it with: the
    // ones closest to it in RPM and in throttle position. The first loop is
    // not moved because the startup sound runs into it.
    void alignLoops(std::vector<ExportedClip> *clips) {
        std::vector<ExportedClip *> loops;
        for (ExportedClip &exported : *clips) {
            if (exported.clip.looped) loops.push_back(&exported);
        }

        std::vector<LoopAligner::Link> links;
        for (size_t i = 0; i < loops.size(); ++i) {
            const ExportedClip &loop = *loops[i];

            // The next loop up in RPM and the next one up in throttle
            size_t nextRpm = loops.size(), nextThrottle = loops.size();
            for (size_t j = 0; j < loops.size(); ++j) {
                const ExportedClip &other = *loops[j];

                if (other.throttle == loop.throttle && other.targetRpm > loop.targetRpm) {
                    if (nextRpm == loops.size() || other.targetRpm < loops[nextRpm]->targetRpm) {
                        nextRpm = j;
                    }
                }

                if (other.targetRpm == loop.targetRpm && other.throttle > loop.throttle) {
                    if (nextThrottle == loops.size() || other.throttle < loops[nextThrottle]->throttle) {
                        nextThrottle = j;
                    }
                }
            }

            if (nextRpm != loops.size()) links.push_back({ i, nextRpm });
            if (nextThrottle != loops.size()) links.push_back({ i, nextThrottle });
        }

        if (links.empty()) return;

        std::vector<std::vector<float>> profiles;
        for (const ExportedClip *loop : loops) {
            profiles.push_back(LoopAligner::cycleProfile(loop->clip.samples, loop->clip.cycles));
        }

        const LoopAligner::Alignment alignment = LoopAligner::align(profiles, links);
        for (size_t i = 0; i < loops.size(); ++i) {
            AudioExporter::Clip &clip = loops[i]->clip;
            loops[i]->phaseShift = LoopAligner::shift(&clip.samples, clip.cycles, alignment.shifts[i]);
        }

        std::printf(
            "Aligned the phase of %zu loops, similarity of neighbouring loops: %.2f -> %.2f\n",
            loops.size(),
            alignment.correlationBefore,
            alignment.correlationAfter);
    }

    ExportedClip createLoop(double rpm, double throttle) {
        char filename[128];
        std::snprintf(
            filename,
            sizeof(filename),
            "rpm_%05d_throttle_%03d.wav",
            (int)std::lround(rpm),
            (int)std::lround(throttle * 100));

        ExportedClip loop;
        loop.filename = filename;
        loop.type = "rpm";
        loop.targetRpm = rpm;
        loop.throttle = throttle;

        return loop;
    }

    void printLoop(const ExportedClip &loop) {
        std::printf(
            "  %s: %.2f s, %d cycles at %.1f RPM\n",
            loop.filename.c_str(),
            (double)loop.clip.samples.size() / AudioExporter::SampleRate,
            loop.clip.cycles,
            loop.clip.rpm);
    }

    std::string jsonString(const std::string &s) {
        std::string result = "\"";
        for (const char c : s) {
            if (c == '"' || c == '\\') result += '\\';
            if ((unsigned char)c >= 0x20) result += c;
        }

        return result + "\"";
    }

    std::string formatNumber(double value, int decimals) {
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
        return buffer;
    }

    bool writeManifest(
        const std::string &filename,
        const std::string &engineName,
        double idleRpm,
        double gain,
        const std::vector<ExportedClip> &clips)
    {
        std::ofstream file(filename);
        file << "{\n"
            << "  \"engine\": " << jsonString(engineName) << ",\n";

        if (idleRpm > 0) {
            file << "  \"idle_rpm\": " << formatNumber(idleRpm, 2) << ",\n";
        }

        file << "  \"sample_rate\": " << AudioExporter::SampleRate << ",\n"
            << "  \"channels\": 1,\n"
            << "  \"bits_per_sample\": 16,\n"
            << "  \"clips\": [\n";

        for (size_t i = 0; i < clips.size(); ++i) {
            const ExportedClip &exported = clips[i];
            const AudioExporter::Clip &clip = exported.clip;

            double peak = 0, power = 0;
            for (const float sample : clip.samples) {
                const double s = gain * sample / INT16_MAX;
                peak = std::max(peak, std::abs(s));
                power += s * s;
            }

            const double rms = clip.samples.empty() ? 0.0 : std::sqrt(power / clip.samples.size());

            file << "    {\n"
                << "      \"file\": " << jsonString(exported.filename) << ",\n"
                << "      \"type\": " << jsonString(exported.type) << ",\n"
                << "      \"loop\": " << (clip.looped ? "true" : "false") << ",\n";

            if (!exported.next.empty()) {
                file << "      \"next\": " << jsonString(exported.next) << ",\n";
            }

            if (clip.looped) {
                file << "      \"target_rpm\": " << formatNumber(exported.targetRpm, 1) << ",\n"
                    << "      \"rpm\": " << formatNumber(clip.rpm, 2) << ",\n"
                    << "      \"throttle\": " << formatNumber(exported.throttle, 3) << ",\n"
                    << "      \"cycles\": " << clip.cycles << ",\n"
                    << "      \"crossfade_samples\": " << clip.crossfadeLength << ",\n"
                    << "      \"seam_correlation\": " << formatNumber(clip.seamCorrelation, 3) << ",\n"
                    << "      \"phase_shift_samples\": " << exported.phaseShift << ",\n";
            }

            file << "      \"samples\": " << clip.samples.size() << ",\n"
                << "      \"duration\": "
                << formatNumber((double)clip.samples.size() / AudioExporter::SampleRate, 4) << ",\n"
                << "      \"peak\": " << formatNumber(peak, 4) << ",\n"
                << "      \"rms\": " << formatNumber(rms, 4) << "\n"
                << "    }" << (i + 1 < clips.size() ? "," : "") << "\n";
        }

        file << "  ]\n}\n";

        return file.good();
    }

} /* namespace */

int main(int argc, char **argv) {
    // Keeps progress and errors in order when both are redirected to a file
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    Options options;
    if (argc < 2 || !parseOptions(argc, argv, &options)) {
        printUsage();
        return 1;
    }

    es_script::Compiler::Output script;
    if (!loadScript(options, &script)) return 1;

    Engine *engine = script.engine;
    const double redline = units::toRpm(engine->getRedline());
    std::printf(
        "Engine: %s (%d cylinders, redline %.0f RPM)\n",
        engine->getName().c_str(),
        engine->getCylinderCount(),
        redline);

    if (options.rpm.empty()) {
        for (double rpm = 1000; rpm <= redline + 0.5; rpm += 1000) {
            options.rpm.push_back(rpm);
        }
    }

    bool complete = true;

    // The idle speed is measured on a copy of the engine. The startup sound
    // ends at the slowest loop, so its speed has to be known before the
    // engine that is recorded is started for the first and only time.
    //
    // Combustion is randomized and some engines only just catch. Both engines
    // are given the same random numbers so that they start the same way.
    double idleRpm = 0;
    {
        es_script::Compiler::Output copy;
        if (!loadScript(options, &copy)) return 1;

        std::srand(RandomSeed);

        AudioExporter idleExporter;
        if (!idleExporter.initialize(copy.engine, copy.vehicle, copy.transmission, options.settings)) {
            std::fprintf(stderr, "Error: %s\n", idleExporter.getError().c_str());
            return 1;
        }

        if (!idleExporter.measureIdle(&idleRpm)) {
            std::fprintf(
                stderr,
                "  startup: skipped and idle speed unknown, %s\n",
                idleExporter.getError().c_str());
            complete = false;
        }
    }

    // The slowest loop takes the place of an idle loop
    double startupRpm = 0;
    if (idleRpm > 0) {
        startupRpm = std::ceil(idleRpm * (1 - IdleRpmTolerance) / IdleRpmStep) * IdleRpmStep;
        std::printf("  idle: %.0f RPM, slowest loop at %.0f RPM\n", idleRpm, startupRpm);

        std::vector<double> rpms = { startupRpm };
        for (const double rpm : options.rpm) {
            if (rpm > startupRpm) rpms.push_back(rpm);
            else if (rpm < startupRpm) std::printf("  %.0f RPM: skipped, below idle\n", rpm);
        }

        options.rpm = rpms;
    }

    std::srand(RandomSeed);

    AudioExporter exporter;
    if (!exporter.initialize(engine, script.vehicle, script.transmission, options.settings)) {
        std::fprintf(stderr, "Error: %s\n", exporter.getError().c_str());
        return 1;
    }

    std::vector<ExportedClip> clips;

    // The startup sound runs into the loop that is closest to an idle: the
    // slowest one with the throttle closed as far as it is exported
    const double startupThrottle = *std::min_element(options.throttle.begin(), options.throttle.end());

    bool startupRecorded = false;
    if (idleRpm > 0) {
        ExportedClip startup, loop = createLoop(startupRpm, startupThrottle);
        startup.filename = "startup.wav";
        startup.type = "startup";
        startup.next = loop.filename;

        startupRecorded = exporter.recordStartup(startupRpm, startupThrottle, &startup.clip, &loop.clip);
        if (startupRecorded) {
            std::printf(
                "  %s: %.2f s, runs into %s\n",
                startup.filename.c_str(),
                (double)startup.clip.samples.size() / AudioExporter::SampleRate,
                loop.filename.c_str());
            printLoop(loop);

            clips.push_back(std::move(startup));
            clips.push_back(std::move(loop));
        }
        else {
            std::fprintf(stderr, "  startup: skipped, %s\n", exporter.getError().c_str());
            complete = false;
        }
    }

    for (const double rpm : options.rpm) {
        for (const double throttle : options.throttle) {
            // Recorded together with the startup sound
            if (startupRecorded && rpm == startupRpm && throttle == startupThrottle) continue;

            ExportedClip loop = createLoop(rpm, throttle);
            if (exporter.recordLoop(rpm, throttle, &loop.clip)) {
                printLoop(loop);
                clips.push_back(std::move(loop));
            }
            else {
                std::fprintf(
                    stderr,
                    "  %s: skipped, %s\n",
                    loop.filename.c_str(),
                    exporter.getError().c_str());
                complete = false;
            }
        }
    }

    if (clips.empty()) {
        std::fprintf(stderr, "Nothing was exported\n");
        return 1;
    }

    alignLoops(&clips);

    // Every clip gets the same gain so that their relative loudness, and the
    // transition from the startup sound into the first loop, is preserved.
    float peak = 0;
    for (const ExportedClip &exported : clips) {
        for (const float sample : exported.clip.samples) {
            peak = std::max(peak, std::abs(sample));
        }
    }

    const double gain = (peak > 0) ? PeakLevel * INT16_MAX / peak : 1.0;

    std::error_code error;
    fs::create_directories(options.output, error);

    for (const ExportedClip &exported : clips) {
        std::vector<int16_t> samples(exported.clip.samples.size());
        for (size_t i = 0; i < samples.size(); ++i) {
            samples[i] = (int16_t)std::lround(gain * exported.clip.samples[i]);
        }

        const std::string path = (fs::path(options.output) / exported.filename).string();
        if (!WavFile::write(path, samples, AudioExporter::SampleRate)) {
            std::fprintf(stderr, "Could not write %s\n", path.c_str());
            return 1;
        }
    }

    const std::string manifest = (fs::path(options.output) / "manifest.json").string();
    if (!writeManifest(manifest, engine->getName(), idleRpm, gain, clips)) {
        std::fprintf(stderr, "Could not write %s\n", manifest.c_str());
        return 1;
    }

    std::printf("Wrote %zu clips and manifest.json to %s\n", clips.size(), options.output.c_str());

    return complete ? 0 : 1;
}
