#ifndef ATG_ENGINE_SIM_WAV_FILE_H
#define ATG_ENGINE_SIM_WAV_FILE_H

#include <cstdint>
#include <string>
#include <vector>

// Minimal reader/writer for 16-bit PCM WAV files.
class WavFile {
public:
    // Reads the first channel of a 16-bit PCM file.
    static bool read(const std::string &filename, std::vector<int16_t> *samples);

    // Writes a mono 16-bit PCM file.
    static bool write(
        const std::string &filename,
        const std::vector<int16_t> &samples,
        int sampleRate);
};

#endif /* ATG_ENGINE_SIM_WAV_FILE_H */
