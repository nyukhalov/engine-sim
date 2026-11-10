#include "../include/wav_file.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>

namespace {

    uint32_t readU32(const unsigned char *p) {
        return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    }

    uint16_t readU16(const unsigned char *p) {
        return (uint16_t)(p[0] | (p[1] << 8));
    }

    void writeU32(std::ostream &stream, uint32_t v) {
        const char bytes[] = { (char)v, (char)(v >> 8), (char)(v >> 16), (char)(v >> 24) };
        stream.write(bytes, 4);
    }

    void writeU16(std::ostream &stream, uint16_t v) {
        const char bytes[] = { (char)v, (char)(v >> 8) };
        stream.write(bytes, 2);
    }

} /* namespace */

bool WavFile::read(const std::string &filename, std::vector<int16_t> *samples) {
    std::ifstream file(filename, std::ios::binary);
    if (!file.is_open()) return false;

    const std::vector<unsigned char> bytes(
        (std::istreambuf_iterator<char>(file)),
        std::istreambuf_iterator<char>());

    if (bytes.size() < 12
        || std::memcmp(bytes.data(), "RIFF", 4) != 0
        || std::memcmp(bytes.data() + 8, "WAVE", 4) != 0)
    {
        return false;
    }

    int channels = 0;
    size_t offset = 12;
    while (offset + 8 <= bytes.size()) {
        const unsigned char *chunk = bytes.data() + offset;
        const size_t size = std::min<size_t>(readU32(chunk + 4), bytes.size() - offset - 8);
        const unsigned char *data = chunk + 8;

        if (std::memcmp(chunk, "fmt ", 4) == 0) {
            if (size < 16) return false;

            const uint16_t format = readU16(data);
            const uint16_t bitsPerSample = readU16(data + 14);
            channels = readU16(data + 2);

            // 1 = PCM, 0xFFFE = extensible (assumed to wrap PCM)
            if ((format != 1 && format != 0xFFFE) || bitsPerSample != 16 || channels < 1) {
                return false;
            }
        }
        else if (std::memcmp(chunk, "data", 4) == 0) {
            if (channels == 0) return false;

            const size_t frames = size / (2 * (size_t)channels);
            samples->resize(frames);
            for (size_t i = 0; i < frames; ++i) {
                (*samples)[i] = (int16_t)readU16(data + i * 2 * channels);
            }

            return true;
        }

        offset += 8 + size + (size & 1);
    }

    return false;
}

bool WavFile::write(
    const std::string &filename,
    const std::vector<int16_t> &samples,
    int sampleRate)
{
    std::ofstream file(filename, std::ios::binary);
    if (!file.is_open()) return false;

    const uint32_t dataSize = (uint32_t)(samples.size() * 2);

    file.write("RIFF", 4);
    writeU32(file, 36 + dataSize);
    file.write("WAVE", 4);

    file.write("fmt ", 4);
    writeU32(file, 16);
    writeU16(file, 1);                          // PCM
    writeU16(file, 1);                          // Mono
    writeU32(file, (uint32_t)sampleRate);
    writeU32(file, (uint32_t)sampleRate * 2);   // Bytes per second
    writeU16(file, 2);                          // Bytes per frame
    writeU16(file, 16);                         // Bits per sample

    file.write("data", 4);
    writeU32(file, dataSize);
    for (const int16_t sample : samples) {
        writeU16(file, (uint16_t)sample);
    }

    return file.good();
}
