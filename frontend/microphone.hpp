// microphone.hpp - the host microphone in the sound input jack
// references: none (host-side)

#pragma once

#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>
#endif

#include "happymac/core/log.hpp"

namespace happymac {

// the host's microphone: unsigned 8-bit mono at the converter's rate
// nothing is plugged in until the user says so
class Microphone {
public:
    // about 16 ms a buffer at 22.255 kHz
    static constexpr unsigned kSamplesPerBuffer = 370;
    static constexpr unsigned kBuffers = 8;
    // samples past this are dropped, not delayed
    static constexpr size_t kMaxQueued = kSamplesPerBuffer * kBuffers;
    static constexpr uint8_t kSilence = 0x80;

    ~Microphone() { close(); }

    bool open(unsigned sampleRate) {
        close();
#ifdef _WIN32
        WAVEFORMATEX format{};
        format.wFormatTag = WAVE_FORMAT_PCM;
        format.nChannels = 1;
        format.nSamplesPerSec = sampleRate;
        format.wBitsPerSample = 8;
        format.nBlockAlign = 1;
        format.nAvgBytesPerSec = sampleRate;
        if (waveInGetNumDevs() == 0) {
            lastError_ = "This computer has no audio input device.";
            Log::info("sound", "No audio input device; the sound input jack "
                               "stays empty");
            return false;
        }
        const MMRESULT result = waveInOpen(&device_, WAVE_MAPPER, &format, 0, 0, CALLBACK_NULL);
        if (result != MMSYSERR_NOERROR) {
            device_ = nullptr;
            // windows' own words for why
            char text[MAXERRORLENGTH] = {};
            waveInGetErrorTextA(result, text, sizeof text);
            lastError_ = std::string("The system could not open the microphone (") + text + ").";
            Log::info("sound", "The microphone could not be opened: " + std::string(text));
            return false;
        }
        storage_.assign(kBuffers, std::vector<uint8_t>(kSamplesPerBuffer, kSilence));
        headers_.assign(kBuffers, WAVEHDR{});
        for (unsigned i = 0; i < kBuffers; ++i) {
            headers_[i].lpData = reinterpret_cast<LPSTR>(storage_[i].data());
            headers_[i].dwBufferLength = kSamplesPerBuffer;
            waveInPrepareHeader(device_, &headers_[i], sizeof(WAVEHDR));
            waveInAddBuffer(device_, &headers_[i], sizeof(WAVEHDR));
        }
        waveInStart(device_);
        char detail[96];
        std::snprintf(detail, sizeof detail,
                      "Microphone open at %u Hz, 8-bit mono", sampleRate);
        Log::info("sound", detail);
        return true;
#else
        (void)sampleRate;
        lastError_ = "Sound input is not supported on this platform yet.";
        Log::info("sound", "No audio input on this platform");
        return false;
#endif
    }

    // why the last open failed
    const std::string& lastError() const { return lastError_; }

    void close() {
#ifdef _WIN32
        if (!device_) return;
        waveInStop(device_);
        waveInReset(device_);
        for (WAVEHDR& header : headers_)
            waveInUnprepareHeader(device_, &header, sizeof(WAVEHDR));
        waveInClose(device_);
        device_ = nullptr;
        headers_.clear();
        storage_.clear();
        Log::info("sound", "Microphone closed");
#endif
        pending_.clear();
    }

    bool isOpen() const {
#ifdef _WIN32
        return device_ != nullptr;
#else
        return false;
#endif
    }

    // collect what the host recorded; once per slice
    void poll() {
#ifdef _WIN32
        if (!device_) return;
        for (WAVEHDR& header : headers_) {
            if (!(header.dwFlags & WHDR_DONE)) continue;
            const auto* data = reinterpret_cast<const uint8_t*>(header.lpData);
            for (DWORD i = 0; i < header.dwBytesRecorded; ++i) pending_.push_back(data[i]);
            while (pending_.size() > kMaxQueued) pending_.pop_front();
            header.dwFlags &= ~WHDR_DONE;
            header.dwBytesRecorded = 0;
            waveInAddBuffer(device_, &header, sizeof(WAVEHDR));
        }
#endif
    }

    // one sample; mid-range when the host has none
    uint8_t sample() {
        if (pending_.empty()) return kSilence;
        const uint8_t v = pending_.front();
        pending_.pop_front();
        return v;
    }

private:
    std::deque<uint8_t> pending_;
    std::string lastError_;
#ifdef _WIN32
    HWAVEIN device_ = nullptr;
    std::vector<WAVEHDR> headers_;
    std::vector<std::vector<uint8_t>> storage_;
#endif
};

}  // namespace happymac
