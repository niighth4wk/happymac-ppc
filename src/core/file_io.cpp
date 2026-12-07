// file_io.cpp - opening files by utf-8 path
// references: none

#include "happymac/core/file_io.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace happymac {

#ifdef _WIN32
namespace {

// the path as utf-16, or empty if not valid utf-8
std::wstring wide(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.data(), int(s.size()),
                                      nullptr, 0);
    if (n <= 0) return {};
    std::wstring w(size_t(n), L'\0');
    MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.data(), int(s.size()), w.data(), n);
    return w;
}

}  // namespace

std::FILE* openFile(const std::string& path, const char* mode) {
    const std::wstring w = wide(path);
    if (w.empty()) return std::fopen(path.c_str(), mode);
    const std::wstring m = wide(mode);
    return _wfopen(w.c_str(), m.c_str());
}

std::filesystem::path filePath(const std::string& path) {
    const std::wstring w = wide(path);
    if (w.empty()) return std::filesystem::path(path);
    return std::filesystem::path(w);
}
#else
std::FILE* openFile(const std::string& path, const char* mode) { return std::fopen(path.c_str(), mode); }

std::filesystem::path filePath(const std::string& path) { return std::filesystem::path(path); }
#endif

}  // namespace happymac
