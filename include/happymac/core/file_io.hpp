// file_io.hpp - opening files by utf-8 path
// references: none

#pragma once

#include <cstdio>
#include <filesystem>
#include <string>

namespace happymac {

// on windows a valid utf-8 path uses the wide api
// other paths are used as they stand
std::FILE* openFile(const std::string& path, const char* mode);

// the same path as a std::filesystem::path
std::filesystem::path filePath(const std::string& path);

}  // namespace happymac
