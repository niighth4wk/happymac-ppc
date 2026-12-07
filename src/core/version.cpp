// version.cpp - the version string
// references: none

#include "happymac/core/version.hpp"

#include <string>

namespace happymac {

const char* versionString() {
    static const std::string s = std::string("HappyMac ") + kVersion;
    return s.c_str();
}

}  // namespace happymac
