// version.hpp - the build number
// references: none

#pragma once

namespace happymac {

// a.b.ct: major, minor (machines built), revision, a/b/rc/none
// written only here
// the public release's own number
inline constexpr const char* kVersion = "0.0.93rc-ppcfork";

// "HappyMac 0.43.0a"
const char* versionString();

}  // namespace happymac
