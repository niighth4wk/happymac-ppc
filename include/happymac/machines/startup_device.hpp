// startup_device.hpp - the default startup device in parameter ram
// references: Inside Macintosh V, The Start Manager; Inside Macintosh: Operating System Utilities ch. 9; Inside Macintosh: Devices ch. 1, 4

#pragma once

#include <array>
#include <cstdint>

#include "happymac/machines/machine_profile.hpp"

namespace happymac {

// the default startup device: xpram $78-$7B (IM V-353)
// the scsi form: two reserved bytes and the driver's refnum, ~(32 + id)
// the reserved bytes as system 7.5.3's control panel leaves them
struct StartupDevice {
    static constexpr unsigned kExtendedPramOffset = 0x78;
    static constexpr unsigned kBytes = 4;
    static constexpr unsigned kFirstScsiUnit = 32;
    static constexpr unsigned kScsiIds = 7;  // 0-6; 7 is the macintosh

    // the record naming the device at scsi id (0-6)
    static constexpr std::array<uint8_t, kBytes> scsi(unsigned id) {
        const uint16_t refNum = uint16_t(~(kFirstScsiUnit + id));
        return {0xFF, 0xFF, uint8_t(refNum >> 8), uint8_t(refNum)};
    }
    // the record naming none: the first found starts the machine
    static constexpr std::array<uint8_t, kBytes> firstFound() { return {0, 0, 0, 0}; }

    // every rom with scsi reads $78, except the plus's
    static constexpr bool romReadsIt(const MachineProfile& profile) {
        return profile.hasScsi && profile.kind != MachineKind::MacintoshPlus;
    }
};

}  // namespace happymac
