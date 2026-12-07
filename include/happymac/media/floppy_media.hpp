// floppy_media.hpp - floppy media and which drive takes which
// references: Guide to the Macintosh Family Hardware table 2-1; Macintosh Technical Note #272

#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "happymac/machines/floppy_bays.hpp"
#include "happymac/machines/machine_profile.hpp"

namespace happymac {

// blank floppy kinds; a medium is not a drive
enum class FloppyMedium {
    Gcr400K,     ///< 3.5-inch, single-sided, Macintosh six-and-two GCR
    Gcr800K,     ///< 3.5-inch, double-sided, GCR
    Mfm720K,     ///< 3.5-inch, double-sided, MFM, double density
    Mfm1440K,    ///< 3.5-inch, double-sided, MFM, high density
    Twiggy,  // 5.25-inch FileWare disk, 1,702 sectors
};

// the medium's name in the interface
inline const char* floppyMediumName(FloppyMedium m) {
    switch (m) {
        case FloppyMedium::Gcr400K: return "400K (single-sided)";
        case FloppyMedium::Gcr800K: return "800K (double-sided)";
        case FloppyMedium::Mfm720K: return "720K (MFM, double-sided)";
        case FloppyMedium::Mfm1440K: return "1.44 MB (MFM, high density)";
        case FloppyMedium::Twiggy: return "Twiggy (871,424 bytes)";
    }
    return "";
}

// raw image size; also how loaders tell media apart
size_t floppyMediumBytes(FloppyMedium m);

// what a drive takes, best first (MTN #272)
inline std::vector<FloppyMedium> floppyMediaFor(FloppyKind drive) {
    switch (drive) {
        case FloppyKind::Drive400K: return {FloppyMedium::Gcr400K};
        case FloppyKind::Drive800K: return {FloppyMedium::Gcr800K, FloppyMedium::Gcr400K};
        case FloppyKind::SuperDrive:
            return {FloppyMedium::Mfm1440K, FloppyMedium::Gcr800K,
                    FloppyMedium::Mfm720K, FloppyMedium::Gcr400K};
        case FloppyKind::None: break;
    }
    return {};
}

// the first floppy drive: 400K, 800K or a superdrive (GMFH table 2-1)
inline FloppyKind firstFloppyKindFor(const MachineProfile& p) {
    if (p.twiggyDrive) return FloppyKind::None;
    const bool iwm = p.kind == MachineKind::Macintosh128K ||
                     p.kind == MachineKind::Macintosh512K ||
                     p.kind == MachineKind::Macintosh512Ke ||
                     p.kind == MachineKind::MacintoshPlus ||
                     p.kind == MachineKind::MacintoshSE ||
                     p.kind == MachineKind::MacintoshII;
    if (!iwm) return FloppyKind::SuperDrive;
    return p.doubleSidedFloppy ? FloppyKind::Drive800K : FloppyKind::Drive400K;
}

// the disks a machine's first drive takes
inline std::vector<FloppyMedium> floppyMediaForProfile(const MachineProfile& p) {
    if (p.twiggyDrive) return {FloppyMedium::Twiggy};
    return floppyMediaFor(firstFloppyKindFor(p));
}

// a blank disk: a raw image of zeros; never replaces a file
// zero sectors carry no volume, so the finder offers to initialise
bool createBlankFloppy(const std::string& path, FloppyMedium medium,
                       std::string* why = nullptr);

// whether a disk copy 4.2 image of this medium is known
bool floppyMediumHasDiskCopy(FloppyMedium m);
// a disk copy 4.2 image of zeros, tags too for gcr; never replaces a file
bool createDiskCopyFloppy(const std::string& path, FloppyMedium medium,
                          const std::string& name, std::string* why = nullptr);

// whether a moof can hold this medium unformatted
bool floppyMediumUnformattable(FloppyMedium m);
// a moof whose every track was never written; never replaces a file
bool createUnformattedFloppy(const std::string& path, FloppyMedium medium,
                             std::string* why = nullptr);

}  // namespace happymac
