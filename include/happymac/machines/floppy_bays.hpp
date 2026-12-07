// floppy_bays.hpp - the floppy drives an owner could fit
// references: Guide to the Macintosh Family Hardware 2e table 2-1, ch. 2, 9; the machines' developer notes

#pragma once

#include <string>
#include <vector>

#include "happymac/devices/floppy/floppy_drive.hpp"
#include "happymac/machines/machine_profile.hpp"

namespace happymac {

// the kinds of floppy drive an owner could fit
enum class FloppyKind {
    None,        ///< nothing in the bay, nothing on the port
    Drive400K,   ///< the single-sided 400 KB drive
    Drive800K,   ///< the double-sided 800 KB drive
    SuperDrive,  ///< the Apple FDHD SuperDrive (1.44 MB; reads 400K and 800K)
};

// a position beyond the machine's first (GMFH table 2-1)
// the hd20 is not a floppy drive and is not offered
struct FloppyBay {
    const char* name;            ///< as the interface names it
    bool takes400K;
    bool takes800K;
    bool takesSuperDrive;
    FloppyKind asShipped = FloppyKind::None;

    bool takes(FloppyKind k) const {
        return k == FloppyKind::None || (k == FloppyKind::Drive400K && takes400K) ||
               (k == FloppyKind::Drive800K && takes800K) ||
               (k == FloppyKind::SuperDrive && takesSuperDrive);
    }
};

// a machine's extra positions, in extraFloppyDrive order
inline const std::vector<FloppyBay>& floppyBaysFor(MachineKind kind) {
    // 128k/512k: 400K; 512ke and plus: 400K or 800K (table 2-1)
    static const std::vector<FloppyBay> k400External = {
        {"External drive", true, false, false}};
    static const std::vector<FloppyBay> kPlusExternal = {
        {"External drive", true, true, false}};
    // se: one or two 800K inside, 400K or 800K outside
    static const std::vector<FloppyBay> kSe = {
        {"Upper internal drive", false, true, false},
        {"External drive", true, true, false}};
    // se fdhd: one or two fdhd inside; no 400K
    static const std::vector<FloppyBay> kSeFdhd = {
        {"Upper internal drive", false, false, true},
        {"External drive", false, true, true}};
    // classic, se/30, iicx, iici, iisi, classic ii: 800K or fdhd outside
    static const std::vector<FloppyBay> kExternal800OrFdhd = {
        {"External drive", false, true, true}};
    // the ii: one or two 800K, no external port
    static const std::vector<FloppyBay> kMacII = {
        {"Second internal drive", false, true, false}};
    // the fdhd kit leaves the 800K in the second bay (Service Procedures 5.15)
    static const std::vector<FloppyBay> kMacIIFdhd = {
        {"Second internal drive", false, true, false, FloppyKind::Drive800K}};
    // the iix: a second fdhd or an 800K (GMFH ch. 1)
    static const std::vector<FloppyBay> kIIx = {
        {"Second internal drive", false, true, true}};
    // the iifx: one or two fdhd, no external drive
    static const std::vector<FloppyBay> kIIfx = {
        {"Upper internal drive", false, false, true}};
    // the portable: one or two fdhd, and the port
    static const std::vector<FloppyBay> kPortable = {
        {"Upper internal drive", false, false, true},
        {"External drive", false, true, true}};
    // the lc's second internal superdrive (LC II DN)
    static const std::vector<FloppyBay> kLc = {
        {"Second internal drive", false, false, true}};
    // no second drive on these machines
    static const std::vector<FloppyBay> kNone;

    switch (kind) {
        case MachineKind::Macintosh128K:
        case MachineKind::Macintosh512K: return k400External;
        case MachineKind::Macintosh512Ke:
        case MachineKind::MacintoshPlus: return kPlusExternal;
        case MachineKind::MacintoshSE: return kSe;
        case MachineKind::MacintoshSeFdhd: return kSeFdhd;
        case MachineKind::MacintoshClassic:
        case MachineKind::MacintoshSE30:
        case MachineKind::MacintoshIIcx:
        case MachineKind::MacintoshIIci:
        case MachineKind::MacintoshIIsi:
        case MachineKind::MacintoshClassicII: return kExternal800OrFdhd;
        case MachineKind::MacintoshII: return kMacII;
        case MachineKind::MacintoshIIFdhd: return kMacIIFdhd;
        case MachineKind::MacintoshIIx: return kIIx;
        case MachineKind::MacintoshIIfx: return kIIfx;
        case MachineKind::MacintoshPortable: return kPortable;
        case MachineKind::MacintoshLC: return kLc;
        default: return kNone;
    }
}

// fit kind; only a 400K follows the speed signal (GMFH ch. 2)
inline void fitFloppyDrive(FloppyDrive& drive, FloppyKind kind) {
    drive.setConnected(kind != FloppyKind::None);
    if (kind == FloppyKind::None) return;
    drive.setDoubleSided(kind != FloppyKind::Drive400K);
    drive.setSuperDrive(kind == FloppyKind::SuperDrive);
    drive.setSelfRegulating(kind != FloppyKind::Drive400K);
}

// the names the settings and the runner use
inline const char* floppyKindName(FloppyKind k) {
    switch (k) {
        case FloppyKind::Drive400K: return "400k";
        case FloppyKind::Drive800K: return "800k";
        case FloppyKind::SuperDrive: return "superdrive";
        default: return "none";
    }
}
inline FloppyKind floppyKindFromName(const std::string& s) {
    if (s == "400k") return FloppyKind::Drive400K;
    if (s == "800k") return FloppyKind::Drive800K;
    if (s == "superdrive") return FloppyKind::SuperDrive;
    return FloppyKind::None;
}

}  // namespace happymac
