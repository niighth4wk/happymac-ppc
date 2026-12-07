// machine_config.hpp - a machine's folder and its machine.ini
// references: Inside Macintosh Vol II (the clock chip's valid byte); Inside Macintosh V, The Start Manager

#pragma once

// a machine is a folder: machine.ini beside its parameter ram
// the profile says what the model has; this file the user's choices

#include <QDir>
#include <QFileInfo>
#include <QMap>
#include <QRandomGenerator>
#include <QSettings>
#include <QString>
#include <QStringList>

#include <algorithm>
#include <array>
#include <vector>

#include "happymac/devices/scsi/scsi_cdrom.hpp"
#include "happymac/machines/floppy_bays.hpp"
#include "happymac/machines/machine_profile.hpp"

#include "frontend_common.hpp"

namespace {

// the model list: grouped by family, each with its release year
// a model with no listing or an empty year fails the build
struct ModelListing {
    MachineKind kind;
    const char* category;
    const char* year;
    // false keeps a built model that does not boot out of the list
    bool offered = true;
};

inline constexpr ModelListing kModelListings[] = {
    {MachineKind::PowerMacintosh6100, "Power Macintosh family", "1994"},
};

// the cuda firmware a model's settings name, or null
// 341S0417 (cuda 2.35) on the color classic; 341S0788 (2.37) elsewhere
inline const char* cudaFirmware(MachineKind kind) {
    switch (kind) {
    case MachineKind::MacintoshColorClassic:
        return "341S0417, Cuda 2.35";
    case MachineKind::MacintoshLC475:
    case MachineKind::MacintoshQuadra605:
    case MachineKind::MacintoshLC575:
    case MachineKind::MacintoshLC630:
    case MachineKind::MacintoshQuadra630:
    case MachineKind::MacintoshLC580:
    case MachineKind::MacintoshQuadra840AV:
    case MachineKind::MacintoshCentris660AV:
    case MachineKind::MacintoshLC550:
    case MachineKind::MacintoshLC520:
    case MachineKind::MacintoshColorClassicII:
    case MachineKind::MacintoshTV:
    case MachineKind::PowerMacintosh6100:
        return "341S0788, Cuda 2.37";
    default:
        return nullptr;
    }
}

constexpr bool everyModelHasAYear() {
    for (const happymac::MachineProfile& p : happymac::kMachineProfiles) {
        bool listed = false;
        for (const ModelListing& m : kModelListings)
            if (m.kind == p.kind) listed = m.year != nullptr && m.year[0] != '\0';
        if (!listed) return false;
    }
    return true;
}
static_assert(everyModelHasAYear(),
              "ERROR! MachineProfile must require a kModelListings entry containing a release year.");

// "(1987) Macintosh II"; experimental models under their own heading
inline QString modelLabel(const MachineProfile& p) {
    QString label = QString::fromLatin1(p.name);
    for (const ModelListing& m : kModelListings)
        if (m.kind == p.kind && m.year[0] != '\0')
            label = QString("(%1) %2").arg(QString::fromLatin1(m.year), label);
    return label;
}

// the model's category in the listings, or empty
inline QString modelCategory(MachineKind kind) {
    for (const ModelListing& m : kModelListings)
        if (m.kind == kind) return QString::fromLatin1(m.category);
    return QString();
}

// every category once, in listing order
inline QStringList modelCategories() {
    QStringList out;
    for (const ModelListing& m : kModelListings)
        if (!out.contains(QString::fromLatin1(m.category)))
            out << QString::fromLatin1(m.category);
    return out;
}

inline QString ramLabel(size_t bytes) {
    if (bytes >= 1024u * 1024u && bytes % (1024u * 1024u) == 0)
        return QString("%1 MB").arg(bytes / (1024u * 1024u));
    if (bytes >= 1024u * 1024u)
        return QString("%1 MB").arg(double(bytes) / (1024.0 * 1024.0), 0, 'f', 1);
    return QString("%1 KB").arg(bytes / 1024u);
}

struct MachineConfig {
    // scsi ids a disk can take; 7 is the macintosh
    static constexpr int kScsiIds = 7;
    // the memory override's largest: 64 GB
    static constexpr unsigned long long kOverrideMaxMegabytes = 64ull * 1024;
    static constexpr const char* kFileName = "machine.ini";
    static constexpr const char* kLockName = "machine.lock";
    // the manager asks a running machine to open its settings with this file
    static constexpr const char* kSettingsRequestName = "settings.request";
    static constexpr const char* kParameterRamName = "parameter-ram.bin";

    QString folder;  // absolute path of the machine's folder
    QString name;

    // --- machine ---
    static constexpr const char* kDefaultModel = "pm6100";
    QString model = QString::fromLatin1(kDefaultModel);
    QString rom;  // the machine's rom image; required to start
    QString declarationRom;  // the video card's rom, where video is not on the board
    // nubus slot -> the declaration rom of the video card there
    QMap<unsigned, QString> slotCards;
    // the pds card's declaration rom, or empty; and its station address
    // 00:05:02 and three random bytes, made once (the user); also the board's
    QString pdsCard;
    // the colour panel's declaration rom (165c, 180c); required
    QString panelRom;
    // the duo dock's rom, or empty; its vram simm and 68882
    QString dock;
    bool dockVramSimm = false;
    bool dockFpu = false;
    QString ethernetAddress;
    // the ethernet cable: 1 to kLoopbackCables, or 0 for none
    unsigned ethernetCable = 1;
    unsigned long long ramBytes = 0;  // 0: the model's default
    bool fpuCard = false;  // an MC68882 card, where offered
    bool parity = false;   // the parity chip and 9-bit simms, where offered
    bool pagedMmu = false; // an MC68851 in the ii's amu socket
    bool lc040 = false;  // an MC68LC040, where offered
    bool ethernetFitted = true;  // the board's ethernet, where optional
    bool videoCard = false;  // the optional external video card
    bool commSlotEthernet = false;  // an ethernet card in the comm slot
    unsigned long long videoRamBytes = 0;  // vram fitted in simms; 0: soldered only
    QString monitor;  // a profile monitor's name; empty: the first
    int brightness = 255;  // a backlit panel's slider, 0-255
    bool powerAdapter = false;  // a powerbook's charger plugged in
    // the scsi cable: 1 to kCables, or 0; and the hdi-30 disk adapter
    unsigned scsiCable = 0;
    bool scsiDiskAdapter = false;

    // --- floppy drives ---
    QString floppy;             // image in the internal drive
    // write protected by default, the user's choice; old files read as off
    bool floppyReadOnly = true;

    // --- the extra floppy positions: drive kind, disk and tab ---
    static constexpr int kFloppyBays = 2;
    std::array<QString, kFloppyBays> floppyBayKind;
    std::array<QString, kFloppyBays> floppyBayDisk;
    std::array<bool, kFloppyBays> floppyBayReadOnly = [] {
        std::array<bool, kFloppyBays> on;
        on.fill(true);  // protected by default, as the internal drive
        return on;
    }();

    // --- hard disks ---
    std::array<QString, kScsiIds> hardDisks;
    // true: the disk is on the external bus; one id space
    std::array<bool, kScsiIds> hardDiskExternal{};
    // the internal ide drive's image (powerbook 150)
    QString ideDisk;
    // read-only: the file is never written back; the drive is not told
    std::array<bool, kScsiIds> hardDiskReadOnly{};
    // scsi disks ready at power-on, skipping the spin-up
    bool instantDisks = false;
    bool ideReadOnly = false;
    // cd-rom drives: external at an id, or the bay's internal one
    struct CdRomDrive {
        int id = 3;
        bool internal = false;
        QString disc;  // the disc in the drive; empty: none
        // what the drive answers INQUIRY with: vendor and product
        QString vendor = QString::fromLatin1(ScsiCdRom::kDefaultCdVendor);
        QString product = QString::fromLatin1(ScsiCdRom::kDefaultCdProduct);
        // the same drive, the disc aside
        bool sameDrive(const CdRomDrive& o) const {
            return id == o.id && internal == o.internal && vendor == o.vendor && product == o.product;
        }
        bool operator==(const CdRomDrive&) const = default;
    };
    std::vector<CdRomDrive> cdromDrives;
    // whether a drive is in the bay
    bool inBay(const CdRomDrive& d) const { return d.internal && profile().hasCdRom; }
    bool sameCdRomDrives(const MachineConfig& o) const {
        if (cdromDrives.size() != o.cdromDrives.size()) return false;
        for (size_t i = 0; i < cdromDrives.size(); ++i)
            if (!cdromDrives[i].sameDrive(o.cdromDrives[i])) return false;
        return true;
    }
    // the startup disk: unset, first found, or a scsi id
    static constexpr int kStartupAsTheMacChose = -2;
    static constexpr int kStartupFirstFound = -1;
    int startupDevice = kStartupAsTheMacChose;

    // --- extra ---
    unsigned long long stopAfterInstructions = 0;   // 0: never
    // faster than real time; see MainWindow::turboChanged
    bool turbo = false;
    QString parameterRamFile;  // empty: the machine's folder
    bool debugLogging = false;
    bool consoleOnStart = false;
    bool closeOnShutDown = true;  // where the machine switches itself off
    bool modemPortDebugger = true;  // the console's debugger host on the modem port
    // the window: its scale (1x to 5x in half steps) and filter
    double viewScale = 1.0;
    bool viewSmooth = true;  // linear unless chosen otherwise
    QString screenshotFolder;  // the last screenshot's folder; empty: none yet

    // --- experimental ---
    bool memoryOverride = false;
    unsigned long long overrideMegabytes = 0;
    bool displayCard = false;
    unsigned displayCardWidth = 1024;
    unsigned displayCardHeight = 768;
    // 0: the highest free slot
    unsigned displayCardSlot = 0;
    // false: the card is the machine's only screen
    bool displayCardExternal = false;
    bool fasterProcessor = false;
    // the faster processor's multiplier
    unsigned processorMultiplier = 2;
    static constexpr unsigned kMinProcessorMultiplier = 2;
    static constexpr unsigned kMaxProcessorMultiplier = 16;
    unsigned effectiveProcessorMultiplier() const {
        return fasterProcessor ? processorMultiplier : 1;
    }

    QString iniPath() const { return folder + "/" + kFileName; }

    // the screenshot folder: the last one, or screenshots/ in the folder
    QString screenshotStart() const {
        if (!screenshotFolder.isEmpty() && QDir(screenshotFolder).exists()) return screenshotFolder;
        const QString made = folder + "/screenshots";
        QDir().mkpath(made);
        return made;
    }
    // remember the screenshot folder, writing only that key
    void rememberScreenshotFolder(const QString& dir) {
        screenshotFolder = dir;
        QSettings s(iniPath(), QSettings::IniFormat);
        s.setValue("Extra/screenshotFolder", dir);
    }
    QString lockPath() const { return folder + "/" + kLockName; }

    // the drive in extra position i, or as the machine shipped
    happymac::FloppyKind bayKind(int i) const {
        const auto& bays = happymac::floppyBaysFor(profile().kind);
        if (i < 0 || size_t(i) >= bays.size()) return happymac::FloppyKind::None;
        if (floppyBayKind[i].isEmpty()) return bays[size_t(i)].asShipped;
        const happymac::FloppyKind k = happymac::floppyKindFromName(floppyBayKind[i].toStdString());
        return bays[size_t(i)].takes(k) ? k : bays[size_t(i)].asShipped;
    }
    std::array<happymac::FloppyKind, kFloppyBays> bayKinds() const {
        std::array<happymac::FloppyKind, kFloppyBays> out{};
        for (int i = 0; i < kFloppyBays; ++i) out[size_t(i)] = bayKind(i);
        return out;
    }

    const MachineProfile& profile() const {
        const MachineProfile* p = happymac::profileForId(model.toStdString());
        return p ? *p : *happymac::profileForId(kDefaultModel);
    }

    // the battery: one parameter ram file per machine (IM II, the valid byte)
    QString parameterRamPath() const {
        return parameterRamFile.isEmpty()
                   ? folder + "/" + kParameterRamName
                   : parameterRamFile;
    }

    // the memory to build: a size the model never had needs the override
    size_t effectiveRam() const {
        const MachineProfile& p = profile();
        if (memoryOverride && overrideMegabytes > 0)
            return static_cast<size_t>(overrideMegabytes * 1024ull * 1024ull);
        if (ramBytes != 0 && p.supportsRamSize(static_cast<size_t>(ramBytes)))
            return static_cast<size_t>(ramBytes);
        return p.defaultRam;
    }


    // the display card's slot, or 0
    unsigned effectiveDisplayCardSlot() const {
        if (!displayCard) return 0;
        const MachineProfile& p = profile();
        const QMap<unsigned, QString> taken = effectiveSlotCards();
        for (unsigned i = 0; i < p.nuBusCardSlotCount; ++i)
            if (p.nuBusCardSlots[i] == displayCardSlot && !taken.contains(displayCardSlot))
                return displayCardSlot;
        for (unsigned i = p.nuBusCardSlotCount; i-- > 0;)
            if (!taken.contains(p.nuBusCardSlots[i])) return p.nuBusCardSlots[i];
        return 0;
    }

    // the display card as the only screen: no slot $9 card, no monitor
    bool displayCardIsScreen() const {
        return effectiveDisplayCardSlot() != 0 && !displayCardExternal;
    }
    // whether the machine's own video is a slot $9 card
    bool videoCardInSlot9() const {
        const MachineProfile& p = profile();
        return !p.videoOnLogicBoard && !p.egretRom && !p.powerManagerRom;
    }

    // no defaults: the owner supplies the rom
    QString romPath() const { return rom; }
    QString declarationRomPath() const { return declarationRom; }

    // the pds card, where the model has the slot
    QString effectivePdsCard() const { return profile().pdsCardOption ? pdsCard : QString(); }
    // the colour panel's rom, where the model has the panel
    QString effectivePanelRom() const { return profile().panelDeclarationRom ? panelRom : QString(); }
    // the duo dock's rom, where the model docks
    QString effectiveDock() const { return profile().dockOption ? dock : QString(); }
    bool effectiveDockVramSimm() const { return !effectiveDock().isEmpty() && dockVramSimm; }
    bool effectiveDockFpu() const { return !effectiveDock().isEmpty() && dockFpu; }
    // the board's ethernet: always where built in, else as set
    bool boardEthernet() const {
        return (profile().builtInEthernet && (!profile().optionalEthernet || ethernetFitted)) ||
               commSlotCard();
    }
    // a comm slot ethernet card counts as the board's
    bool commSlotCard() const { return profile().commSlotEthernet && commSlotEthernet; }
    // an ethernet port on the board or a card
    bool hasEthernet() const { return boardEthernet() || !effectivePdsCard().isEmpty(); }
    // a new station address: 00:05:02 and three random bytes
    // built in: apple's 08:00:07, which the 7.5.2 driver requires
    static QString newEthernetAddress(bool builtIn = false) {
        return newEthernetAddressWith(builtIn ? "08:00:07" : "00:05:02");
    }
    // an ethertalk nb card: 3com's 02:60:8C, as dumped cards carry
    static QString newNuBusCardEthernetAddress() { return newEthernetAddressWith("02:60:8C"); }
    static QString newEthernetAddressWith(const char* prefix) {
        const quint32 r = QRandomGenerator::system()->generate();
        return (QString::fromLatin1(prefix) + ":%1:%2:%3")
            .arg((r >> 16) & 0xFF, 2, 16, QChar('0'))
            .arg((r >> 8) & 0xFF, 2, 16, QChar('0'))
            .arg(r & 0xFF, 2, 16, QChar('0'))
            .toUpper();
    }
    // ethernetAddress as six bytes; false if malformed
    bool ethernetAddressBytes(std::array<uint8_t, 6>& out) const {
        const QStringList parts = ethernetAddress.split(':');
        if (parts.size() != 6) return false;
        for (int i = 0; i < 6; ++i) {
            bool ok = false;
            const uint v = parts[i].toUInt(&ok, 16);
            if (!ok || parts[i].size() != 2 || v > 0xFF) return false;
            out[size_t(i)] = uint8_t(v);
        }
        return true;
    }

    // the ini key of a nubus slot's card
    static QString slotKey(unsigned slot) {
        return QStringLiteral("Slots/card%1").arg(slot, 1, 16).toUpper();
    }
    // the cards to fit: offered slots with a rom chosen
    QMap<unsigned, QString> effectiveSlotCards() const {
        QMap<unsigned, QString> out;
        const MachineProfile& p = profile();
        for (unsigned i = 0; i < p.nuBusCardSlotCount; ++i) {
            const unsigned slot = p.nuBusCardSlots[i];
            if (!slotCards.value(slot).isEmpty()) out[slot] = slotCards.value(slot);
        }
        return out;
    }

    static bool exists(const QString& folder) {
        return QFileInfo::exists(folder + "/" + kFileName);
    }

    bool load(const QString& from, QString* why = nullptr) {
        folder = QDir(from).absolutePath();
        if (!exists(folder)) {
            if (why) *why = QString("%1 has no %2").arg(folder, kFileName);
            return false;
        }
        QSettings s(iniPath(), QSettings::IniFormat);
        name = s.value("Machine/name", QFileInfo(folder).fileName()).toString();
        model = s.value("Machine/model", kDefaultModel).toString();
        model = kDefaultModel;  // the one model this build has
        rom = s.value("Machine/rom").toString();
        declarationRom = s.value("Machine/declarationRom").toString();
        slotCards.clear();
        for (unsigned slot = 0x9; slot <= 0xE; ++slot) {
            const QString rom = s.value(slotKey(slot)).toString();
            if (!rom.isEmpty()) slotCards[slot] = rom;
        }
        pdsCard = s.value("Machine/pdsCard").toString();
        panelRom = s.value("Machine/panelRom").toString();
        dock = s.value("Machine/dock").toString();
        dockVramSimm = s.value("Machine/dockVramSimm", false).toBool();
        dockFpu = s.value("Machine/dockFpu", false).toBool();
        ethernetAddress = s.value("Machine/ethernetAddress").toString();
        ethernetCable = s.value("Machine/ethernetCable", 1).toUInt();
        ramBytes = s.value("Machine/ramBytes", 0).toULongLong();
        fpuCard = s.value("Machine/fpuCard", false).toBool();
        parity = s.value("Machine/parity", false).toBool();
        pagedMmu = s.value("Machine/pmmu", false).toBool();
        lc040 = s.value("Machine/lc040", false).toBool();
        ethernetFitted = s.value("Machine/ethernetFitted", true).toBool();
        videoCard = s.value("Machine/videoCard", false).toBool();
        commSlotEthernet = s.value("Machine/commSlotEthernet", false).toBool();
        videoRamBytes = s.value("Machine/videoRamBytes", 0).toULongLong();
        monitor = s.value("Machine/monitor").toString();
        brightness = s.value("Machine/brightness", 255).toInt();
        powerAdapter = s.value("Machine/powerAdapter", false).toBool();
        scsiCable = s.value("Machine/scsiCable", 0).toUInt();
        scsiDiskAdapter = s.value("Machine/scsiDiskAdapter", false).toBool();
        floppy = s.value("Floppy/internal").toString();
        floppyReadOnly = s.value("Floppy/readOnly", false).toBool();
        for (int i = 0; i < kFloppyBays; ++i) {
            floppyBayKind[i] = s.value(QString("Floppy/bay%1Drive").arg(i + 1)).toString();
            floppyBayDisk[i] = s.value(QString("Floppy/bay%1Disk").arg(i + 1)).toString();
            floppyBayReadOnly[i] = s.value(QString("Floppy/bay%1ReadOnly").arg(i + 1), false).toBool();
        }
        for (int id = 0; id < kScsiIds; ++id)
            hardDisks[id] = s.value(QString("HardDisks/id%1").arg(id)).toString();
        for (int id = 0; id < kScsiIds; ++id)
            hardDiskExternal[id] = s.value(QString("HardDisks/external%1").arg(id), false).toBool();
        ideDisk = s.value("HardDisks/ide").toString();
        for (int id = 0; id < kScsiIds; ++id)
            hardDiskReadOnly[id] = s.value(QString("HardDisks/readOnly%1").arg(id), false).toBool();
        ideReadOnly = s.value("HardDisks/ideReadOnly", false).toBool();
        instantDisks = s.value("HardDisks/instant", false).toBool();
        cdromDrives.clear();
        if (s.contains("CdRom/drives")) {
            const int n = std::clamp(s.value("CdRom/drives", 0).toInt(), 0, kScsiIds);
            for (int i = 1; i <= n; ++i) {
                CdRomDrive d;
                const QString key = QString("CdRom/drive%1").arg(i);
                d.id = s.value(key + "Id", 3).toInt();
                if (d.id < 0 || d.id >= kScsiIds) continue;
                d.internal = s.value(key + "Internal", false).toBool();
                d.disc = s.value(key + "Disc").toString();
                d.vendor = s.value(key + "Vendor", d.vendor).toString().left(8);
                d.product = s.value(key + "Product", d.product).toString().left(16);
                cdromDrives.push_back(d);
            }
        } else if (s.value("CdRom/fitted", false).toBool()) {
            // an old file's one cd drive was the bay's
            CdRomDrive d;
            d.id = s.value("CdRom/id", 3).toInt();
            if (d.id < 0 || d.id >= kScsiIds) d.id = 3;
            d.internal = profile().hasCdRom;
            d.disc = s.value("CdRom/disc").toString();
            d.vendor = s.value("CdRom/vendor", d.vendor).toString().left(8);
            d.product = s.value("CdRom/product", d.product).toString().left(16);
            cdromDrives.push_back(d);
        }
        {
            const QString startup = s.value("HardDisks/startup").toString();
            bool isId = false;
            const int id = startup.toInt(&isId);
            startupDevice = startup == "first" ? kStartupFirstFound
                          : isId && id >= 0 && id < kScsiIds ? id
                          : kStartupAsTheMacChose;
        }
        stopAfterInstructions = s.value("Extra/stopAfterInstructions", 0).toULongLong();
        turbo = s.value("Extra/turbo", false).toBool();
        parameterRamFile = s.value("Extra/parameterRamFile").toString();
        debugLogging = s.value("Extra/debugLogging", false).toBool();
        consoleOnStart = s.value("Extra/consoleOnStart", false).toBool();
        closeOnShutDown = s.value("Extra/closeOnShutDown", true).toBool();
        modemPortDebugger = s.value("Extra/modemPortDebugger", true).toBool();
        // a half step from 1x to 5x; anything else is 1x
        viewScale = s.value("View/scale", 1.0).toDouble();
        if (!(viewScale >= 1.0 && viewScale <= 5.0) || viewScale * 2 != int(viewScale * 2))
            viewScale = 1.0;
        viewSmooth = s.value("View/smooth", true).toBool();
        screenshotFolder = s.value("Extra/screenshotFolder").toString();
        // no experimental features and no cables between machines
        ethernetCable = 0;
        scsiCable = 0;
        return true;
    }

    // only the window's view, as it changes
    void saveView() const {
        if (folder.isEmpty() || !QFileInfo::exists(iniPath())) return;
        QSettings s(iniPath(), QSettings::IniFormat);
        s.setValue("View/scale", viewScale);
        s.setValue("View/smooth", viewSmooth);
        s.sync();
    }

    // only turbo, from the tools menu
    void saveTurbo() const {
        if (folder.isEmpty() || !QFileInfo::exists(iniPath())) return;
        QSettings s(iniPath(), QSettings::IniFormat);
        s.setValue("Extra/turbo", turbo);
        s.sync();
    }

    bool save(QString* why = nullptr) const {
        if (!QDir().mkpath(folder)) {
            if (why) *why = QString("could not create %1").arg(folder);
            return false;
        }
        QSettings s(iniPath(), QSettings::IniFormat);
        s.setValue("Machine/name", name);
        s.setValue("Machine/model", model);
        s.setValue("Machine/rom", rom);
        s.setValue("Machine/declarationRom", declarationRom);
        for (unsigned slot = 0x9; slot <= 0xE; ++slot) {
            if (slotCards.value(slot).isEmpty())
                s.remove(slotKey(slot));
            else
                s.setValue(slotKey(slot), slotCards.value(slot));
        }
        if (pdsCard.isEmpty()) s.remove("Machine/pdsCard");
        else s.setValue("Machine/pdsCard", pdsCard);
        if (panelRom.isEmpty()) s.remove("Machine/panelRom");
        else s.setValue("Machine/panelRom", panelRom);
        if (dock.isEmpty()) s.remove("Machine/dock");
        else s.setValue("Machine/dock", dock);
        s.setValue("Machine/dockVramSimm", dockVramSimm);
        s.setValue("Machine/dockFpu", dockFpu);
        if (ethernetAddress.isEmpty()) s.remove("Machine/ethernetAddress");
        else s.setValue("Machine/ethernetAddress", ethernetAddress);
        s.setValue("Machine/ramBytes", ramBytes);
        s.setValue("Machine/fpuCard", fpuCard);
        s.setValue("Machine/parity", parity);
        s.setValue("Machine/pmmu", pagedMmu);
        s.setValue("Machine/lc040", lc040);
        s.setValue("Machine/ethernetFitted", ethernetFitted);
        s.setValue("Machine/videoCard", videoCard);
        s.setValue("Machine/commSlotEthernet", commSlotEthernet);
        s.setValue("Machine/videoRamBytes", videoRamBytes);
        s.setValue("Machine/monitor", monitor);
        s.setValue("Machine/brightness", brightness);
        s.setValue("Machine/powerAdapter", powerAdapter);
        s.setValue("Machine/scsiDiskAdapter", scsiDiskAdapter);
        s.setValue("Floppy/internal", floppy);
        s.setValue("Floppy/readOnly", floppyReadOnly);
        for (int i = 0; i < kFloppyBays; ++i) {
            s.setValue(QString("Floppy/bay%1Drive").arg(i + 1), floppyBayKind[i]);
            s.setValue(QString("Floppy/bay%1Disk").arg(i + 1), floppyBayDisk[i]);
            s.setValue(QString("Floppy/bay%1ReadOnly").arg(i + 1), floppyBayReadOnly[i]);
        }
        for (int id = 0; id < kScsiIds; ++id)
            s.setValue(QString("HardDisks/id%1").arg(id), hardDisks[id]);
        for (int id = 0; id < kScsiIds; ++id)
            s.setValue(QString("HardDisks/external%1").arg(id), hardDiskExternal[id]);
        if (ideDisk.isEmpty()) s.remove("HardDisks/ide");
        else s.setValue("HardDisks/ide", ideDisk);
        for (int id = 0; id < kScsiIds; ++id) {
            const QString key = QString("HardDisks/readOnly%1").arg(id);
            if (hardDiskReadOnly[id] && !hardDisks[id].isEmpty()) s.setValue(key, true);
            else s.remove(key);
        }
        if (ideReadOnly && !ideDisk.isEmpty()) s.setValue("HardDisks/ideReadOnly", true);
        else s.remove("HardDisks/ideReadOnly");
        if (instantDisks) s.setValue("HardDisks/instant", true);
        else s.remove("HardDisks/instant");
        for (const char* old : {"CdRom/fitted", "CdRom/id", "CdRom/disc", "CdRom/vendor", "CdRom/product"})
            s.remove(old);
        for (int i = 1; i <= kScsiIds; ++i) {
            const QString key = QString("CdRom/drive%1").arg(i);
            for (const char* field : {"Id", "Internal", "Disc", "Vendor", "Product"}) s.remove(key + field);
        }
        s.setValue("CdRom/drives", int(cdromDrives.size()));
        for (size_t i = 0; i < cdromDrives.size(); ++i) {
            const CdRomDrive& d = cdromDrives[i];
            const QString key = QString("CdRom/drive%1").arg(i + 1);
            s.setValue(key + "Id", d.id);
            s.setValue(key + "Internal", d.internal);
            s.setValue(key + "Disc", d.disc);
            s.setValue(key + "Vendor", d.vendor);
            s.setValue(key + "Product", d.product);
        }
        if (startupDevice == kStartupAsTheMacChose) s.remove("HardDisks/startup");
        else s.setValue("HardDisks/startup", startupDevice == kStartupFirstFound
                                                 ? QString("first") : QString::number(startupDevice));
        s.setValue("Extra/stopAfterInstructions", stopAfterInstructions);
        s.setValue("Extra/turbo", turbo);
        s.setValue("Extra/parameterRamFile", parameterRamFile);
        s.setValue("Extra/debugLogging", debugLogging);
        s.setValue("Extra/consoleOnStart", consoleOnStart);
        s.setValue("Extra/closeOnShutDown", closeOnShutDown);
        s.setValue("Extra/modemPortDebugger", modemPortDebugger);
        s.setValue("View/scale", viewScale);
        s.setValue("View/smooth", viewSmooth);
        if (screenshotFolder.isEmpty()) s.remove("Extra/screenshotFolder");
        else s.setValue("Extra/screenshotFolder", screenshotFolder);
        s.sync();
        if (s.status() != QSettings::NoError) {
            if (why) *why = QString("could not write %1").arg(iniPath());
            return false;
        }
        return true;
    }

    // the vram to build with: chosen, else the model's smallest
    size_t effectiveVideoRam() const {
        const MachineProfile& p = profile();
        for (unsigned i = 0; i < p.videoRamSizeCount; ++i)
            if (p.videoRamSizes[i] == videoRamBytes) return size_t(videoRamBytes);
        return p.videoRamSizeCount ? p.videoRamSizes[0] : 0;
    }

    // the monitor: the one named if driven, else the first
    const Monitor* effectiveMonitor() const {
        const MachineProfile& p = profile();
        for (unsigned i = 0; i < p.monitorCount; ++i)
            if (monitor == QString::fromLatin1(p.monitors[i]->name)) return p.monitors[i];
        return p.monitorCount ? p.monitors[0] : nullptr;
    }

    // the scsi hard disks as placed: image and bus per id
    bool sameHardDisks(const MachineConfig& before) const {
        return hardDisks == before.hardDisks && hardDiskExternal == before.hardDiskExternal;
    }

    // countDisks false: a running machine switches its scsi disks on and off instead
    bool needsRestartFrom(const MachineConfig& before, bool countDisks = true) const {
        return model != before.model || rom != before.rom ||
               declarationRom != before.declarationRom ||
               effectiveSlotCards() != before.effectiveSlotCards() ||
               effectivePdsCard() != before.effectivePdsCard() ||
               effectivePanelRom() != before.effectivePanelRom() ||
               effectiveDock() != before.effectiveDock() ||
               effectiveDockVramSimm() != before.effectiveDockVramSimm() ||
               effectiveDockFpu() != before.effectiveDockFpu() ||
               ethernetAddress != before.ethernetAddress ||
               boardEthernet() != before.boardEthernet() ||
               ethernetCable != before.ethernetCable ||
               scsiCable != before.scsiCable ||
               effectiveRam() != before.effectiveRam() ||
               parity != before.parity ||
               pagedMmu != before.pagedMmu ||
               fpuCard != before.fpuCard ||
               lc040 != before.lc040 ||
               videoCard != before.videoCard ||
               (countDisks && !sameHardDisks(before)) ||
               ideDisk != before.ideDisk ||
               !sameCdRomDrives(before) ||
               bayKinds() != before.bayKinds() ||
               effectiveVideoRam() != before.effectiveVideoRam() ||
               effectiveMonitor() != before.effectiveMonitor() ||
               memoryOverride != before.memoryOverride ||
               (memoryOverride && overrideMegabytes != before.overrideMegabytes) ||
               effectiveDisplayCardSlot() != before.effectiveDisplayCardSlot() ||
               displayCardIsScreen() != before.displayCardIsScreen() ||
               (displayCard && (displayCardWidth != before.displayCardWidth ||
                                displayCardHeight != before.displayCardHeight)) ||
               effectiveProcessorMultiplier() != before.effectiveProcessorMultiplier() ||
               parameterRamPath() != before.parameterRamPath();
    }
};

}  // namespace
