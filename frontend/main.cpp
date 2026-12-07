// main.cpp - the qt6 frontend: the machine manager and a machine's window
// references: Inside Macintosh Vol I, III; Guide to the Macintosh Family Hardware 2e ch. 7, 8

#include <algorithm>
#include <limits>
#include "happymac/devices/scsi/scsi_cdrom.hpp"
#include "happymac/devices/sound/cd_bay_audio.hpp"
#include "happymac/devices/serial/nub_host.hpp"
#include <vector>
#include <QActionGroup>
#include <QDialog>
#include <QCheckBox>
#include <QFrame>
#include <QDialogButtonBox>
#include <QIcon>
#include <QLayout>
#include <QScreen>
#include <QWindow>
#include <QVBoxLayout>
#include <QStandardPaths>
#include <QFile>
#include <QDateTime>
#include <QAction>
#include <QApplication>
#include <QCoreApplication>
#include <QDir>
#include <QStatusBar>
#include <QLabel>
#include <QKeyEvent>
#include <QCloseEvent>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QMimeData>
#include <QUrl>
#include <QElapsedTimer>
#include <QCursor>
#include <QFileDialog>
#include <QFileInfo>
#include <QFileSystemWatcher>
#include <QLockFile>
#include <QSignalBlocker>
#include <QImage>
#include <QMainWindow>
#include <QInputDialog>
#include <QMenuBar>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPaintEvent>
#include <QStyleFactory>
#include <QRandomGenerator>
#include <QThread>
#include <QShowEvent>
#include <QTimer>
#include <QWidget>
#include <QPointer>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <memory>
#include <optional>

#include "happymac/devices/system/real_time_clock.hpp"
#include "emulation_thread.hpp"
#include "microphone.hpp"
#include "speaker.hpp"
#include "happymac/core/log.hpp"
#include "happymac/media/disk_image.hpp"
#include "happymac/media/gcr_disk.hpp"
#include "happymac/media/mfm_disk.hpp"
#include "happymac/devices/scsi/scsi_disk.hpp"
#include "happymac/machines/processor_pace.hpp"
#include "happymac/hfs/hfs_disk.hpp"
#include "happymac/machines/machine_host.hpp"
#include "happymac/machines/machine_profile.hpp"
#include "happymac/core/rom_image.hpp"
#include "happymac/machines/startup_device.hpp"
#include "happymac/core/version.hpp"

// written by tools/build_timestamp.cmake on every build
#include "happymac_build_info.h"

using namespace happymac;

#include "frontend_common.hpp"
#include "machine_config.hpp"
#include "console_window.hpp"
#include "settings_dialog.hpp"

namespace {

void mouseLog(const char*, ...) {}

// --- the display: drawn at 1:1, 0 white and 1 black (IM III) ---

// a host key as the plus keyboard reports it: the key-down transition code
// odd codes, (key code * 2) + 1 (GMFH ch. 7); measured on system 6.0.8
struct MacKey {
    int qt;
    uint8_t code;
};

// the us plus keyboard, named by where each key sits
constexpr MacKey kMacKeys[] = {
    // letters
    {Qt::Key_A, 0x01}, {Qt::Key_S, 0x03}, {Qt::Key_D, 0x05},
    {Qt::Key_F, 0x07}, {Qt::Key_H, 0x09}, {Qt::Key_G, 0x0B},
    {Qt::Key_Z, 0x0D}, {Qt::Key_X, 0x0F}, {Qt::Key_C, 0x11},
    {Qt::Key_V, 0x13}, {Qt::Key_B, 0x17}, {Qt::Key_Q, 0x19},
    {Qt::Key_W, 0x1B}, {Qt::Key_E, 0x1D}, {Qt::Key_R, 0x1F},
    {Qt::Key_Y, 0x21}, {Qt::Key_T, 0x23}, {Qt::Key_O, 0x3F},
    {Qt::Key_U, 0x41}, {Qt::Key_I, 0x45}, {Qt::Key_P, 0x47},
    {Qt::Key_L, 0x4B}, {Qt::Key_J, 0x4D}, {Qt::Key_K, 0x51},
    {Qt::Key_N, 0x5B}, {Qt::Key_M, 0x5D},
    // digits in the keyboard's order
    {Qt::Key_1, 0x25}, {Qt::Key_2, 0x27}, {Qt::Key_3, 0x29},
    {Qt::Key_4, 0x2B}, {Qt::Key_6, 0x2D}, {Qt::Key_5, 0x2F},
    {Qt::Key_9, 0x33}, {Qt::Key_7, 0x35}, {Qt::Key_8, 0x39},
    {Qt::Key_0, 0x3B},
    // punctuation
    {Qt::Key_Equal, 0x31}, {Qt::Key_Minus, 0x37},
    {Qt::Key_BracketRight, 0x3D}, {Qt::Key_BracketLeft, 0x43},
    {Qt::Key_Apostrophe, 0x4F}, {Qt::Key_Semicolon, 0x53},
    {Qt::Key_Backslash, 0x55}, {Qt::Key_Comma, 0x57},
    {Qt::Key_Slash, 0x59}, {Qt::Key_Period, 0x5F},
    {Qt::Key_QuoteLeft, 0x65},
    // keys that act rather than type
    {Qt::Key_Return, 0x49}, {Qt::Key_Tab, 0x61}, {Qt::Key_Space, 0x63},
    {Qt::Key_Backspace, 0x67}, {Qt::Key_Enter, 0x69}, {Qt::Key_Escape, 0x6B},
    // modifiers: control and the windows key are command
    {Qt::Key_Control, 0x6F}, {Qt::Key_Meta, 0x6F},
    {Qt::Key_Shift, 0x71}, {Qt::Key_CapsLock, 0x73}, {Qt::Key_Alt, 0x75},
};

// the same keyboard by scan code, the authority; the table above the fallback
// a scan code names the physical key, whatever the modifiers
struct MacScanKey {
    unsigned scan;
    uint8_t code;
};

constexpr MacScanKey kMacScanKeys[] = {
    // letters
    {0x1E, 0x01}, {0x1F, 0x03}, {0x20, 0x05},  // A S D
    {0x21, 0x07}, {0x23, 0x09}, {0x22, 0x0B},  // F H G
    {0x2C, 0x0D}, {0x2D, 0x0F}, {0x2E, 0x11},  // Z X C
    {0x2F, 0x13}, {0x30, 0x17}, {0x10, 0x19},  // V B Q
    {0x11, 0x1B}, {0x12, 0x1D}, {0x13, 0x1F},  // W E R
    {0x15, 0x21}, {0x14, 0x23}, {0x18, 0x3F},  // Y T O
    {0x16, 0x41}, {0x17, 0x45}, {0x19, 0x47},  // U I P
    {0x26, 0x4B}, {0x24, 0x4D}, {0x25, 0x51},  // L J K
    {0x31, 0x5B}, {0x32, 0x5D},  // N M
    // digits
    {0x02, 0x25}, {0x03, 0x27}, {0x04, 0x29},  // 1 2 3
    {0x05, 0x2B}, {0x07, 0x2D}, {0x06, 0x2F},  // 4 6 5
    {0x0A, 0x33}, {0x08, 0x35}, {0x09, 0x39},  // 9 7 8
    {0x0B, 0x3B},  // 0
    // punctuation
    {0x0D, 0x31}, {0x0C, 0x37},  // = -
    {0x1B, 0x3D}, {0x1A, 0x43},  // ] [
    {0x28, 0x4F}, {0x27, 0x53},  // ' ;
    {0x2B, 0x55}, {0x33, 0x57},  // backslash ,
    {0x35, 0x59}, {0x34, 0x5F}, {0x29, 0x65},  // / . `
    // keys that act rather than type
    {0x1C, 0x49}, {0x0F, 0x61}, {0x39, 0x63},  // Return Tab Space
    {0x0E, 0x67}, {0x01, 0x6B},  // Backspace Escape
    // modifiers: both shifts are the one shift; control is command
    {0x1D, 0x6F},  // Control -> Command
    {0x2A, 0x71}, {0x36, 0x71},  // both Shifts
    {0x3A, 0x73}, {0x38, 0x75},  // Caps Lock, Alt -> Option
};

// the caps lock key's transition code
constexpr uint8_t kCapsLockCode = 0x73;

// the host's caps lock state where it can say; else nullopt
std::optional<bool> hostCapsLock() {
#ifdef _WIN32
    return (GetKeyState(VK_CAPITAL) & 1) != 0;
#else
    return std::nullopt;
#endif
}

// the arrow keys: plus keypad codes (GMFH figure 7-6) or adb's $3B-$3E
struct MacArrowKey {
    int qt;
    unsigned scan;
    uint8_t plus;  // plus keyboard: keypad-protocol down code
    uint8_t adb;  // adb keyboard: transition code * 2 + 1
};

constexpr MacArrowKey kMacArrowKeys[] = {
    {Qt::Key_Left, 0x14B, 0x80 | 0x0D, (0x3B << 1) | 1},
    {Qt::Key_Right, 0x14D, 0x80 | 0x05, (0x3C << 1) | 1},
    {Qt::Key_Down, 0x150, 0x80 | 0x11, (0x3D << 1) | 1},
    {Qt::Key_Up, 0x148, 0x80 | 0x1B, (0x3E << 1) | 1},
};

uint8_t macKeyCode(int qtKey, unsigned scanCode, bool adb) {
    for (const MacArrowKey& k : kMacArrowKeys)
        if (k.scan == scanCode || k.qt == qtKey)
            return adb ? k.adb : k.plus;
    for (const MacScanKey& k : kMacScanKeys)
        if (k.scan == scanCode) return k.code;
    for (const MacKey& k : kMacKeys)
        if (k.qt == qtKey) return k.code;
    return 0;
}

class ScreenWidget : public QWidget {
public:
    explicit ScreenWidget(QWidget* parent = nullptr)
        : QWidget(parent),
          image_(static_cast<int>(ClassicVideo::kVisiblePixelsPerLine),
                 static_cast<int>(ClassicVideo::kVisibleLines),
                 QImage::Format_Mono) {
        image_.setColorTable({qRgb(255, 255, 255), qRgb(0, 0, 0)});
        applyScale();
        image_.fill(0);
        // motion with no button held still reaches the machine
        setMouseTracking(true);
        // its moves only queue input: they never wait for the machine
        setProperty(kLockFreeMoves, true);
    }

    // how many host pixels one mac pixel is; the machine is unaffected
    void setScale(double scale) {
        if (scale == scale_) return;
        scale_ = scale;
        applyScale();
        update();
    }
    double scale() const { return scale_; }

    // nearest neighbour keeps square pixels; smoothing for those who prefer it
    void setSmooth(bool smooth) {
        if (smooth == smooth_) return;
        smooth_ = smooth;
        update();
    }
    bool smooth() const { return smooth_; }

    // fill the window, fitted and centred: full screen only
    void setStretchToFit(bool stretch) {
        if (stretch == stretch_) return;
        stretch_ = stretch;
        applyScale();
        update();
    }

    // where the image lands in the widget
    QRect imageRect() const {
        if (!stretch_) return QRect(QPoint(0, 0), image_.size() * scale_);
        const QSize fitted = image_.size().scaled(size(), Qt::KeepAspectRatio);
        return QRect(QPoint((width() - fitted.width()) / 2,
                            (height() - fitted.height()) / 2),
                     fitted);
    }

    // take a frame; the widget adopts its size
    // a frame with no pixels shows the notice, not stale memory
    void refresh(const DisplayFrame& frame) {
        if (!frame.valid()) { clear(); return; }
        blank_ = false;
        // a resolved 32-bit frame: Format_RGB32
        if (frame.bitsPerPixel == 32) {
            if (unsigned(image_.width()) != frame.width ||
                unsigned(image_.height()) != frame.height ||
                image_.format() != QImage::Format_RGB32) {
                image_ = QImage(int(frame.width), int(frame.height),
                                QImage::Format_RGB32);
                applyScale();
                if (sizeChanged_) sizeChanged_();
            }
            for (int y = 0; y < image_.height(); ++y)
                std::memcpy(image_.scanLine(y),
                            frame.pixels + static_cast<size_t>(y) * frame.bytesPerLine,
                            size_t(frame.width) * 4u);
            update();
            return;
        }
        if (frame.bitsPerPixel > 8) { clear(); return; }

        // with a colour table, through it at every depth; without, 1-bit direct
        const bool indexed = frame.palette != nullptr;
        const QImage::Format want =
            indexed ? QImage::Format_Indexed8 : QImage::Format_Mono;
        if (unsigned(image_.width()) != frame.width ||
            unsigned(image_.height()) != frame.height ||
            image_.format() != want) {
            image_ = QImage(int(frame.width), int(frame.height), want);
            if (!indexed)
                image_.setColorTable({qRgb(255, 255, 255), qRgb(0, 0, 0)});
            image_.fill(0);
            applyScale();
            if (sizeChanged_) sizeChanged_();
        }

        if (!indexed) {
            const unsigned copy =
                std::min<unsigned>(frame.bytesPerLine,
                                   unsigned(image_.bytesPerLine()));
            for (int y = 0; y < image_.height(); ++y)
                std::memcpy(image_.scanLine(y),
                            frame.pixels + static_cast<size_t>(y) *
                                               frame.bytesPerLine,
                            copy);
            update();
            return;
        }

        // the clut is read every frame: software changes it at will
        const unsigned entries = 1u << frame.bitsPerPixel;
        QList<QRgb> colours;
        colours.reserve(int(entries));
        for (unsigned i = 0; i < entries; ++i)
            colours.append(qRgb(frame.palette[i * 3u + 0u],
                                frame.palette[i * 3u + 1u],
                                frame.palette[i * 3u + 2u]));
        image_.setColorTable(colours);

        // pixels are packed most significant first at every depth
        const unsigned depth = frame.bitsPerPixel;
        const unsigned perByte = 8u / depth;
        const unsigned mask = entries - 1u;
        for (int y = 0; y < image_.height(); ++y) {
            const uint8_t* src =
                frame.pixels + static_cast<size_t>(y) * frame.bytesPerLine;
            uint8_t* dst = image_.scanLine(y);
            if (depth == 8u) {
                std::memcpy(dst, src, size_t(frame.width));
                continue;
            }
            for (unsigned x = 0; x < frame.width; ++x) {
                const unsigned shift = (perByte - 1u - (x % perByte)) * depth;
                dst[x] = uint8_t((src[x / perByte] >> shift) & mask);
            }
        }
        update();
    }

    // told when the frame's size changes
    using SizeHandler = std::function<void()>;
    void onSizeChanged(SizeHandler h) { sizeChanged_ = std::move(h); }

    // the frame size the machine is producing
    QSize frameSize() const { return image_.size(); }

    // nothing to show: the notice, on #A5A5A5, no display or powered off
    enum class Notice { NoDisplay, PoweredOff, Welcome };
    void clear(Notice notice = Notice::NoDisplay) {
        image_.fill(0);
        blank_ = true;
        notice_ = notice;
        update();
    }
    bool blank() const { return blank_; }

    // a blank screen of the size the display will be
    void reserve(const QSize& size) {
        if (!blank_ || size.isEmpty() || size == image_.size()) return;
        image_ = QImage(size, QImage::Format_Mono);
        image_.setColorTable({qRgb(255, 255, 255), qRgb(0, 0, 0)});
        image_.fill(0);
        applyScale();
        if (sizeChanged_) sizeChanged_();
        update();
    }

    // a screen without the pointer asks the main one to take it
    void onCaptureRequest(std::function<void()> h) { captureRequest_ = std::move(h); }

    // where pointer input goes
    using MotionHandler = std::function<void(int dx, int dy)>;
    using ButtonHandler = std::function<void(bool down)>;
    using CaptureHandler = std::function<void(bool captured)>;
    void onMotion(MotionHandler h) { motion_ = std::move(h); }
    void onButton(ButtonHandler h) { button_ = std::move(h); }
    void onCaptureChanged(CaptureHandler h) { capture_ = std::move(h); }

    bool captured() const { return captured_; }

    // a display with no pointer of its own: a nubus card's
    void setPassive(bool passive) { passive_ = passive; }

    // capture the host pointer: hidden and warped to the centre (IM III)
    void setCaptured(bool captured) {
        if (captured == captured_) return;
        captured_ = captured;
        if (captured_) {
            setCursor(Qt::BlankCursor);
            if (hostMovesPointer()) grabMouse();
            recentre();
        } else {
            if (hostMovesPointer()) releaseMouse();
            unsetCursor();
        }
        haveLast_ = false;
        if (capture_) capture_(captured_);
    }

protected:
    void mouseMoveEvent(QMouseEvent*) override {
        // motion as relative steps; nothing reaches the machine uncaptured
        // the pointer where it is now, not where the event saw it: a move
        // queued before a warp to the centre would count the warp as travel
        const QPointF pos = QPointF(mapFromGlobal(QCursor::pos()));
        if (!captured_ || !haveLast_) { last_ = pos; haveLast_ = true; return; }
        // each move from the last one seen, so nothing between is lost
        const QPointF delta = pos - last_;
        last_ = pos;
        // travel divided by the scale; the remainder kept for slow movement
        const QRect target = imageRect();
        const double sx = double(target.width()) / image_.width();
        const double sy = double(target.height()) / image_.height();
        pendingX_ += delta.x() / (sx > 0 ? sx : 1.0);
        pendingY_ += delta.y() / (sy > 0 ? sy : 1.0);
        const int dx = int(pendingX_);
        const int dy = int(pendingY_);
        pendingX_ -= dx;
        pendingY_ -= dy;
        if (motion_ && (dx != 0 || dy != 0)) motion_(dx, dy);
        // back to the centre only near the edge: a warp drops what moved meanwhile
        const QRectF inner = QRectF(rect()).adjusted(width() / 4.0, height() / 4.0,
                                                     -width() / 4.0, -height() / 4.0);
        const bool warp = !inner.contains(pos);
        mouseLog("H pos %.2f %.2f delta %.2f %.2f send %d %d%s", pos.x(), pos.y(),
                 delta.x(), delta.y(), dx, dy, warp ? " warp" : "");
        if (warp) recentre();
    }

    void leaveEvent(QEvent*) override { haveLast_ = false; }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() != Qt::LeftButton || passive_) return;
        // a click on an uncaptured window takes the pointer
        if (!captured_) {
            if (captureRequest_) captureRequest_(); else setCaptured(true);
            return;
        }
        if (button_) button_(true);
    }
    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton && captured_ && button_)
            button_(false);
    }

    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        const QRect target = imageRect();
        // the full screen border: black, as an unlit tube
        if (target.size() != size()) {
            painter.fillRect(rect(), Qt::black);
        }
        if (blank_) {
            // the notice at the display's scale, nearest neighbour
            painter.fillRect(rect(), kBlankBackground);
            static const QImage noDisplay(":/messages/warning_1.png");
            static const QImage poweredOff(":/messages/warning_2.png");
            static const QImage welcome(":/messages/welcome.png");
            const QImage& notice = notice_ == Notice::PoweredOff ? poweredOff
                                   : notice_ == Notice::Welcome  ? welcome
                                                                 : noDisplay;
            if (notice.isNull()) return;
            const double factor =
                stretch_ ? double(std::max(1, std::min(width() / notice.width(),
                                                       height() / notice.height())))
                         : scale_;
            QSize want = notice.size() * factor;
            if (want.width() > width() || want.height() > height())
                want = want.scaled(size(), Qt::KeepAspectRatio);
            painter.drawImage(QRect(QPoint((width() - want.width()) / 2,
                                           (height() - want.height()) / 2),
                                    want),
                              notice);
            return;
        }
        painter.setRenderHint(QPainter::SmoothPixmapTransform, smooth_);
        painter.drawImage(target, image_);
    }

private:
    // a fixed size: the display plus its bars; full screen excepted
    void applyScale() {
        if (stretch_) {
            setMinimumSize(1, 1);
            setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
            return;
        }
        setFixedSize(image_.size() * scale_);
    }

    QPoint centre() const { return QPoint(width() / 2, height() / 2); }
    // wayland lets no program move or grab the pointer: motion counts only over the window
    static bool hostMovesPointer() {
        return !QGuiApplication::platformName().startsWith(QLatin1String("wayland"));
    }

    void recentre() {
        if (hostMovesPointer()) QCursor::setPos(mapToGlobal(centre()));
        // where the host put it, which a fractional dpi can round
        last_ = QPointF(mapFromGlobal(QCursor::pos()));
        haveLast_ = true;
    }

    // what the beam last laid down, as an image
public:
    const QImage& image() const { return image_; }

private:
    QImage image_;
    MotionHandler motion_;
    ButtonHandler button_;
    CaptureHandler capture_;
    std::function<void()> captureRequest_;
    SizeHandler sizeChanged_;
    QPointF last_;
    bool haveLast_ = false;
    bool captured_ = false;
    bool passive_ = false;
    double scale_ = 1.0;
    bool smooth_ = false;
    bool stretch_ = false;
    // no frame since the last clear: the notice shows
    bool blank_ = true;
    Notice notice_ = Notice::NoDisplay;
    static constexpr QRgb kBlankBackground = 0xFFA5A5A5u;
    // travel not yet a whole mac pixel
    double pendingX_ = 0.0, pendingY_ = 0.0;
};

// a second screen: a nubus card's, or an external monitor's
// a click takes the pointer for the main screen, which steers it
class CardWindow : public QWidget {
public:
    // title, and the display's resolution for the notice
    CardWindow(QWidget* owner, const QString& title, unsigned slot, const QSize& size,
               std::function<void()> captureRequest)
        : QWidget(owner, Qt::Window), slot_(slot) {
        setWindowTitle(title);
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(0, 0, 0, 0);
        screen_ = new ScreenWidget(this);
        screen_->onCaptureRequest(std::move(captureRequest));
        layout->addWidget(screen_);
        screen_->onSizeChanged([this] { adjustSize(); });
        screen_->reserve(size.isEmpty() ? QSize(640, 480) : size);
        // the window is the display: 640 x 480 until known
        if (size.isEmpty()) resize(640, 480);
        else adjustSize();
    }
    unsigned slot() const { return slot_; }
    void refresh(const DisplayFrame& frame) { screen_->refresh(frame); }
    void off() { screen_->clear(ScreenWidget::Notice::PoweredOff); }
    void blank() { screen_->clear(); }

private:
    unsigned slot_ = 0;
    ScreenWidget* screen_ = nullptr;
};

bool& commandLineDebug();

class MainWindow : public QMainWindow {
public:
    // one window, one machine: the one in config's folder
    explicit MainWindow(MachineConfig config) : config_(std::move(config)) {
        // the machine is shared with its thread from here on
        static_cast<LockingApplication*>(qApp)->lockMachine();
        // idle until run()
        emulation_ = std::make_unique<EmulationThread>([this] { return emulateSlice(); });
        profile_ = config_.profile();
        loadFloppyTabs();
        screen_ = new ScreenWidget(this);
        setCentralWidget(screen_);
        // a disk image dropped on the window goes in
        setAcceptDrops(true);
        // the view this machine's window had last time
        screen_->setScale(config_.viewScale);
        screen_->setSmooth(config_.viewSmooth);
        // queued as they arrive; the machine takes them before each frame
        screen_->onMotion([this](int dx, int dy) { pointer_.move(dx, dy); });
        screen_->onButton([this](bool down) { pointer_.button(down); });
        screen_->onCaptureChanged([this](bool) { updateInputStatus(); });
        // the frame's size can change; relayout at the chosen scale
        screen_->onSizeChanged([this] {
            setScale(screen_->scale());
            syncScaleActions();
        });

        // the status bar: how to give and take the mouse, and the speed
        inputStatus_ = new QLabel(this);
        speedStatus_ = new QLabel(this);
        soundStatus_ = new QLabel(this);
        statusBar()->addWidget(inputStatus_, 1);
        statusBar()->addPermanentWidget(speedStatus_);
        // the sound label is built and hidden; its numbers still kept
        soundStatus_->hide();
        statusBar()->setSizeGripEnabled(false);
        updateInputStatus();
        speedStatus_->setText("--");


        auto* machine = menuBar()->addMenu("&Machine");
        runAction_ = machine->addAction("&Run");
        runAction_->setShortcut(Qt::Key_F5);
        connect(runAction_, &QAction::triggered, this, &MainWindow::run);
        stopAction_ = machine->addAction("&Stop");
        stopAction_->setShortcut(Qt::Key_F6);
        connect(stopAction_, &QAction::triggered, this, &MainWindow::stop);
        resetAction_ = machine->addAction("Re&set");
        connect(resetAction_, &QAction::triggered, this,
                &MainWindow::resetRequested);
        // the power key or button: pressed and let go
        powerButtonAction_ = machine->addAction("Press the &Power Button");
        connect(powerButtonAction_, &QAction::triggered, this, [this] {
            if (!mac_ || powerKeyHeld_ || powerButtonUntil_) return;
            mac_->powerKey(true);
            powerButtonUntil_ = mac_->machine().scheduler().now() +
                Tick(double(mac_->machine().clock().masterRate()) * MachineHost::kPowerKeyPressSeconds);
        });
        // the case's buttons: one press each, held as long as a person's
        frontPanelMenu_ = machine->addMenu("&Buttons");

        // the hardware is the settings window's; changing it restarts
        machine->addSeparator();
        auto* settings = machine->addAction("S&ettings...");
        settings->setShortcut(QKeySequence("Ctrl+,"));
        connect(settings, &QAction::triggered, this,
                [this] { openSettings(SettingsDialog::kMachine); });
        machine->addSeparator();
        connect(machine->addAction("E&xit"), &QAction::triggered,
                this, &QWidget::close);

        // media is its own menu: disks go in while the machine runs
        mediaMenu_ = menuBar()->addMenu("Me&dia");
        buildMediaMenu();

        // view is about the window, never the machine
        auto* view = menuBar()->addMenu("&View");
        auto* scaleMenu = view->addMenu("&Scale window...");
        // what fits is decided when the menu opens
        connect(scaleMenu, &QMenu::aboutToShow, this,
                &MainWindow::syncScaleActions);
        auto* scales = new QActionGroup(this);
        scales->setExclusive(true);
        // half steps: 2x to 3x is a large jump
        for (double factor : {1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0}) {
            QString label = (factor == int(factor))
                                ? QString("%1x").arg(int(factor))
                                : QString("%1x").arg(factor, 0, 'f', 1);
            QAction* item = scaleMenu->addAction(label);
            item->setCheckable(true);
            item->setChecked(factor == config_.viewScale);
            item->setData(factor);
            scales->addAction(item);
            connect(item, &QAction::triggered, this,
                    [this, factor] { setScale(factor); });
            scaleActions_.push_back(item);
        }

        // above: how big; below: how it is enlarged
        scaleMenu->addSeparator();
        auto* filters = new QActionGroup(this);
        filters->setExclusive(true);
        nearestAction_ = scaleMenu->addAction("&Nearest Neighbor");
        nearestAction_->setCheckable(true);
        nearestAction_->setChecked(!config_.viewSmooth);
        filters->addAction(nearestAction_);
        connect(nearestAction_, &QAction::triggered, this,
                [this] { setSmooth(false); });

        linearAction_ = scaleMenu->addAction("&Linear");
        linearAction_->setCheckable(true);
        linearAction_->setChecked(config_.viewSmooth);
        filters->addAction(linearAction_);
        connect(linearAction_, &QAction::triggered, this,
                [this] { setSmooth(true); });

        view->addSeparator();
        // bring back a closed second screen's window
        showCardsAction_ = view->addAction("Show &external monitor window");
        connect(showCardsAction_, &QAction::triggered, this, [this] {
            for (CardWindow* w : cardWindows_) {
                w->show();
                w->raise();
            }
        });
        connect(view, &QMenu::aboutToShow, this, [this] {
            const bool external = profile_.nuBusCardSlotCount == 0;
            showCardsAction_->setText(external ? "Show &external monitor window"
                                               : "Show &video card windows");
            showCardsAction_->setEnabled(!cardWindows_.empty());
        });
        view->addSeparator();
        fullScreenAction_ = view->addAction("&Full Screen");
        fullScreenAction_->setCheckable(true);
        // F11 is the host's: these keyboards have no function keys
        fullScreenAction_->setShortcut(Qt::Key_F11);
        connect(fullScreenAction_, &QAction::toggled, this,
                &MainWindow::setFullScreenMode);
        // the window owns F11, so it works with the menu bar hidden
        addAction(fullScreenAction_);
        fullScreenAction_->setShortcutContext(Qt::WindowShortcut);

        toolsMenu_ = menuBar()->addMenu("&Tools");
        auto* tools = toolsMenu_;
        muteAction_ = tools->addAction("&Mute Audio");
        muteAction_->setCheckable(true);
        muteAction_->setShortcut(QKeySequence("Ctrl+M"));
        // muting is the host's: samples are taken and dropped
        connect(muteAction_, &QAction::toggled, this, [this](bool muted) {
            applyMute();
            Log::info("sound", muted ? "Muted" : "Unmuted");
            updateInputStatus();
        });

        // the settings' turbo, a click away
        turboAction_ = tools->addAction("&Turbo Mode");
        turboAction_->setCheckable(true);
        turboAction_->setChecked(config_.turbo);
        connect(turboAction_, &QAction::triggered, this, [this](bool on) {
            if (on == config_.turbo) return;
            config_.turbo = on;
            config_.saveTurbo();
            turboChanged();
        });

        tools->addSeparator();
        // the log window
        auto* console = tools->addAction("&Console");
        console->setShortcut(QKeySequence("Ctrl+Shift+L"));
        connect(console, &QAction::triggered, this, &MainWindow::showConsole);

        // the experimental switches are in the settings window

        tools->addSeparator();
        auto* shot = tools->addAction("Take &Screenshot...");
        shot->setShortcut(QKeySequence("Ctrl+S"));
        connect(shot, &QAction::triggered, this, &MainWindow::takeScreenshot);

        // help is last
        auto* help = menuBar()->addMenu("&Help");
        connect(help->addAction("&About HappyMac..."), &QAction::triggered,
                this, &MainWindow::showAbout);

        // an application event filter takes keys before the menu bar can
        qApp->installEventFilter(this);

        // the window follows the machine's thread on a timer
        connect(&timer_, &QTimer::timeout, this, &MainWindow::followMachine);
        timer_.setInterval(kFollowMs);

        setTitle();
        if (config_.consoleOnStart) showConsole();
        // scsi disks before the machine is built; the floppy after
        loadConfiguredDisks();
        // the media menu again, now the cd drives are on the bus
        buildMediaMenu();
        startFromSettings();
        insertConfiguredFloppy();
        updateActions();

        // the window is the display plus the menu bar, and is not maximised
        setWindowFlag(Qt::WindowMaximizeButtonHint, false);
        fitWindow();

        // a machine with a rom starts running
        run();
    }

private:
    // the title names the build; machine state goes in the status bar

    // who owns a keystroke: alt chords are the host's, the rest the machine's
    // a filter, because the menu bar's filter runs before keyPressEvent
    bool ownedByTheHost(QKeyEvent* event) const {
        // alt alone is option; only a chord can be a mnemonic
        return (event->modifiers() & Qt::AltModifier) &&
               event->key() != Qt::Key_Alt;
    }

    // this window or one of its second screens
    bool isOneOfOurWindows(QWidget* w) const {
        if (w == this) return true;
        for (CardWindow* c : cardWindows_)
            if (c == w) return true;
        return false;
    }

    bool eventFilter(QObject* watched, QEvent* event) override {
        const QEvent::Type type = event->type();
        if (type != QEvent::KeyPress && type != QEvent::KeyRelease &&
            type != QEvent::ShortcutOverride)
            return QMainWindow::eventFilter(watched, event);

        // only when this window has the keys and nothing is open over it
        if (QApplication::activePopupWidget() ||
            QApplication::activeModalWidget() ||
            !isOneOfOurWindows(QApplication::activeWindow())) {
            // let go of everything on the way out, or a key stays down
            releaseHeldKeys();
            return QMainWindow::eventFilter(watched, event);
        }

        auto* key = static_cast<QKeyEvent*>(event);
        const Qt::KeyboardModifiers held = key->modifiers();

        // ctrl+alt gives the pointer back, in either order
        if (type == QEvent::KeyPress && (held & Qt::ControlModifier) &&
            (held & Qt::AltModifier)) {
            screen_->setCaptured(false);
            releaseHeldKeys();
            return true;
        }

        if (ownedByTheHost(key)) {
            // release option before the menus take over
            releaseHeldKeys();
            // let the mnemonic through
            return QMainWindow::eventFilter(watched, event);
        }

        // claim the raw key, except ctrl chords and keys the machine lacks
        if (type == QEvent::ShortcutOverride) {
            const bool bare = (held & (Qt::ControlModifier | Qt::AltModifier |
                                       Qt::MetaModifier)) == 0;
            const bool machineHasIt =
                macKeyCode(key->key(), key->nativeScanCode(), profile_.hasAdb) != 0;
            if (!bare || !machineHasIt)
                return QMainWindow::eventFilter(watched, event);
            key->accept();
            return true;
        }

        // a key this keyboard lacks is the host's
        if (macKeyCode(key->key(), key->nativeScanCode(), profile_.hasAdb) == 0)
            return QMainWindow::eventFilter(watched, event);

        // host auto-repeats are dropped: the machine repeats its own
        if (!key->isAutoRepeat())
            sendKey(key->key(), key->nativeScanCode(),
                    type == QEvent::KeyPress);
        return true;
    }

    // the same rule for events the filter did not see
    void keyPressEvent(QKeyEvent* event) override {
        if (ownedByTheHost(event)) {
            QMainWindow::keyPressEvent(event);
            return;
        }
        if (!event->isAutoRepeat())
            sendKey(event->key(), event->nativeScanCode(), true);
        event->accept();
    }

    void keyReleaseEvent(QKeyEvent* event) override {
        if (ownedByTheHost(event)) {
            QMainWindow::keyReleaseEvent(event);
            return;
        }
        if (!event->isAutoRepeat())
            sendKey(event->key(), event->nativeScanCode(), false);
        event->accept();
    }

    // let go of every held key
    void releaseHeldKeys() {
        for (uint8_t code : heldKeys_)
            if (mac_) mac_->key(code, false);
        heldKeys_.clear();
    }

    void focusInEvent(QFocusEvent* event) override {
        followHostCapsLock();
        QMainWindow::focusInEvent(event);
    }

    void focusOutEvent(QFocusEvent* event) override {
        releaseHeldKeys();
        QMainWindow::focusOutEvent(event);
    }

    // a fixed size, which not every window manager takes to forbid maximising
    void changeEvent(QEvent* event) override {
        QMainWindow::changeEvent(event);
        if (event->type() == QEvent::WindowStateChange && isMaximized() && !isFullScreen())
            QTimer::singleShot(0, this, [this] {
                if (!isMaximized()) return;
                showNormal();
                // fitted again once the window manager has restored it
                QTimer::singleShot(0, this, [this] { if (!isFullScreen()) fitWindow(); });
            });
    }

    // the bars take their real height when first shown (a taller system font)
    void showEvent(QShowEvent* event) override {
        QMainWindow::showEvent(event);
        if (fittedOnShow_ || isFullScreen()) return;
        fittedOnShow_ = true;
        QTimer::singleShot(0, this, [this] { if (!isFullScreen()) fitWindow(); });
    }

    // caps lock locks: down until the next press, following the host's state
    void setCapsLock(bool down) {
        if (!mac_ || down == capsLockDown_) return;
        capsLockDown_ = down;
        mac_->key(kCapsLockCode, down);
    }
    void followHostCapsLock() {
        if (const auto host = hostCapsLock()) setCapsLock(*host);
    }

    void sendKey(int qtKey, unsigned scanCode, bool down) {
        const uint8_t code = macKeyCode(qtKey, scanCode, profile_.hasAdb);
        if (!code || !mac_) return;
        if (code == kCapsLockCode) {
            // the host's release is not the key coming up
            if (!down) return;
            const auto host = hostCapsLock();
            setCapsLock(host ? *host : !capsLockDown_);
            return;
        }
        // a caps lock changed while another window had the keys
        if (down) followHostCapsLock();
        const auto at = std::find(heldKeys_.begin(), heldKeys_.end(), code);
        if (down) {
            if (at != heldKeys_.end()) return;  // already down; no transition
            heldKeys_.push_back(code);
        } else {
            if (at == heldKeys_.end()) return;
            heldKeys_.erase(at);
        }
        mac_->key(code, down);
    }

    // the loudspeaker's state, with dropped samples shown
    void updateSoundStatus() {
        if (!soundStatus_) return;
        if (!speaker_.isOpen()) {
            soundStatus_->setText("Sound - none");
            return;
        }
        if (config_.turbo) {
            soundStatus_->setText("Sound - off (Turbo)");
            return;
        }
        if (speaker_.muted()) {
            soundStatus_->setText("Sound - muted");
            return;
        }
        QString text = QString("Sound %1 Hz").arg(speaker_.sampleRate());
        if (speaker_.dropped())
            text += QString(" - %1 dropped").arg(speaker_.dropped());
        soundStatus_->setText(text);
    }

    void updateInputStatus() {
        if (mac_ && mac_->processorHalted()) {
            const std::string why = mac_->stopReason();
            if (!why.empty()) {
                inputStatus_->setText(QString("The machine has stopped: %1").arg(QString::fromStdString(why)));
                return;
            }
            // one ending per halt, chosen at random
            static constexpr const char* kHaltEndings[] = {
                "have you tried turning it off and on again?",
                "are you sure you're using the right configuration?",
                "maybe ask it to play nicely?",
                "have you tried restarting?",
            };
            if (haltEnding_ < 0)
                haltEnding_ = int(QRandomGenerator::global()->bounded(
                    quint32(std::size(kHaltEndings))));
            inputStatus_->setText(QString("The machine has halted due to a double bus fault, ") +
                                  kHaltEndings[haltEnding_]);
            return;
        }
        haltEnding_ = -1;
        inputStatus_->setText(screen_->captured()
                                  ? "Mouse captured - press Ctrl+Alt to release"
                                  : "Click the screen to capture the mouse");
    }

    void setTitle() {
        updateTitle();
    }

    // turbo is the host's: every device keeps emulated time
    void turboChanged() {
        // leaving turbo restarts the pacing clock from now
        if (mac_) {
            paceOriginTicks_ = mac_->machine().scheduler().now();
            pace_.restart();
        }
        speedTimer_.invalidate();
        applyMute();
        Log::info("machine", config_.turbo
                                 ? "Turbo on: running faster than real time"
                                 : "Turbo off: running at real time");
        updateSoundStatus();
        updateInputStatus();
        if (turboAction_) turboAction_->setChecked(config_.turbo);
    }

    void applyMute() {
        speaker_.setMuted((muteAction_ && muteAction_->isChecked()) || config_.turbo);
    }

    void updateTitle() {
        // the machine's name, and its model when different
        QString title = QString("HappyMac Emulator - %1").arg(config_.name);
        if (config_.name != QString::fromLatin1(profile_.name))
            title += QString(" (%1)").arg(QString::fromLatin1(profile_.name));
        setWindowTitle(title);
    }

    void updateActions() {
        runAction_->setEnabled(mac_ && !timer_.isActive());
        // with its supply off, run is power on
        runAction_->setText(poweredOff_ ? QString("Power &On") : QString("&Run"));
        stopAction_->setEnabled(mac_ && timer_.isActive());
        resetAction_->setEnabled(static_cast<bool>(mac_));
        powerButtonAction_->setVisible(mac_ && mac_->hasPowerKey());
        powerButtonAction_->setEnabled(mac_ && !poweredOff_);
        const std::vector<std::string> buttons =
            mac_ ? mac_->frontPanelButtons() : std::vector<std::string>{};
        if (buttons != frontPanelButtons_) {
            frontPanelButtons_ = buttons;
            frontPanelMenu_->clear();
            for (size_t i = 0; i < buttons.size(); ++i) {
                auto* press = frontPanelMenu_->addAction(QString::fromStdString(buttons[i]));
                connect(press, &QAction::triggered, this, [this, i] {
                    if (!mac_ || frontPanelUntil_) return;
                    frontPanelPressed_ = unsigned(i);
                    mac_->frontPanelButton(frontPanelPressed_, true);
                    frontPanelUntil_ = mac_->machine().scheduler().now() +
                        Tick(double(mac_->machine().clock().masterRate()) * MachineHost::kPowerKeyPressSeconds);
                });
            }
        }
        frontPanelMenu_->menuAction()->setVisible(!buttons.empty());
        frontPanelMenu_->setEnabled(mac_ && !poweredOff_);

        // each menu group guarded by whether the machine has it
        if (detachMenu_) {
            bool any = false;
            for (const auto& d : disks_) any = any || d;
            detachMenu_->setEnabled(any);
        }
        for (size_t i = 0; i < cdEjects_.size() && i < cdroms_.size(); ++i) {
            const ScsiCdRom& drive = *cdroms_[i];
            cdEjects_[i]->setEnabled(drive.hasMedium());
            cdEjects_[i]->setText(drive.hasMedium() && !drive.mediumPath().empty()
                                      ? QString("&Eject Disc (%1)")
                                            .arg(QFileInfo(QString::fromStdString(drive.mediumPath()))
                                                     .fileName())
                                      : QString("&Eject Disc"));
        }

        for (size_t i = 0; i < floppies_.size(); ++i) {
            FloppySlot& f = floppies_[i];
            if (!f.eject) continue;
            FloppyDrive* drive = driveAt(i);
            f.eject->setText(f.path.isEmpty() ? QString("&Eject Floppy")
                                              : QString("&Eject %1...").arg(shortPath(f.path)));
            f.eject->setToolTip(f.path);
            f.insert->setEnabled(drive != nullptr);
            f.create->setEnabled(drive != nullptr);
            // with a disk in, the tab shows what the disk is
            const bool haveDisk = drive && drive->diskInserted();
            f.lock->setChecked(haveDisk ? drive->writeProtected() : f.readOnly);
            f.lock->setEnabled(!haveDisk);
            f.lock->setToolTip(
                haveDisk ? "The write-protect tab cannot be reached while the disk "
                           "is in the drive. Eject it first."
                         : "Insert the next floppy with its write-protect tab open, "
                           "so the machine cannot change it.");
            // the drive knows whether a disk is in it
            f.eject->setEnabled(haveDisk);
        }
    }

    void chooseDisk() {
        const QString path = whileMachineRuns([&] { return QFileDialog::getOpenFileName(
            this, "Attach a hard disk image", lastDirectory("disk"),
            "Hard disk images (*.img *.dsk *.image *.hda *.vhd);;All files (*)"); });
        if (path.isEmpty()) return;
        rememberDirectory("disk", path);
        attachDisk(path);
    }

    // put an image on the scsi bus at id or the first free; saved
    // running, the disk is a drive switched on; a powerbook's id 0 restarts
    void attachDisk(const QString& path, int id = -1, bool external = false) {
        // one image is one disk
        for (int i = 0; i < MachineConfig::kScsiIds; ++i)
            if (disks_[size_t(i)] && QFileInfo(diskPaths_[size_t(i)]).absoluteFilePath().compare(
                                         QFileInfo(path).absoluteFilePath(), Qt::CaseInsensitive) == 0) {
                QMessageBox::information(this, "HappyMac",
                                         QString("%1 is already on the SCSI bus at ID %2!")
                                             .arg(shortPath(path)).arg(i));
                return;
            }
        auto cdAt = [this](int i) {
            for (const auto& d : config_.cdromDrives)
                if (d.id == i) return true;
            return false;
        };
        if (id < 0)
            for (int i = 0; i < MachineConfig::kScsiIds && id < 0; ++i)
                if (!disks_[size_t(i)] && !cdAt(i)) id = i;
        if (id < 0) {
            QMessageBox::warning(this, "HappyMac",
                                 "All SCSI IDs have been taken up, please detach a disk first before inserting another one.");
            return;
        }
        const bool hot = mac_ && !poweredOff_ && !machineKeepsInside(id);
        if (!hot && !confirmRestart(QString("Attach %1 to the SCSI bus at ID %2.")
                                        .arg(shortPath(path)).arg(id)))
            return;
        if (!loadDisk(path, id, true)) return;
        rememberMedium("disk", path);
        config_.hardDisks[size_t(id)] = path;
        config_.hardDiskExternal[size_t(id)] = external;
        config_.hardDiskReadOnly[size_t(id)] = false;
        saveConfig();
        if (!hot) {
            // the rom probes the bus at startup: restart with the disk on it
            resetMachine();
            return;
        }
        const bool outside = onExternalBus(id);
        if (ScsiBus* bus = outside ? mac_->scsiBusExternal() : mac_->scsiBus()) {
            // switched on now: it spins up from here
            disks_[size_t(id)]->setInstantReady(config_.instantDisks);
            disks_[size_t(id)]->poweredOnAt(bus->seconds());
            bus->attach(disks_[size_t(id)].get());
            if (!outside) mac_->scsiDiskAttached(*disks_[size_t(id)]);
        }
        Log::info("scsi", "Switched on at ID " + std::to_string(id) +
                              " while the machine runs");
        const auto answer = QMessageBox::question(
            this, "HappyMac",
            QString("%1 is on the SCSI bus at ID %2,\n\nalthough the machine does not know it is present as it loads disk drivers when it starts. Mount it with a hard disk utility like Drive Setup first, or restart the machine to have it mounted at startup.")
                .arg(shortPath(path)).arg(id),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (answer == QMessageBox::Yes) resetMachine();
    }

    // whether id is the internal disk a powerbook powers itself
    bool machineKeepsInside(int id) const {
        if (!mac_) return false;
        if (const ScsiDisk* inside = mac_->internalDisk())
            return inside == disks_[size_t(id)].get() || inside->deviceId() == unsigned(id);
        return false;
    }

    // load one image onto the bus
    bool loadDisk(const QString& path, int id, bool complain) {
        std::string why;
        auto loaded = ScsiDisk::load("disk", unsigned(id), path.toStdString(), &why);
        if (!loaded) {
            Log::info("scsi", "Could not attach " +
                                  QFileInfo(path).fileName().toStdString() +
                                  " - " + why);
            if (complain)
                QMessageBox::warning(
                    this, "HappyMac",
                    QString("%1 could not be attached: %2.")
                        .arg(QFileInfo(path).fileName(), QString::fromStdString(why)));
            return false;
        }
        disks_[size_t(id)] = std::make_unique<ScsiDisk>(std::move(*loaded));
        diskPaths_[size_t(id)] = path;
        char detail[256];
        std::snprintf(detail, sizeof detail,
                      "Attached %s, %s, %zu blocks at ID %d",
                      QFileInfo(path).fileName().toStdString().c_str(),
                      DiskImage::formatName(disks_[size_t(id)]->format()),
                      disks_[size_t(id)]->blockCount(), id);
        Log::info("scsi", detail);
        return true;
    }

    // "CD-ROM drive at ID 3 (internal)"
    QString cdDriveName(size_t i) const {
        const auto& d = config_.cdromDrives[i];
        return QString("CD-ROM drive at ID %1 (%2)").arg(d.id).arg(config_.inBay(d) ? "internal" : "external");
    }

    void chooseCdDisc(size_t i) {
        const QString path = whileMachineRuns([&] { return QFileDialog::getOpenFileName(
            this, "Insert a CD-ROM disc image", lastDirectory("cdrom"),
            "CD-ROM images (*.cue *.iso *.img *.image *.bin *.cdr *.toast);;All files (*)"); });
        if (path.isEmpty()) return;
        rememberDirectory("cdrom", path);
        insertCdDisc(i, path, true);
    }

    // put a disc in drive i; the drive reports UNIT ATTENTION
    void insertCdDisc(size_t i, const QString& path, bool complain) {
        if (i >= cdroms_.size()) return;
        ScsiCdRom* cdrom = cdroms_[i].get();
        std::string why;
        auto image = ScsiCdRom::readImage(path.toStdString(), &why);
        if (!image) {
            Log::info("scsi", "Could not insert " +
                                  QFileInfo(path).fileName().toStdString() +
                                  " - " + why);
            if (complain)
                QMessageBox::warning(
                    this, "HappyMac",
                    QString("%1 could not be inserted: %2.")
                        .arg(QFileInfo(path).fileName(), QString::fromStdString(why)));
            return;
        }
        // one disc at a time; a locked drive keeps its disc
        if (cdrom->hasMedium() && !cdrom->ejectByButton()) {
            Log::info("scsi", "CD-ROM: the machine has locked the drive; the "
                              "disc stays");
            if (complain)
                QMessageBox::information(
                    this, "HappyMac",
                    QString("The machine has locked the %1, so the disc cannot be swapped.").arg(cdDriveName(i)));
            return;
        }
        cdrom->insertMedium(std::move(*image), path.toStdString());
        Log::info("scsi", "CD-ROM at ID " + std::to_string(config_.cdromDrives[i].id) + ": inserted " +
                              QFileInfo(path).fileName().toStdString() + ", " +
                              std::to_string(cdrom->blocks()) + " blocks");
        // the settings' own disc changes nothing
        if (complain) {
            rememberMedium("cdrom", path);
            config_.cdromDrives[i].disc = path;
            saveConfig();
            updateActions();
        }
    }

    void ejectCdDisc(size_t i) {
        if (i >= cdroms_.size() || !cdroms_[i]->hasMedium()) return;
        if (!cdroms_[i]->ejectByButton()) {
            Log::info("scsi", "CD-ROM: the machine has locked the drive; the "
                              "eject button does nothing");
            return;
        }
        updateActions();
    }

    void chooseFloppy(size_t i) {
        if (!driveAt(i)) return;
        const QString path = whileMachineRuns([&] { return QFileDialog::getOpenFileName(
            this, "Insert a floppy disk image", lastDirectory("floppy"),
            "Floppy images (*.img *.dsk *.image *.dc42 *.moof);;All files (*)"); });
        if (path.isEmpty()) return;
        rememberDirectory("floppy", path);
        insertFloppy(i, path, true);
    }

    // make a blank disk and put it in drive i
    void newFloppy(size_t i) {
        if (!driveAt(i)) return;
        const auto media = i == 0 ? happymac::floppyMediaForProfile(profile_)
                                  : happymac::floppyMediaFor(config_.bayKind(int(i - 1)));
        const QString path = newFloppyDisk(this, driveName(i), media);
        if (path.isEmpty()) return;
        insertFloppy(i, path, true);
    }

    // drive 0 the machine's first; 1 on its extra positions; null if empty
    FloppyDrive* driveAt(size_t i) {
        if (!mac_) return nullptr;
        if (i == 0) return &mac_->floppyDrive();
        FloppyDrive* d = mac_->extraFloppyDrive(unsigned(i - 1));
        return d && d->connected() ? d : nullptr;
    }
    QString driveName(size_t i) const {
        if (i == 0) return profile_.internalFloppyDrives == 0 ? "External drive" : "Internal drive";
        const auto& bays = floppyBaysFor(profile_.kind);
        return i - 1 < bays.size() ? QString::fromLatin1(bays[i - 1].name) : QString();
    }

    // put an image in drive i; remember saves it in the settings
    void insertFloppy(size_t i, const QString& path, bool remember) {
        FloppyDrive* drive = driveAt(i);
        if (!drive) return;
        FloppySlot& f = floppies_[i];
        // one disk at a time: the old one is written back and taken out first
        if (drive->hasMedium()) releaseFloppy(i);
        // a twiggy drive takes a twiggy disk only
        if (drive->twiggy()) {
            auto tw = TwiggyDisk::load(QFileInfo(path).fileName().toStdString(),
                                       path.toStdString());
            if (!tw) {
                Log::info("floppy", "Could not insert " +
                                        QFileInfo(path).fileName().toStdString());
                QMessageBox::warning(
                    this, "HappyMac",
                    QString("%1 is not a Twiggy disk image!")
                        .arg(QFileInfo(path).fileName()));
                return;
            }
            f.twiggy = std::make_unique<TwiggyDisk>(*tw);
            f.gcr.reset();
            f.mfm.reset();
            f.path = path;
            drive->insert(std::move(*tw), f.readOnly);
            Log::info("floppy", "Inserted " + f.twiggy->name() + " in the " +
                                    driveName(i).toLower().toStdString() +
                                    ", Twiggy" +
                                    (f.readOnly ? ", write protected" : ""));
            if (remember) rememberFloppy(i, path);
            updateActions();
            return;
        }
        // mfm or gcr by the image's size
        if (auto mfm = MfmDisk::load(QFileInfo(path).fileName().toStdString(),
                                     path.toStdString())) {
            f.mfm = std::make_unique<MfmDisk>(*mfm);
            f.gcr.reset();
            f.path = path;
            drive->insert(std::move(*mfm), f.readOnly);
            char detail[256];
            std::snprintf(detail, sizeof detail,
                          "Inserted %s in the %s, MFM, %u sectors a side, %zu blocks%s",
                          f.mfm->name().c_str(), driveName(i).toLower().toStdString().c_str(),
                          f.mfm->sectorsPerSide(),
                          f.mfm->image().size() / MfmDisk::kSectorSize,
                          f.readOnly || f.mfm->writeProtected() ? ", write protected" : "");
            Log::info("floppy", detail);
            if (remember) rememberFloppy(i, path);
            updateActions();
            return;
        }
        auto loaded = GcrDisk::load(QFileInfo(path).fileName().toStdString(),
                                    path.toStdString());
        if (!loaded) {
            Log::info("floppy", "Could not insert " +
                                    QFileInfo(path).fileName().toStdString());
            QMessageBox::warning(
                this, "HappyMac",
                QString("%1 is not a valid Macintosh floppy image!")
                    .arg(QFileInfo(path).fileName()));
            return;
        }

        // kept so a reset does not empty the drive
        f.gcr = std::make_unique<GcrDisk>(*loaded);
        f.mfm.reset();
        f.path = path;
        drive->insert(std::move(*loaded), f.readOnly);

        char detail[256];
        std::snprintf(detail, sizeof detail,
                      "Inserted %s in the %s, %u side(s), %u sectors%s",
                      f.gcr->name().c_str(), driveName(i).toLower().toStdString().c_str(),
                      f.gcr->sides(), GcrDisk::sectorsPerSide() * f.gcr->sides(),
                      f.readOnly || f.gcr->writeProtected() ? ", write protected" : "");
        Log::info("floppy", detail);
        if (remember) rememberFloppy(i, path);

        // no reset: the system polls the drive and sees the disk
        updateActions();
    }

    // --- drag and drop ---
    // a dropped image goes where its contents fit: a floppy drive, else the scsi bus
    void dragEnterEvent(QDragEnterEvent* event) override {
        if (mac_ && event->mimeData()->hasUrls())
            for (const QUrl& url : event->mimeData()->urls())
                if (url.isLocalFile()) {
                    event->acceptProposedAction();
                    return;
                }
        QMainWindow::dragEnterEvent(event);
    }

    void dropEvent(QDropEvent* event) override {
        QStringList paths;
        for (const QUrl& url : event->mimeData()->urls())
            if (url.isLocalFile()) paths << url.toLocalFile();
        if (!mac_ || paths.isEmpty()) {
            QMainWindow::dropEvent(event);
            return;
        }
        event->acceptProposedAction();
        for (const QString& path : paths) insertDropped(path);
    }

    // whether a drive of this kind reads the image as a disk
    static bool floppyImage(const QString& path, bool twiggy) {
        const std::string name = QFileInfo(path).fileName().toStdString();
        if (twiggy) return TwiggyDisk::load(name, path.toStdString()).has_value();
        return MfmDisk::load(name, path.toStdString()).has_value() ||
               GcrDisk::load(name, path.toStdString()).has_value();
    }

    // the image decides, not its name: the first empty drive that reads it
    void insertDropped(const QString& path) {
        bool aDriveReadsIt = false;
        for (size_t i = 0; i < floppies_.size(); ++i) {
            FloppyDrive* drive = driveAt(i);
            if (!drive || !floppyImage(path, drive->twiggy())) continue;
            aDriveReadsIt = true;
            if (drive->hasMedium()) continue;
            rememberDirectory("floppy", path);
            insertFloppy(i, path, true);
            return;
        }
        if (aDriveReadsIt) {
            QMessageBox::information(
                this, "HappyMac",
                QString("%1 is a floppy disk, but every floppy drive already has a disk in it. Eject one first.")
                    .arg(QFileInfo(path).fileName()));
            return;
        }
        rememberDirectory("disk", path);
        attachDisk(path);
    }

    // write back drive i's disk and take it out
    void releaseFloppy(size_t i) {
        FloppyDrive* drive = driveAt(i);
        if (!drive) return;
        FloppySlot& f = floppies_[i];
        saveFloppyIfWritten(i);
        drive->eject();
        f.gcr.reset();
        f.mfm.reset();
        f.twiggy.reset();
        f.path.clear();
    }

    void ejectFloppy(size_t i) {
        FloppyDrive* drive = driveAt(i);
        if (!drive || !drive->diskInserted()) return;
        FloppySlot& f = floppies_[i];
        Log::info("floppy", "Ejected " + (f.gcr   ? f.gcr->name()
                                          : f.twiggy ? f.twiggy->name()
                                          : f.mfm ? f.mfm->name()
                                                  : std::string("disk")));
        releaseFloppy(i);
        rememberFloppy(i, QString());
        updateActions();
    }

    // ask before throwing the running machine away
    bool confirmRestart(const QString& because) {
        if (!mac_) return true;
        const auto answer = QMessageBox::question(
            this, "HappyMac",
            because + "\n\nThe machine has to restart, and anything running on "
                      "it will be lost. Continue?",
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        return answer == QMessageBox::Yes;
    }

    // the bay's ide module: choose its image and put it in
    void insertBayIdeModule() {
        const QString path = whileMachineRuns([&] { return QFileDialog::getOpenFileName(
            this, "Choose the disk image for the IDE module", QFileInfo(bayPath_).absolutePath(),
            "Disk images (*.img *.dsk *.hda *.image *.dmg *.toast *.iso);;All files (*)"); });
        if (path.isEmpty() || !mac_) return;
        std::string why;
        auto image = DiskImage::load(path.toStdString(), &why);
        if (!image) {
            QMessageBox::warning(this, "HappyMac",
                                 QString("%1 could not be put in the IDE module: %2.")
                                     .arg(shortPath(path), QString::fromStdString(why)));
            return;
        }
        mac_->setExpansionBayModule(0);  // the old module comes out first
        saveBayDisk();
        const DiskImage::Format format = image->format();
        const size_t blocks = image->blockCount();
        if (!mac_->fitBayIdeDisk(image->take())) return;
        bayPath_ = path;
        bayFormat_ = format;
        baySavedWrites_ = 0;
        mac_->setExpansionBayModule(2);
        Log::info("ide", "Put " + QFileInfo(path).fileName().toStdString() + ", " +
                             std::to_string(blocks) + " blocks, in the expansion bay's IDE module");
    }

    // write the bay's ide disk back to its file
    void saveBayDisk() {
        const AtaDisk* disk = mac_ ? mac_->bayIdeDisk() : nullptr;
        if (!disk || bayPath_.isEmpty() || disk->writes() == baySavedWrites_) return;
        std::string why;
        if (DiskImage::fromBlocks(disk->blocks(), bayFormat_).save(bayPath_.toStdString(), bayFormat_, &why)) {
            baySavedWrites_ = disk->writes();
            Log::info("ide", "Wrote " + shortPath(bayPath_).toStdString() + " back to disk");
        } else {
            Log::info("ide", "Could not write " + shortPath(bayPath_).toStdString() + " - " + why);
            QMessageBox::warning(this, "HappyMac",
                                 QString("The machine's changes to %1 could not be saved: %2.")
                                     .arg(shortPath(bayPath_), QString::fromStdString(why)));
        }
    }

    void saveDiskIfWritten() {
        saveBayDisk();
        // a read-only disk's file is never written
        if (const AtaDisk* ide = mac_ ? mac_->ideDisk() : nullptr;
            ide && !idePath_.isEmpty() && !config_.ideReadOnly && ide->writes() != ideSavedWrites_) {
            std::string why;
            if (DiskImage::fromBlocks(ide->blocks(), ideFormat_)
                    .save(idePath_.toStdString(), ideFormat_, &why)) {
                ideSavedWrites_ = ide->writes();
                Log::info("ide", "Wrote " + shortPath(idePath_).toStdString() + " back to disk");
            } else {
                Log::info("ide", "Could not write " + shortPath(idePath_).toStdString() + " - " + why);
                QMessageBox::warning(
                    this, "HappyMac",
                    QString("The machine's changes to %1 could not be saved: %2.")
                        .arg(shortPath(idePath_), QString::fromStdString(why)));
            }
        }
        for (int id = 0; id < MachineConfig::kScsiIds; ++id) {
            auto& disk = disks_[size_t(id)];
            const QString& path = diskPaths_[size_t(id)];
            if (!disk || !disk->written() || path.isEmpty()) continue;
            if (config_.hardDiskReadOnly[size_t(id)]) continue;
            std::string why;
            if (disk->save(path.toStdString(), &why)) {
                disk->markSaved();
                Log::info("scsi", "Wrote " + shortPath(path).toStdString() +
                                      " back to disk");
                continue;
            }
            Log::info("scsi", "Could not write " +
                                  shortPath(path).toStdString() + " - " + why);
            QMessageBox::warning(
                this, "HappyMac",
                QString("The machine's changes to %1 could not be saved: %2.")
                    .arg(shortPath(path), QString::fromStdString(why)));
        }
    }

    // write back what the machine wrote to the floppy
    void saveFloppyIfWritten(size_t i) {
        FloppyDrive* drive = driveAt(i);
        if (!drive || !drive->mediumDirty()) return;
        const QString& path = floppies_[i].path;
        const auto result = drive->flush();
        if (!result) {
            Log::info("floppy", "Could not write " + shortPath(path).toStdString() +
                                    " back to disk");
            QMessageBox::warning(
                this, "HappyMac",
                QString("The machine's changes to %1 could not be saved.")
                    .arg(shortPath(path)));
            return;
        }
        char detail[256];
        std::snprintf(detail, sizeof detail,
                      "Wrote %s back to disk - %u track%s, %u of %u sector%s "
                      "still readable, %u changed",
                      shortPath(path).toStdString().c_str(),
                      result->tracks, result->tracks == 1 ? "" : "s",
                      result->decoded, result->expected,
                      result->expected == 1 ? "" : "s", result->changed);
        Log::info("floppy", detail);
    }
    void saveFloppiesIfWritten() {
        for (size_t i = 0; i < floppies_.size(); ++i) saveFloppyIfWritten(i);
    }

    // copy each surface so a rebuilt machine gets the written disk
    void keepFloppySurfaces() {
        for (size_t i = 0; i < floppies_.size(); ++i) {
            FloppyDrive* drive = driveAt(i);
            if (!drive) continue;
            if (drive->medium()) floppies_[i].gcr = std::make_unique<GcrDisk>(*drive->medium());
            if (drive->mfmMedium()) floppies_[i].mfm = std::make_unique<MfmDisk>(*drive->mfmMedium());
            if (drive->twiggy() && drive->twiggy()->medium())
                floppies_[i].twiggy = std::make_unique<TwiggyDisk>(*drive->twiggy()->medium());
        }
    }

    // whether the disk at id goes on the external bus
    bool onExternalBus(int id) const {
        return config_.hardDiskExternal[size_t(id)] && mac_ && mac_->scsiBusExternal();
    }

    // detaching a running disk: refused while its volume is mounted (hfs::volumeUse)
    void detachDisk(int id) {
        if (id < 0 || id >= MachineConfig::kScsiIds || !disks_[size_t(id)]) return;
        const QString name = shortPath(diskPaths_[size_t(id)]);
        const bool hot = mac_ && !poweredOff_ && !machineKeepsInside(id);
        if (!hot) {
            if (!confirmRestart(QString("Detach %1 from SCSI ID %2.").arg(name).arg(id)))
                return;
            saveDiskIfWritten();
            forgetDisk(id);
            resetMachine();
            return;
        }
        ScsiDisk& disk = *disks_[size_t(id)];
        ScsiBus* bus = onExternalBus(id) ? mac_->scsiBusExternal() : mac_->scsiBus();
        if (bus && !bus->free()) {
            QMessageBox::information(this, "HappyMac",
                                     "The SCSI bus is being used by the system. Try again in a moment.");
            return;
        }
        QString warning;
        switch (hfs::volumeUse(disk.image())) {
            case hfs::VolumeUse::Unmounted: break;
            case hfs::VolumeUse::Mounted:
                warning = QString("The system has %1 mounted! Ensure you have ejected the disk or have shut down the machine before detaching it, unsaved data may be lost!").arg(name);
                break;
            case hfs::VolumeUse::NoHfsVolume:
                warning = QString("The disk has no HFS volume, so the emulator can't tell whether it is safe to detach the disk or not. Ensure you have ejected the disk or have shut down the machine before detaching it!").arg(name);
                break;
        }
        if (!warning.isEmpty()) {
            QMessageBox box(QMessageBox::Warning, "HappyMac", warning, QMessageBox::NoButton, this);
            QPushButton* anyway = box.addButton("Detach Anyway", QMessageBox::DestructiveRole);
            QPushButton* cancel = box.addButton(QMessageBox::Cancel);
            box.setDefaultButton(cancel);
            box.exec();
            if (box.clickedButton() != anyway) return;
        }
        saveDiskIfWritten();
        if (bus) {
            disk.powerDown(*bus);
            bus->detach(&disk);
        }
        Log::info("scsi", "Switched off and detached ID " + std::to_string(id) +
                              " while the machine runs");
        forgetDisk(id);
    }

    // take the disk at id out; a drive with a deferred request is kept, emptied
    void forgetDisk(int id) {
        auto& disk = disks_[size_t(id)];
        Log::info("scsi", "Detached " + disk->name());
        disk->image().clear();
        disk->image().shrink_to_fit();
        retiredDisks_.push_back(std::move(disk));
        diskPaths_[size_t(id)].clear();
        config_.hardDisks[size_t(id)].clear();
        config_.hardDiskExternal[size_t(id)] = false;
        config_.hardDiskReadOnly[size_t(id)] = false;
        saveConfig();
    }

    void loadRom(const QString& path, bool complainIfMissing) {
        const QString name = QFileInfo(path).fileName();
        auto rom = RomImage::load(path.toStdString());
        if (!rom) {
            Log::info("rom", "Could not load " + name.toStdString());
            if (complainIfMissing)
                QMessageBox::warning(this, "HappyMac",
                                     QString("Could not load %1.").arg(name));
            return;
        }
        stop();
        rom_ = std::move(rom);
        char detail[160];
        std::snprintf(detail, sizeof detail,
                      "Loaded %s, %zu bytes, checksum $%08X",
                      name.toStdString().c_str(), rom_->bytes().size(),
                      rom_->storedChecksum());
        Log::info("rom", detail);
        buildMachine();
        updateActions();
        run();
    }

    // read the battery back: the classic 20 bytes, then the 256 extended
    void loadParameterRam() {
        const QString path = config_.parameterRamPath();
        if (path.isEmpty()) return;
        QFile file(path);
        if (!file.open(QIODevice::ReadOnly)) return;
        const QByteArray kept = file.read(kParameterRamFileSize);
        if (kept.size() != int(RealTimeClock::kParameterRamSize) &&
            kept.size() != int(kParameterRamFileSize))
            return;
        if (mac_->hasBatteryController()) {
            // egret's 256 bytes are the file's extended part
            if (kept.size() == int(kParameterRamFileSize))
                batteryPram_.assign(kept.constData() + RealTimeClock::kParameterRamSize,
                                    kept.constData() + kParameterRamFileSize);
            return;
        }
        if (mac_->clockChip() == nullptr) return;  // no clock chip: a microcontroller keeps the pram
        mac_->clockChip()->loadBatteryFile(
            reinterpret_cast<const uint8_t*>(kept.constData()), size_t(kept.size()));
    }

    // write the battery back whenever the machine goes down
    void saveParameterRam() {
        if (!mac_) return;
        const QString path = config_.parameterRamPath();
        if (path.isEmpty()) return;
        QDir().mkpath(QFileInfo(path).absolutePath());
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly)) return;
        if (mac_->hasBatteryController()) {
            QByteArray out(int(RealTimeClock::kParameterRamSize), '\0');
            for (unsigned i = 0; i < RealTimeClock::kExtendedBytes; ++i)
                out.append(static_cast<char>(mac_->batteryParameterRam(i)));
            file.write(out);
            return;
        }
        if (mac_->clockChip() == nullptr) return;  // no clock chip: a microcontroller keeps the pram
        QByteArray out(int(kParameterRamFileSize), '\0');
        mac_->clockChip()->saveBatteryFile(reinterpret_cast<uint8_t*>(out.data()));
        file.write(out);
    }

    // the startup disk the settings chose, as the control panel would
    void applyStartupDevice() {
        const int choice = config_.startupDevice;
        if (choice == MachineConfig::kStartupAsTheMacChose) return;
        if (!StartupDevice::romReadsIt(mac_->profile())) return;
        const auto record = choice == MachineConfig::kStartupFirstFound
                                ? StartupDevice::firstFound()
                                : StartupDevice::scsi(unsigned(choice));
        if (mac_->hasBatteryController()) {
            // a controller's memory is handed over whole
            if (batteryPram_.size() != RealTimeClock::kExtendedBytes) {
                Log::info("machine", "Startup disk: kept by the Macintosh this time "
                                     "(no parameter RAM saved yet)");
                return;
            }
            for (unsigned i = 0; i < StartupDevice::kBytes; ++i)
                batteryPram_[StartupDevice::kExtendedPramOffset + i] = record[i];
            return;
        }
        if (mac_->clockChip() == nullptr) return;  // no clock chip: a microcontroller keeps the pram
        for (unsigned i = 0; i < StartupDevice::kBytes; ++i)
            mac_->clockChip()->setExtendedByte(StartupDevice::kExtendedPramOffset + i,
                                               record[i]);
    }

    // egret's pram, read from the file until the machine takes it
    std::vector<uint8_t> batteryPram_;

    static constexpr unsigned kParameterRamFileSize =
        RealTimeClock::kParameterRamSize + RealTimeClock::kExtendedBytes;

    // connect the machine's loudspeaker at its own rate
    void openSpeaker() {
        // an asc at its own rate; a 16-bit codec at its starting rate
        if (const double codecRate = mac_->codecSampleRate(); codecRate > 0) {
            if (!speaker_.isOpen()) speaker_.open(unsigned(codecRate + 0.5));
            applyMute();
            mac_->onCodecSample([this](int16_t left, int16_t right) {
                speaker_.push16(int16_t((int(left) + int(right)) / 2));
            });
            // a bay drive's line out, where the board cables it to the codec
            for (size_t i = 0; i < cdroms_.size(); ++i)
                if (config_.inBay(config_.cdromDrives[i]) && mac_->attachCdAudio(*cdroms_[i])) break;
            return;
        }
        if (auto* asc = mac_->soundChip()) {
            if (!speaker_.isOpen()) speaker_.open(AppleSoundChip::kSampleRate);
            applyMute();
            // a bay drive's sound mixed in by the board, where the route is known
            cdBay_.reset();
            CodecCdPath codecPath;
            if (mac_->scsiBus() &&
                (!profile_.cdAudioThroughCodec || mac_->cdThroughCodec(codecPath)))
                for (size_t i = 0; i < cdroms_.size(); ++i)
                    if (config_.inBay(config_.cdromDrives[i])) {
                        cdBay_ = std::make_unique<CdBayAudio>(*cdroms_[i], mac_->machine().scheduler(),
                                                              mac_->machine().clock().masterRate());
                        if (profile_.cdAudioThroughCodec)
                            cdBay_->setGate([this] {
                                CodecCdPath p;
                                mac_->cdThroughCodec(p);
                                return p;
                            });
                    }
            asc->onSpeaker([this](uint8_t level) {
                if (cdBay_) speaker_.push16(cdBay_->speaker(level));
                else speaker_.push(level);
            });
            // the bay's mixer reads the time of each sample
            asc->setLateSilence(!cdBay_);
            // the input jack: the microphone, or mid-range
            if (asc->hasSoundInput())
                asc->setInputSource([this, asc] {
                    // read even when unrouted, so the stream stays current
                    const uint8_t heard = microphone_.sample();
                    const uint8_t jack =
                        asc->microphoneRouted() ? heard : AppleSoundChip::kInputSilence;
                    return cdBay_ ? cdBay_->input(jack) : jack;
                });
            return;
        }
    }

    void setClockFromHost() {
        const QDateTime now = QDateTime::currentDateTime();
        const QDate date = now.date();
        const QTime time = now.time();
        const uint32_t seconds = RealTimeClock::secondsFromDate(
            date.year(), unsigned(date.month()), unsigned(date.day()),
            unsigned(time.hour()), unsigned(time.minute()),
            unsigned(time.second()));
        if (mac_->hasBatteryController()) {
            mac_->restoreBattery(seconds,
                                 batteryPram_.size() == RealTimeClock::kExtendedBytes
                                     ? batteryPram_.data() : nullptr);
            return;
        }
        if (mac_->clockChip() == nullptr) return;  // no clock chip: a microcontroller keeps the pram
        mac_->clockChip()->setSeconds(seconds);
    }

    // a whole multiple of the display, or a half step
    void setScale(double factor) {
        if (fullScreenAction_ && fullScreenAction_->isChecked()) return;
        // enlarging from 1x smooths, the tester's choice; nearest is a click away
        if (screen_->scale() == 1.0 && factor > 1.0) setSmooth(true);
        screen_->setScale(factor);
        syncScaleActions();
        // remembered for the machine's next run
        if (factor != config_.viewScale) {
            config_.viewScale = factor;
            config_.saveView();
        }
        fitWindow();
    }

    // the window is the display plus its bars; lay out before measuring
    void fitWindow() {
        setMinimumSize(0, 0);
        setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
        if (layout()) layout()->activate();
        setFixedSize(sizeHint());
    }

    void setSmooth(bool smooth) {
        screen_->setSmooth(smooth);
        if (nearestAction_) nearestAction_->setChecked(!smooth);
        if (linearAction_) linearAction_->setChecked(smooth);
        if (smooth != config_.viewSmooth) {
            config_.viewSmooth = smooth;
            config_.saveView();
        }
    }

    // full screen fits, keeping the shape, the rest black
    void setFullScreenMode(bool on) {
        if (on) {
            windowedScale_ = screen_->scale();
            menuBar()->setVisible(false);
            statusBar()->setVisible(false);
            setMinimumSize(0, 0);
            setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
            screen_->setStretchToFit(true);
            showFullScreen();
            // the shortcut is on the window, so it works without the menu bar
            Log::info("view", "Full screen - press F11 to leave it");
        } else {
            screen_->setStretchToFit(false);
            menuBar()->setVisible(true);
            statusBar()->setVisible(true);
            showNormal();
            // resize on the next event-loop turn, once the window has arrived
            const double back = windowedScale_;
            QTimer::singleShot(0, this, [this, back] { setScale(back); });
        }
        if (fullScreenAction_) fullScreenAction_->setChecked(on);
    }

    // tick the scale in use; disable those that would not fit
    void syncScaleActions() {
        QSize room(0, 0);
        if (QScreen* display = windowHandle() ? windowHandle()->screen()
                                             : QGuiApplication::primaryScreen())
            room = display->availableGeometry().size();
        // the window's chrome beyond the picture
        const QSize chrome = frameGeometry().size() - screen_->size();

        for (QAction* item : scaleActions_) {
            const double factor = item->data().toDouble();
            item->setChecked(factor == screen_->scale());
            if (room.isEmpty()) continue;
            // the frame the machine is producing
            const QSize frame = screen_->frameSize();
            const QSize want =
                QSize(int(frame.width() * factor),
                      int(frame.height() * factor)) + chrome;
            const bool fits = want.width() <= room.width() &&
                              want.height() <= room.height();
            // the scale in use stays enabled
            item->setEnabled(fits || factor == screen_->scale());
        }
    }

    // save the window's image: png or bmp, one mac pixel each
    void takeScreenshot() {
        if (!mac_) return;
        const QString suggested =
            QString("%1/HappyMac %2.png")
                .arg(config_.screenshotStart())
                .arg(QDateTime::currentDateTime().toString("yyyy-MM-dd HHmmss"));
        // the screen as it was asked for; the machine runs while the name is chosen
        const QImage picture = screen_->image();
        const QString path = whileMachineRuns([&] { return QFileDialog::getSaveFileName(
            this, "Save a screenshot", suggested,
            "PNG image (*.png);;BMP image (*.bmp)"); });
        if (path.isEmpty()) return;
        config_.rememberScreenshotFolder(QFileInfo(path).absolutePath());
        if (picture.save(path)) {
            Log::info("screen", "Wrote " + shortPath(path).toStdString());
            return;
        }
        Log::info("screen", "Could not write " + shortPath(path).toStdString());
        QMessageBox::warning(this, "HappyMac",
                             QString("%1 could not be written.")
                                 .arg(shortPath(path)));
    }

    // the about banner's width
    static constexpr int kAboutBannerWidth = 420;

    void showAbout() {
        QDialog about(this);
        about.setWindowTitle("About HappyMac");
        auto* layout = new QVBoxLayout(&about);

        // the banner scaled to a fixed width
        auto* banner = new QLabel(&about);
        banner->setPixmap(QPixmap(":/happymac_ppc.png")
                              .scaledToWidth(kAboutBannerWidth,
                                             Qt::SmoothTransformation));
        banner->setAlignment(Qt::AlignCenter);
        layout->addWidget(banner);

        auto* name = new QLabel(QString("HappyMac %1").arg(happymac::kVersion), &about);
        QFont bold = name->font();
        bold.setBold(true);
        name->setFont(bold);
        name->setAlignment(Qt::AlignCenter);
        layout->addWidget(name);

        auto* built = new QLabel(
            QString("Compiled %1").arg(HAPPYMAC_BUILD_TIMESTAMP), &about);
        built->setAlignment(Qt::AlignCenter);
        layout->addWidget(built);


        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok, &about);
        connect(buttons, &QDialogButtonBox::accepted, &about, &QDialog::accept);
        layout->addWidget(buttons);

        about.exec();
    }

    // write the settings back to the folder
    void saveConfig() {
        QString why;
        if (!config_.save(&why))
            Log::info("machine", "Could not save the settings - " + why.toStdString());
    }

    void rememberFloppy(size_t i, const QString& path) {
        rememberMedium("floppy", path);
        QString& slot = i == 0 ? config_.floppy : config_.floppyBayDisk[i - 1];
        if (slot == path) return;
        slot = path;
        saveConfig();
    }
    // each drive's write-protect tab for its next disk
    void loadFloppyTabs() {
        floppies_[0].readOnly = config_.floppyReadOnly;
        for (int i = 0; i < MachineConfig::kFloppyBays; ++i)
            floppies_[size_t(i) + 1].readOnly = config_.floppyBayReadOnly[i];
    }
    QString configuredFloppy(size_t i) const {
        return i == 0 ? config_.floppy : config_.floppyBayDisk[i - 1];
    }

    // whether the machine has a scsi bus
    bool hasScsiBus() const { return profile_.hasScsi; }

    // the settings' scsi disks, loaded before the machine is built
    void loadConfiguredDisks() {
        for (int id = 0; id < MachineConfig::kScsiIds; ++id) {
            disks_[size_t(id)].reset();
            diskPaths_[size_t(id)].clear();
            const QString& path = config_.hardDisks[size_t(id)];
            if (!path.isEmpty()) loadDisk(path, id, true);
        }
        cdBay_.reset();
        cdroms_.clear();
        if (!hasScsiBus()) return;
        for (size_t i = 0; i < config_.cdromDrives.size(); ++i) {
            const auto& d = config_.cdromDrives[i];
            auto drive = std::make_unique<ScsiCdRom>("cdrom", unsigned(d.id));
            drive->setIdentity(d.vendor.toStdString(), d.product.toStdString());
            drive->onEjected([this, i] {
                const auto released = [this, i] {
                    if (i >= config_.cdromDrives.size()) return;
                    // a released disc clears the settings' disc
                    config_.cdromDrives[i].disc.clear();
                    saveConfig();
                    Log::info("scsi", "CD-ROM at ID " + std::to_string(config_.cdromDrives[i].id) +
                                          ": disc ejected");
                    updateActions();
                };
                // the window's own eject (a swap included) is handled before the next disc goes in
                if (QThread::currentThread() == thread()) released();
                // the machine ejects on its own thread; the window acts on its own
                else QMetaObject::invokeMethod(this, released, Qt::QueuedConnection);
            });
            Log::info("scsi", (config_.inBay(d) ? "Internal" : "External") +
                                  std::string(" CD-ROM drive at ID ") + std::to_string(d.id));
            cdroms_.push_back(std::move(drive));
            if (!d.disc.isEmpty()) insertCdDisc(i, d.disc, false);
        }
    }

    void insertConfiguredFloppy() {
        for (size_t i = 0; i < floppies_.size(); ++i) {
            const QString path = configuredFloppy(i);
            FloppyDrive* drive = driveAt(i);
            if (path.isEmpty() || !drive || drive->diskInserted()) continue;
            insertFloppy(i, path, false);
        }
    }

    void showConsole() {
        if (!console_) {
            console_ = new ConsoleWindow(config_.name, this);
            console_->setDebuggerConnected(nubHost_ != nullptr);
            console_->setDebuggerCommand([this](const QString& c) { return debuggerCommand(c); });
            console_->setDebuggerConnect([this](bool on) {
                config_.modemPortDebugger = on;
                saveConfig();
                connectDebugger();
            });
        }
        console_->show();
        console_->raise();
        console_->activateWindow();
    }

    // --- the debugger host on the modem port ---
    // the far end of the port, as a second mac running a debugger would be
    void connectDebugger() {
        nubHost_.reset();
        DebugBook::instance().setStopped(false);
        Scc* scc = mac_ ? mac_->serialController() : nullptr;
        if (!config_.modemPortDebugger || !scc) {
            if (console_) console_->setDebuggerConnected(false);
            return;
        }
        nubHost_ = std::make_unique<NubHost>(*scc, Scc::kChannelA, mac_->machine().scheduler());
        // the host's callbacks come on the machine's thread; each line goes
        // to the log and to the debugger view alike
        nubHost_->onText([](const std::string& s) { debuggerLine(s); });
        nubHost_->onNote([](const std::string& s) {
            debuggerLine("host: " + s);
            if (s == "resumed") DebugBook::post([] { DebugBook::instance().setStopped(false); });
        });
        QPointer<MainWindow> self(this);
        nubHost_->onStopped([self] {
            debuggerLine("host: machine stopped");
            DebugBook::post([self] {
                if (!self) return;
                self->showConsole();
                DebugBook::instance().setStopped(true);
            });
        });
        if (console_) console_->setDebuggerConnected(true);
    }

    // "[debugger] TEXT", in the log and the debugger view
    static void debuggerLine(const std::string& text) {
        Log::info("debugger", text);
        DebugBook::post([line = QString::fromStdString("[debugger] " + text)] {
            DebugBook::instance().append(line);
        });
    }

    // a command at the console's prompt; the gui thread holds the machine
    QString debuggerCommand(const QString& typed) {
        if (typed == "g") {
            if (!nubHost_) return "No debugger is on the modem port, go to View > Debugger on the Modem Port to add one.";
            if (!nubHost_->halted()) return "The guest is not stopped.";
            if (!nubHost_->go()) return "A resume is already under way.";
            return "[debugger] host: resuming";
        }
        return QString("Unknown command \"%1\", type \"?\" to view available commands.").arg(typed);
    }


    // the settings window: running changes now, hardware after a restart
    void openSettings(SettingsDialog::Page page) {
        MachineConfig before = config_;
        SettingsDialog dialog(config_, this, page);
        // asked while the settings are open, so cancel goes back
        bool restartNow = false;
        dialog.setConfirm([this, &before, &restartNow](const MachineConfig& next) {
            restartNow = false;
            if (!next.needsRestartFrom(before, !disksChangeLive(before, next))) return true;
            const auto answer = QMessageBox::question(
                this, "HappyMac",
                "The machine's hardware has changed. Restart it now?\n\nAnything running on it will be lost. Otherwise, the changes will apply the next time it starts.",
                QMessageBox::Yes | QMessageBox::No | QMessageBox::Cancel,
                QMessageBox::Yes);
            if (answer == QMessageBox::Cancel) return false;
            restartNow = answer == QMessageBox::Yes;
            return true;
        });
        if (dialog.exec() != QDialog::Accepted) return;
        applySettings(before, dialog.result(), restartNow);
    }

    // what the settings window's OK does, from the settings before and after
    void applySettings(const MachineConfig& before, MachineConfig after, bool restartNow) {
        QString why;
        if (!after.save(&why)) {
            QMessageBox::warning(this, "HappyMac",
                                 QString("The settings could not be saved: %1.").arg(why));
            return;
        }
        const bool disksLive = disksChangeLive(before, after);
        const bool restart = after.needsRestartFrom(before, !disksLive);
        // the battery is written where it was first
        if (restart) saveParameterRam();
        config_ = after;
        if (disksLive) changeDisksLive(before, after);
        Log::debugEnabled() = config_.debugLogging || commandLineDebug();
        if (config_.stopAfterInstructions != before.stopAfterInstructions)
            stopLimitReached_ = false;
        if (config_.turbo != before.turbo) turboChanged();
        loadFloppyTabs();
        // a slider and a plug act at once
        if (mac_) {
            mac_->setBrightnessSlider(uint8_t(config_.brightness));
            mac_->setPowerAdapter(config_.powerAdapter);
            mac_->connectScsiDiskAdapter(config_.scsiDiskAdapter);
        }
        for (auto& d : disks_)
            if (d) d->setInstantReady(config_.instantDisks);
        // a different disk goes in now; a different drive at the restart
        for (size_t i = 0; i < floppies_.size() && mac_; ++i) {
            const QString wanted = configuredFloppy(i);
            const QString was = i == 0 ? before.floppy : before.floppyBayDisk[i - 1];
            if (wanted == was) continue;
            if (driveAt(i) && driveAt(i)->diskInserted()) ejectFloppy(i);
            rememberFloppy(i, wanted);
            if (!wanted.isEmpty()) insertFloppy(i, wanted, true);
            else saveConfig();
        }
        // a different disc goes in now if the drive is unchanged
        if (config_.sameCdRomDrives(before) && cdroms_.size() == config_.cdromDrives.size()) {
            for (size_t i = 0; i < cdroms_.size(); ++i) {
                const QString wanted = config_.cdromDrives[i].disc;
                if (wanted == before.cdromDrives[i].disc) continue;
                if (wanted.isEmpty()) ejectCdDisc(i);
                else insertCdDisc(i, wanted, true);
                // the settings remember what the drive holds
                config_.cdromDrives[i].disc = cdroms_[i]->hasMedium()
                                                  ? QString::fromStdString(cdroms_[i]->mediumPath())
                                                  : QString();
                saveConfig();
            }
        }
        updateTitle();
        updateActions();
        if (restart && restartNow) applyHardware();
    }

    // whether the scsi disks changed on a machine that can switch them while it runs
    bool disksChangeLive(const MachineConfig& before, const MachineConfig& next) const {
        if (!mac_ || poweredOff_ || next.sameHardDisks(before)) return false;
        for (int id = 0; id < MachineConfig::kScsiIds; ++id) {
            const size_t i = size_t(id);
            const bool changed = next.hardDisks[i] != before.hardDisks[i] ||
                                 next.hardDiskExternal[i] != before.hardDiskExternal[i];
            if (changed && machineKeepsInside(id)) return false;
        }
        return true;
    }

    // the settings' disk list, as Media > Hard Disk would do it: detaches, then attaches
    void changeDisksLive(const MachineConfig& before, const MachineConfig& after) {
        std::vector<int> changed;
        for (int id = 0; id < MachineConfig::kScsiIds; ++id) {
            const size_t i = size_t(id);
            if (after.hardDisks[i] == before.hardDisks[i] &&
                after.hardDiskExternal[i] == before.hardDiskExternal[i])
                continue;
            changed.push_back(id);
            // as it is until its own detach or attach changes it
            config_.hardDisks[i] = before.hardDisks[i];
            config_.hardDiskExternal[i] = before.hardDiskExternal[i];
            config_.hardDiskReadOnly[i] = before.hardDiskReadOnly[i];
        }
        for (int id : changed)
            if (disks_[size_t(id)]) detachDisk(id);
        for (int id : changed) {
            const size_t i = size_t(id);
            // a detach the user refused keeps its disk, and its id
            if (after.hardDisks[i].isEmpty() || disks_[i]) continue;
            attachDisk(after.hardDisks[i], id, after.hardDiskExternal[i]);
            if (disks_[i]) config_.hardDiskReadOnly[i] = after.hardDiskReadOnly[i];
        }
        saveConfig();
    }

    // build the machine again from its settings
    void applyHardware() {
        saveFloppiesIfWritten();
        saveDiskIfWritten();
        keepFloppySurfaces();
        stop();
        screen_->setCaptured(false);
        closeCardWindows();
        nubHost_.reset();  // before the scc it listens to
        mac_.reset();
        pointer_.clear();  // meant for the machine just gone
        retiredDisks_.clear();
        capsLockDown_ = false;
        profile_ = config_.profile();
        loadConfiguredDisks();
        buildMediaMenu();
        updateTitle();
        rom_.reset();
        startFromSettings();
        updateActions();
    }

    // build and start from the settings, or say what is missing
    void startFromSettings() {
        if (config_.romPath().isEmpty()) {
            Log::info("machine", "No ROM chosen - set one in Machine > Settings...");
            // the welcome says where to choose one
            screen_->clear(ScreenWidget::Notice::Welcome);
            return;
            QTimer::singleShot(0, this, [this] {
                QMessageBox::information(
                    this, "HappyMac",
                    "No ROM image is chosen for this machine, so it cannot start.\n\nPlease choose one in Machine > Settings...");
            });
            return;
        }
        loadRom(config_.romPath(), true);
    }

    // an insert item with recent images and clear history
    QMenu* addRecentMenu(QMenu* parent, const QString& title, const QString& chooseText,
                         const QString& kind, std::function<void()> choose,
                         std::function<void(const QString&)> use) {
        QMenu* menu = parent->addMenu(title);
        menu->setToolTipsVisible(true);
        auto fill = [this, menu, chooseText, kind, choose, use] {
            menu->clear();
            connect(menu->addAction(chooseText), &QAction::triggered, this, choose);
            const QStringList recent = recentMedia(kind);
            menu->addSeparator();
            for (const QString& path : recent) {
                QString text = shortPath(path);
                QAction* a = menu->addAction(text.replace("&", "&&"));
                a->setToolTip(QDir::toNativeSeparators(path));
                a->setEnabled(QFileInfo::exists(path));
                connect(a, &QAction::triggered, this, [use, path] { use(path); });
            }
            if (!recent.isEmpty()) menu->addSeparator();
            QAction* clear = menu->addAction("C&lear History");
            clear->setEnabled(!recent.isEmpty());
            connect(clear, &QAction::triggered, this, [kind] { clearRecentMedia(kind); });
        };
        fill();
        connect(menu, &QMenu::aboutToShow, this, fill);
        return menu;
    }

    // the lowest free scsi id, or -1
    int freeScsiId() const {
        for (int id = 0; id < MachineConfig::kScsiIds; ++id) {
            bool held = disks_[size_t(id)] || !config_.hardDisks[size_t(id)].isEmpty();
            for (const auto& d : config_.cdromDrives) held = held || d.id == id;
            if (!held) return id;
        }
        return -1;
    }

    // add a cd-rom drive at the lowest free id; the machine restarts
    void addCdDrive() {
        const int id = freeScsiId();
        if (id < 0) {
            QMessageBox::warning(this, "HappyMac",
                                 "Each SCSI ID has already been taken. Detach one first, then retry.");
            return;
        }
        MachineConfig::CdRomDrive d;
        d.id = id;
        bool bayTaken = false;
        for (const auto& other : config_.cdromDrives) bayTaken = bayTaken || config_.inBay(other);
        d.internal = profile_.hasCdRom && !bayTaken;
        if (!confirmRestart(QString("Fit an %1 CD-ROM drive at SCSI ID %2.")
                                .arg(d.internal ? "internal" : "external").arg(id)))
            return;
        config_.cdromDrives.push_back(d);
        saveConfig();
        saveParameterRam();
        applyHardware();
    }

    void buildMediaMenu() {
        mediaMenu_->clear();
        for (FloppySlot& f : floppies_) f.insert = f.eject = f.lock = nullptr;
        detachMenu_ = nullptr;
        cdEjects_.clear();

        // what the menu offers is what the machine has

        // one submenu per kind of drive
        auto* floppy = profile_.internalFloppyDrives > 0 || profile_.hasExternalFloppyPort
                           ? mediaMenu_->addMenu("&Floppy")
                           : nullptr;
        if (floppy) {
            // one drive: its items; more: a submenu each
            std::vector<size_t> drives{0};
            const auto& bays = floppyBaysFor(profile_.kind);
            for (size_t b = 0; b < bays.size() && b < size_t(MachineConfig::kFloppyBays); ++b)
                if (config_.bayKind(int(b)) != FloppyKind::None) drives.push_back(b + 1);
            for (size_t i : drives) {
                QMenu* menu = drives.size() == 1 ? floppy : floppy->addMenu(driveName(i));
                FloppySlot& f = floppies_[i];
                f.create = menu->addAction("&New Floppy Disk...");
                connect(f.create, &QAction::triggered, this, [this, i] { newFloppy(i); });
                f.insert = addRecentMenu(menu, "&Insert Floppy", "&Choose Floppy Image...", "floppy",
                                         [this, i] { chooseFloppy(i); },
                                         [this, i](const QString& path) { insertFloppy(i, path, true); })
                               ->menuAction();
                f.eject = menu->addAction("&Eject Floppy");
                connect(f.eject, &QAction::triggered, this, [this, i] { ejectFloppy(i); });
                menu->addSeparator();
                // the write-protect tab, for the next disk in
                f.lock = menu->addAction("&Read-only (write protected)");
                f.lock->setCheckable(true);
                f.lock->setChecked(false);
                connect(f.lock, &QAction::toggled, this, [this, i](bool on) {
                    floppies_[i].readOnly = on;
                    if (i == 0) config_.floppyReadOnly = on;
                    else config_.floppyBayReadOnly[i - 1] = on;
                    saveConfig();
                    updateActions();
                });
                // triggered is the user's; "no" puts the tick back
                QAction* lock = f.lock;
                connect(lock, &QAction::triggered, this, [this, lock](bool on) {
                    if (!on && !confirmWritableFloppies(this)) lock->setChecked(true);
                });
            }
        }

        // the 190's expansion bay: modules go in and out while running
        if (profile_.expansionBay) {
            auto* bay = mediaMenu_->addMenu("Expansion &Bay");
            auto* group = new QActionGroup(bay);
            const char* names[] = {"&Empty", "&Floppy Drive Module", "&IDE Module..."};
            for (size_t i = 0; i < 3; ++i) {
                QAction* a = bay->addAction(names[i]);
                a->setCheckable(true);
                group->addAction(a);
                connect(a, &QAction::triggered, this, [this, i] {
                    if (!mac_) return;
                    if (i == 2) { insertBayIdeModule(); return; }
                    mac_->setExpansionBayModule(i);
                    saveBayDisk();
                });
            }
            connect(bay, &QMenu::aboutToShow, this, [this, group] {
                const size_t now = mac_ ? mac_->expansionBayModule() : 1;
                const auto actions = group->actions();
                for (int i = 0; i < actions.size(); ++i) {
                    actions[i]->setChecked(size_t(i) == now);
                    actions[i]->setEnabled(mac_ != nullptr);
                }
            });
        }

        // offered when the machine has a scsi bus
        auto* hard = profile_.hasScsi ? mediaMenu_->addMenu("&Hard Disk") : nullptr;
        if (hard) {
        addRecentMenu(hard, "&Attach Hard Disk", "&Choose Disk Image...", "disk",
                      [this] { chooseDisk(); }, [this](const QString& path) { attachDisk(path); });
        // one entry per disk on the bus
        detachMenu_ = hard->addMenu("Detac&h Hard Disk");
        connect(detachMenu_, &QMenu::aboutToShow, this, [this] {
            detachMenu_->clear();
            for (int id = 0; id < MachineConfig::kScsiIds; ++id) {
                if (!disks_[size_t(id)]) continue;
                QAction* a = detachMenu_->addAction(
                    QString("ID %1%2: %3...")
                        .arg(id)
                        .arg(onExternalBus(id) ? " (external)" : "")
                        .arg(shortPath(diskPaths_[size_t(id)])));
                a->setToolTip(diskPaths_[size_t(id)]);
                connect(a, &QAction::triggered, this, [this, id] { detachDisk(id); });
            }
        });
        hard->addSeparator();
        }

        // a cd-rom menu for every machine with a scsi bus
        if (hasScsiBus()) {
            // on an experimental bus the drive says so
            auto* cd = mediaMenu_->addMenu(profile_.hasScsi ? "&CD-ROM"
                                                            : "&CD-ROM (experimental)");
            // one drive: its items; several: a heading each
            for (size_t i = 0; i < cdroms_.size(); ++i) {
                if (cdroms_.size() > 1) {
                    if (i) cd->addSeparator();
                    cd->addSection(cdDriveName(i));
                }
                addRecentMenu(cd, "&Insert Disc", "&Choose Disc Image...", "cdrom",
                              [this, i] { chooseCdDisc(i); },
                              [this, i](const QString& path) { insertCdDisc(i, path, true); });
                QAction* eject = cd->addAction("&Eject Disc");
                connect(eject, &QAction::triggered, this, [this, i] { ejectCdDisc(i); });
                cdEjects_.push_back(eject);
            }
            if (!cdroms_.empty()) cd->addSeparator();
            QAction* add = cd->addAction("&Add CD-ROM Drive...");
            add->setEnabled(freeScsiId() >= 0);
            connect(add, &QAction::triggered, this, &MainWindow::addCdDrive);
        }

        // the sound input jack: empty until the user plugs in
        microphoneAction_ = nullptr;
        if (profile_.hasSoundInput) {
            mediaMenu_->addSeparator();
            microphoneAction_ = mediaMenu_->addAction("Plug &Microphone into Sound Input");
            microphoneAction_->setCheckable(true);
            microphoneAction_->setChecked(microphone_.isOpen());
            connect(microphoneAction_, &QAction::toggled, this, [this](bool on) {
                if (on) {
                    if (!microphone_.open(AppleSoundChip::kSampleRate)) {
                        // a refused microphone: the tick comes off and the user is told
                        if (microphoneAction_) {
                            QSignalBlocker quiet(microphoneAction_);
                            microphoneAction_->setChecked(false);
                        }
                        QMessageBox::warning(
                            this, "HappyMac",
                            QString("The microphone could not be plugged in. %1")
                                .arg(QString::fromStdString(microphone_.lastError())));
                    }
                } else {
                    microphone_.close();
                }
            });
        }

    }

    // the pds card the settings name, fitted before power-on
    void fitPdsCard() {
        const QString chosen = config_.effectivePdsCard();
        if (chosen.isEmpty()) return;
        auto image = RomImage::load(chosen.toStdString());
        if (!image) {
            Log::info("machine", "the LC Ethernet Card's declaration ROM could not be read - "
                                 "the processor-direct slot stays empty");
            return;
        }
        // a missing address is made; an old 08:00:07 one replaced once
        std::array<uint8_t, 6> address{};
        const bool valid = config_.ethernetAddressBytes(address);
        const bool twistedPairPrefix = valid && address[0] == 0x08 && address[1] == 0x00 &&
                                       address[2] == 0x07;
        if (!valid || twistedPairPrefix) {
            const QString old = config_.ethernetAddress;
            config_.ethernetAddress = MachineConfig::newEthernetAddress();
            config_.save();
            config_.ethernetAddressBytes(address);
            if (twistedPairPrefix)
                Log::info("machine", "the LC Ethernet Card's address " + old.toStdString() +
                                     " is replaced by " + config_.ethernetAddress.toStdString() +
                                     " (an 08:00:07 address makes the System take it for the "
                                     "twisted-pair card)");
        }
        if (mac_->fitPdsCard(image->bytes(), address))
            Log::info("machine", "Apple Macintosh LC Ethernet Card in the processor-direct slot, "
                                 "Ethernet address " + config_.ethernetAddress.toStdString());
    }

    // the duo dock the settings name, fitted before power-on
    void fitDock() {
        const QString chosen = config_.effectiveDock();
        if (chosen.isEmpty()) return;
        auto image = RomImage::load(chosen.toStdString());
        if (!image) {
            Log::info("machine", "the Duo Dock's declaration ROM could not be read - "
                                 "the Duo starts on its own");
            return;
        }
        if (!mac_->fitDock(image->bytes(), config_.effectiveDockVramSimm(),
                           config_.effectiveDockFpu()))
            Log::info("machine", "this machine cannot be docked");
    }

    // the colour panel's declaration rom, fitted before power-on
    void fitPanelDeclarationRom() {
        const QString chosen = config_.effectivePanelRom();
        if (!profile_.panelDeclarationRom) return;
        auto image = chosen.isEmpty() ? std::nullopt : RomImage::load(chosen.toStdString());
        if (!image) {
            Log::info("machine", "no colour panel declaration ROM could be read - "
                                 "the panel will show nothing");
            return;
        }
        mac_->fitPanelDeclarationRom(image->bytes());
    }

    // the board's ethernet address and the cable it is on
    void connectEthernet() {
        if (profile_.optionalEthernet) mac_->fitEthernet(config_.ethernetFitted);
        // a comm slot ethernet card is the board's sonic
        if (profile_.commSlotEthernet) mac_->fitEthernet(config_.commSlotCard());
        if (config_.boardEthernet()) {
            // the built-in driver needs 08:00:07; any other replaced once
            std::array<uint8_t, 6> address{};
            const bool valid = config_.ethernetAddressBytes(address);
            const bool apple = valid && address[0] == 0x08 && address[1] == 0x00 && address[2] == 0x07;
            if (!apple) {
                const QString old = config_.ethernetAddress;
                config_.ethernetAddress = MachineConfig::newEthernetAddress(/*builtIn=*/true);
                config_.save();
                config_.ethernetAddressBytes(address);
                if (valid)
                    Log::info("machine", "the built-in Ethernet address " + old.toStdString() +
                                         " is replaced by " + config_.ethernetAddress.toStdString() +
                                         " (Apple's driver opens only an 08:00:07 address)");
            }
            mac_->setEthernetAddress(address);
            Log::info("machine", "built-in Ethernet address " + config_.ethernetAddress.toStdString());
        } else if (EtherTalkNbCard* card = mac_->slotEthernetCard()) {
            // an ethertalk nb card's address, made once
            std::array<uint8_t, 6> address{};
            if (!config_.ethernetAddressBytes(address)) {
                config_.ethernetAddress = MachineConfig::newNuBusCardEthernetAddress();
                config_.save();
                config_.ethernetAddressBytes(address);
            }
            if (card->setStationAddress(address))
                Log::info("machine", "EtherTalk NB card in slot $" +
                                         QString::number(card->slot(), 16).toUpper().toStdString() +
                                         ", Ethernet address " + config_.ethernetAddress.toStdString());
        }
    }


    // the settings' slot cards, fitted before power-on; problems said
    void fitSlotCards() {
        closeCardWindows();
        std::vector<NuBusFit> fits;
        const QMap<unsigned, QString> chosen = profile_.nuBusCardSlotCount == 0
                                                   ? QMap<unsigned, QString>()
                                                   : config_.effectiveSlotCards();
        for (auto it = chosen.begin(); it != chosen.end(); ++it) {
            auto image = RomImage::load(it.value().toStdString());
            if (!image) {
                Log::info("machine", "the declaration ROM for the card in slot $" +
                                         QString::number(it.key(), 16).toUpper().toStdString() +
                                         " could not be read. The slot stays empty");
                continue;
            }
            NuBusFit fit;
            fit.slot = it.key();
            fit.declarationRom = image->bytes();
            fits.push_back(std::move(fit));
        }
        for (unsigned slot : mac_->fitSlotCards(fits))
            Log::info("machine", "this machine cannot take a card in slot $" +
                                     QString::number(slot, 16).toUpper().toStdString());
        for (size_t i = 0; i < mac_->slotCardCount(); ++i) {
            if (mac_->slotCardSlot(i) == mac_->displaySlotCard()) continue;  // the main window
            const bool external = profile_.nuBusCardSlotCount == 0;
            const Monitor* monitor = config_.effectiveMonitor();
            const QString title =
                external ? QString("%1 - External display (%2)")
                               .arg(config_.name,
                                    monitor ? QString::fromLatin1(monitor->name) : QString("no monitor"))
                         : QString("%1 - %2, NuBus slot $%3")
                               .arg(config_.name,
                                    mac_->slotCardIsDisplayCard(i)
                                        ? QString("HappyMac Display Card (experimental)")
                                        : QString("Macintosh II Video Card"),
                                    QString::number(mac_->slotCardSlot(i), 16).toUpper());
            const QSize size =
                external && monitor ? QSize(int(monitor->width), int(monitor->height)) : QSize();
            auto* w = new CardWindow(this, title, mac_->slotCardSlot(i), size,
                                     [this] { screen_->setCaptured(true); });
            w->show();
            // beside the machine's window, once sized
            QTimer::singleShot(0, w, [this, w] {
                const QRect room = screen() ? screen()->availableGeometry() : QRect();
                const QSize size = w->frameGeometry().size();
                QPoint at = frameGeometry().topRight() + QPoint(8, 0);
                if (!room.isNull() && at.x() + size.width() > room.right()) {
                    at = frameGeometry().topLeft() - QPoint(size.width() + 8, 0);
                    if (at.x() < room.left())
                        at.setX(std::max(room.left(), room.right() - size.width()));
                }
                w->move(at);
            });
            cardWindows_.push_back(w);
            const std::string slot = QString::number(w->slot(), 16).toUpper().toStdString();
            Log::info("machine", external
                                     ? "the external monitor is on the video controller in slot $" + slot
                                     : "a Macintosh II Video Card is fitted in slot $" + slot);
        }
    }
    void closeCardWindows() {
        for (CardWindow* w : cardWindows_) {
            w->close();
            w->deleteLater();
        }
        cardWindows_.clear();
    }
    void refreshCardWindows() {
        for (size_t i = 0; i < cardWindows_.size() && mac_; ++i)
            cardWindows_[i]->refresh(mac_->slotCardDisplay(i));
    }

    void buildMachine() {
        // the memory: the model's sizes, or anything with the override
        const size_t kRam = config_.effectiveRam();
        // a macintosh ii needs its video card: the slot $9 rom from settings
        std::vector<uint8_t> card;
        unsigned cardSlot = 0x9;
        // the display card as the only screen replaces slot $9's card
        const bool cardReplacesSlot9 = config_.displayCardIsScreen() && config_.videoCardInSlot9();
        if (cardReplacesSlot9) {
            Log::info("machine", "the HappyMac Display Card (experimental) is the screen - "
                                 "the video card in slot $9 is left out");
        } else if (!profile_.videoOnLogicBoard || profile_.videoRomOnLogicBoard ||
            profile_.powerManagerRom || profile_.egretRom) {
            const QString path = config_.declarationRomPath();
            if (path.isEmpty()) {
                Log::info("machine",
                          profile_.powerManagerRom
                              ? "no Power Manager microcode chosen - the machine "
                                "cannot power on"
                          : profile_.egretRom
                              ? "no Egret firmware chosen, the machine cannot power on"
                              : "no video card ROM chosen, the machine may not show any picture.");
            } else if (auto image = RomImage::load(path.toStdString())) {
                card = image->bytes();
            } else {
                Log::info("machine",
                          profile_.powerManagerRom
                              ? "the Power Manager microcode could not be read - "
                                "the machine cannot power on"
                          : profile_.egretRom
                              ? "the Egret firmware could not be read, the machine cannot power on, ensure you are using the appropriate ROM image."
                              : "no declaration ROM for the video card, the machine may not show any picture.");
            }
        }
        // what listens to the old machine goes before it does
        nubHost_.reset();
        // an experimental amount may fail here, and says so
        try {
            mac_ = createMachine(profile_.kind, *rom_, kRam,
                                 std::move(card), cardSlot, config_.effectiveVideoRam());
            retiredDisks_.clear();  // the machine that could reach them is gone
        } catch (const std::bad_alloc&) {
            mac_.reset();
            Log::info("machine", "could not allocate " +
                                     ramLabel(kRam).toStdString() + " of RAM");
            QMessageBox::warning(this, "HappyMac",
                                 QString("Not enough memory! (machine requires %1 for this machine). Lower the amount in Machine > Settings....")
                                     .arg(ramLabel(kRam)));
            return;
        }
        totalInstructions_ = 0;
        stopLimitReached_ = false;
        if (!mac_) {
            Log::info("machine", std::string("no implementation for ") +
                                     profile_.name);
            return;
        }
        // the portable sleeps until a key is pressed (GMFH ch. 2)
        if (profile_.powerManagerRom)
            Log::info("machine", "the Portable is asleep - press a key to "
                                 "wake it (it has no power switch)");
        // each disk on its bus; ids are shared
        if (mac_->scsiBus())
            for (int id = 0; id < MachineConfig::kScsiIds; ++id)
                if (auto& d = disks_[size_t(id)]) {
                    ScsiBus* bus = onExternalBus(id) ? mac_->scsiBusExternal() : mac_->scsiBus();
                    // power comes on with the machine's
                    d->setInstantReady(config_.instantDisks);
                    d->poweredOnAt(bus->seconds());
                    bus->attach(d.get());
                    if (!onExternalBus(id)) mac_->scsiDiskAttached(*d);
                }
        // the internal ide drive, fitted from its image before power-on
        ideSavedWrites_ = 0;
        idePath_.clear();
        if (profile_.internalIdeDrive && !config_.ideDisk.isEmpty()) {
            std::string why;
            if (auto image = DiskImage::load(config_.ideDisk.toStdString(), &why)) {
                ideFormat_ = image->format();
                const size_t blocks = image->blockCount();
                mac_->fitIdeDisk(image->take());
                idePath_ = config_.ideDisk;
                Log::info("ide", "Fitted " + QFileInfo(config_.ideDisk).fileName().toStdString() +
                                     ", " + std::to_string(blocks) + " blocks, in the IDE drive");
            } else {
                Log::info("ide", "Could not fit " + QFileInfo(config_.ideDisk).fileName().toStdString() +
                                     " - " + why);
                QMessageBox::warning(this, "HappyMac",
                                     QString("%1 could not be put in the IDE drive: %2.")
                                         .arg(shortPath(config_.ideDisk), QString::fromStdString(why)));
            }
        }
        // a bay drive on the internal bus; external on the external one
        if (mac_->scsiBus())
            for (size_t i = 0; i < cdroms_.size(); ++i) {
                ScsiCdRom& drive = *cdroms_[i];
                drive.attachClock(mac_->machine().scheduler(), mac_->machine().clock().masterRate());
                drive.reset();
                const bool external = !config_.inBay(config_.cdromDrives[i]) && mac_->scsiBusExternal();
                (external ? mac_->scsiBusExternal() : mac_->scsiBus())->attach(&drive);
            }
        // the drive keeps its written disk across a reset; extra drives fitted
        for (int b = 0; b < MachineConfig::kFloppyBays; ++b)
            mac_->fitFloppyBay(unsigned(b), config_.bayKind(b));
        for (size_t i = 0; i < floppies_.size(); ++i) {
            FloppyDrive* drive = driveAt(i);
            FloppySlot& f = floppies_[i];
            if (!drive) continue;
            if (f.gcr) drive->insert(GcrDisk(*f.gcr), f.readOnly);
            else if (f.mfm) drive->insert(MfmDisk(*f.mfm), f.readOnly);
            else if (f.twiggy) drive->insert(TwiggyDisk(*f.twiggy), f.readOnly);
        }
        loadParameterRam();
        applyStartupDevice();
        setClockFromHost();
        // the dock first, then the monitor, then the card windows
        fitDock();
        // the display card as the only screen: no monitor on built-in video
        if (config_.displayCardIsScreen()) mac_->connectMonitor(kMonitorNone);
        else if (const Monitor* m = config_.effectiveMonitor()) mac_->connectMonitor(*m);
        if (profile_.videoCardOption) mac_->fitVideoCard(config_.videoCard);
        mac_->showSlotCardAsDisplay(config_.displayCardIsScreen() ? config_.effectiveDisplayCardSlot() : 0);
        fitSlotCards();
        fitPdsCard();
        fitPanelDeclarationRom();
        connectEthernet();
        connectDebugger();
        mac_->fitFpuCard(config_.fpuCard);
        mac_->fitParityOption(profile_.parityOption && config_.parity);
        mac_->fitPagedMmu(profile_.pagedMmuOption && config_.pagedMmu);
        mac_->fitMc68Lc040(profile_.lc040Option && config_.lc040);
        mac_->setBrightnessSlider(uint8_t(config_.brightness));
        mac_->setPowerAdapter(config_.powerAdapter);
        mac_->connectScsiDiskAdapter(config_.scsiDiskAdapter);
        mac_->powerOn();
        // a supply that waits for its switch: the key held until it answers
        supplyWasOn_ = mac_->supplyOn();
        powerKeyHeld_ = !supplyWasOn_;
        if (powerKeyHeld_) mac_->powerKey(true);
        powerKeyUntil_ = mac_->machine().scheduler().now() +
            Tick(double(mac_->machine().clock().masterRate()) * MachineHost::kPowerKeyHoldSeconds);
        openSpeaker();
        // from the machine built, not a name
        cpuTick_ = mac_->machine().clock().ticksPerCycle(mac_->cpuClock());
        processorPace_ = ProcessorPace(
            cpuTick_, config_.effectiveProcessorMultiplier(),
            Tick(double(mac_->machine().clock().masterRate()) * ProcessorPace::kIoWindowSeconds));
        screen_->clear();
        overlayWasActive_ = true;
        frameAtLastReport_ = 0;

        char detail[192];
        std::snprintf(detail, sizeof detail,
                      "%s, %zu KB RAM, power on at PC $%06X",
                      profile_.name, kRam / 1024, unsigned(mac_->processorPc()));
        Log::info("machine", detail);


        // the screen and sound buffers, where the machine has them
        if (mac_->video() != nullptr && mac_->sound() != nullptr) {
            std::snprintf(detail, sizeof detail,
                          "Screen buffers at $%06X and $%06X, sound at $%06X",
                          mac_->video()->mainScreenBase(),
                          mac_->video()->alternateScreenBase(),
                          mac_->sound()->mainSoundBase());
        } else {
            const DisplayFrame frame = mac_->display();
            if (frame.valid())
                std::snprintf(detail, sizeof detail,
                              "Display %u by %u, %u bit(s) per pixel, %u "
                              "byte(s) per line",
                              frame.width, frame.height, frame.bitsPerPixel,
                              frame.bytesPerLine);
            else
                std::snprintf(detail, sizeof detail,
                              "No display: nothing in the slots, or a mode "
                              "that cannot be read out");
        }
        Log::debug("video", detail);
    }

    // the menu item asks first
    void resetRequested() {
        if (!confirmRestart("Restart the machine.")) return;
        resetMachine();
    }

    void resetMachine() {
        if (!rom_) return;
        // keep the written surfaces
        keepFloppySurfaces();
        // disks and pram survive the rebuild
        saveFloppiesIfWritten();
        saveDiskIfWritten();
        saveParameterRam();
        Log::info("machine", "Reset");
        // reset switches on a machine that switched itself off
        const bool wasRunning = timer_.isActive() || poweredOff_;
        poweredOff_ = false;
        screen_->setCaptured(false);
        stop();
        buildMachine();
        if (wasRunning) run();
        else updateActions();
    }

    void run() {
        if (!mac_) return;
        // switching on is a cold start: the board built again
        if (poweredOff_) {
            Log::info("machine", "Power on");
            resetMachine();
        }
        if (!timer_.isActive()) Log::info("machine", "Running");
        // time stopped is not machine time
        paceOriginTicks_ = mac_->machine().scheduler().now();
        pace_.start();
        speedTimer_.invalidate();
        stopping_ = Stopping::None;
        timer_.start();
        emulation_->setRunning(true);
        updateActions();
    }

    void stop() {
        if (timer_.isActive()) Log::info("machine", "Stopped");
        // the lock is held: no slice is under way, and none follows
        emulation_->setRunning(false);
        timer_.stop();
        updateActions();
    }

public:
    ~MainWindow() override { emulation_->quit(); }

    // the settings window's OK with a change made to the current settings
    void applySettingsChange(const std::function<void(MachineConfig&)>& change) {
        const MachineConfig before = config_;
        MachineConfig after = config_;
        change(after);
        applySettings(before, after, false);
    }
    const MachineConfig& settings() const { return config_; }
    // the menu's Reset without its question, for an instrument
    void resetWithoutAsking() { resetMachine(); }

protected:
    void closeEvent(QCloseEvent* event) override {
        // nothing more runs once the disks are written back
        emulation_->setRunning(false);
        timer_.stop();
        // last chance: write back disks and pram
        saveFloppiesIfWritten();
        saveDiskIfWritten();
        saveParameterRam();
        QMainWindow::closeEvent(event);
    }

private:
    // how far behind before the pacing clock gives up the time
    static Tick behindLimit(Tick masterRate) { return masterRate / 2; }

    // run until the video generator ends a frame, or until machine time
    // reaches until: a machine whose video is off has no frames
    unsigned long long runOneFrame(Tick until) {
        // the pointer input that arrived since the last frame, in order
        [[maybe_unused]] int sentX = 0, sentY = 0;  // for the mouse log
        for (const PointerQueue::Packet& p : pointer_.take()) {
            if (p.button) mac_->setMouseButton(p.down);
            else { mac_->moveMouse(p.dx, p.dy); sentX += p.dx; sentY += p.dy; }
        }
        // a stopped or reset-held processor lets time pass
        const unsigned long long ran = mac_->runFrame(
            processorPace_, cpuTick_ * 64, until,
            [](void* self, bool on) {
                return static_cast<MainWindow*>(self)->supplyWentOff(on);
            },
            this);
        return ran;
    }

    // the emulation thread's slice, under the lock; false when ahead of time
    bool emulateSlice() {
        if (!mac_) return false;
        // the last slice's sound goes to the host now, silence given late too
        if (AppleSoundChip* asc = mac_->soundChip()) asc->catchUp();
        speaker_.flush();
        microphone_.poll();
        auto& scheduler = mac_->machine().scheduler();

        // pace against the host clock; capped catch-up
        const Tick masterRate =
            static_cast<Tick>(mac_->machine().clock().masterRate());
        // turbo has no due time
        const Tick due = config_.turbo
            ? std::numeric_limits<Tick>::max()
            : paceOriginTicks_ +
                  masterRate * static_cast<Tick>(pace_.elapsed()) / 1000;
        if (scheduler.now() >= due) return false;

        // a slice bounded in host time, and ended when the window wants in
        // the cap is machine time, not frames
        unsigned long long steps = 0;
        const Tick sliceEnd = config_.turbo
            ? std::numeric_limits<Tick>::max()
            : scheduler.now() + masterRate / 2;
        QElapsedTimer inSlice;
        inSlice.start();
        while (scheduler.now() < due && scheduler.now() < sliceEnd) {
            // at most half a second of machine time a call, turbo too
            const Tick until = std::min({due, sliceEnd, scheduler.now() + masterRate / 2});
            const Tick before = scheduler.now();
            steps += runOneFrame(until);
            // instructions that took no time: a defect in the model, said once
            if (scheduler.now() == before && !mac_->processorHalted() && !supplyWentOff()) {
                if (!reportedStall_) {
                    reportedStall_ = true;
                    char detail[96];
                    std::snprintf(detail, sizeof detail,
                                  "Machine time stopped passing at PC $%08X; please report this",
                                  unsigned(mac_->processorPc()));
                    Log::info("machine", detail);
                }
                break;
            }
            if (mac_->processorHalted()) break;
            if (supplyWentOff()) break;
            if (inSlice.elapsed() >= kSliceMs) break;
            if (MachineLock::instance().guiWaiting()) break;
        }
        if (!config_.turbo && scheduler.now() + behindLimit(masterRate) < due) {
            // half a second behind: give the time up
            paceOriginTicks_ = scheduler.now();
            pace_.restart();
        }
        instructionsThisSecond_ += steps;
        totalInstructions_ += steps;
        stepsSinceFollowed_ += steps;

        // reasons to stop here; the window says why when it next follows
        if (supplyWentOff()) {
            stopping_ = Stopping::SwitchedOff;
        } else if (mac_->processorHalted()) {
            stopping_ = Stopping::Halted;
        } else if (config_.stopAfterInstructions && !stopLimitReached_ &&
                   totalInstructions_ >= config_.stopAfterInstructions) {
            // extra > stop after: checked each frame
            stopLimitReached_ = true;
            stopping_ = Stopping::Limit;
        }
        if (stopping_ != Stopping::None) emulation_->setRunning(false);
        return true;
    }

    // the window follows the machine: the screen, the menus, the status bar
    void followMachine() {
        if (!mac_) return;
        auto& scheduler = mac_->machine().scheduler();
        const unsigned long long steps = std::exchange(stepsSinceFollowed_, 0);
        const Stopping stopping = std::exchange(stopping_, Stopping::None);
        // the system can eject a disk itself: the menu follows
        for (size_t i = 0; i < floppies_.size(); ++i) {
            FloppyDrive* drive = driveAt(i);
            FloppySlot& f = floppies_[i];
            const bool inserted = drive && drive->diskInserted();
            if (inserted == f.wasInserted) continue;
            f.wasInserted = inserted;
            if (!inserted && drive) {
                // written back, as for an eject from the menu
                Log::info("floppy", "Ejected by the machine from the " +
                                        driveName(i).toLower().toStdString());
                releaseFloppy(i);
                rememberFloppy(i, QString());
            }
            updateActions();
        }

        // the machine switched its own supply off
        if (stopping == Stopping::SwitchedOff) {
            switchedOff();
            return;
        }

        // drawn when a frame has ended since last time
        if (mac_->frameCount() != frameAtLastDraw_) {
            frameAtLastDraw_ = mac_->frameCount();
            screen_->refresh(mac_->display());
            refreshCardWindows();
        }

        if (stopping == Stopping::Limit) {
            stop();
            Log::info("machine", "Stopped after " + std::to_string(totalInstructions_) +
                                     " instructions (Extra > Stop after)");
        }

        // the speed measured over a whole second
        if (!speedTimer_.isValid()) {
            speedTimer_.start();
            ticksAtLastReport_ = scheduler.now();
        }
        if (speedTimer_.elapsed() >= 1000) {
            const double wall = double(speedTimer_.elapsed()) / 1000.0;
            [[maybe_unused]] const double perSecond = double(instructionsThisSecond_) / wall;
            const double machineSeconds =
                double(scheduler.now() - ticksAtLastReport_) /
                double(mac_->machine().clock().masterRate());
            const double fps =
                double(mac_->frameCount() - frameAtLastSpeedReport_) /
                wall;
            frameAtLastSpeedReport_ = mac_->frameCount();
            updateSoundStatus();
            // the instruction rate is kept, not shown
            (void)formatRate;
            // "47.7 fps - 0.72x", or "fps - x @ Nx speed" with the faster processor
            if (processorPace_.multiplier() > 1)
                speedStatus_->setText(
                    QString(config_.turbo ? "%1 fps - %2 @ %3x speed (Turbo)"
                                          : "%1 fps - %2 @ %3x speed")
                        .arg(fps, 0, 'f', 1)
                        .arg(machineSeconds / wall, 0, 'f', 2)
                        .arg(processorPace_.multiplier()));
            else
                speedStatus_->setText(
                    QString(config_.turbo ? "%1 fps - %2x (Turbo)" : "%1 fps - %2x")
                        .arg(fps, 0, 'f', 1)
                        .arg(machineSeconds / wall, 0, 'f', 2));
            instructionsThisSecond_ = 0;
            ticksAtLastReport_ = scheduler.now();
            speedTimer_.restart();
        }

        // the overlay changing is worth one line
        const bool overlay =
            mac_->machine().decoder().mode() == MapMode::Overlay;
        if (overlay != overlayWasActive_) {
            overlayWasActive_ = overlay;
            Log::info("machine", overlay ? "Address map: ROM overlay"
                                         : "Address map: normal, overlay cleared");
        }

        // per-frame output is throttled
        static Log::Throttle progress;
        if (Log::debugEnabled() && progress.ready(1000)) {
            char detail[192];
            std::snprintf(detail, sizeof detail,
                          "PC $%06X, %llu frames (%llu since last report), "
                          "%llu instructions since the window last looked",
                          unsigned(mac_->processorPc()), mac_->frameCount(),
                          mac_->frameCount() - frameAtLastReport_, steps);
            frameAtLastReport_ = mac_->frameCount();
            Log::debug("machine", detail);
        }

        // a halted processor is stopped, as on hardware
        if (mac_->processorHalted()) {
            char detail[256];
            const std::string why = mac_->stopReason();
            if (why.empty())
                std::snprintf(detail, sizeof detail, "Halted by a double bus fault at PC $%06X",
                              unsigned(mac_->processorPc()));
            else
                std::snprintf(detail, sizeof detail, "Stopped at PC $%08X: %s",
                              unsigned(mac_->processorPc()), why.c_str());
            Log::info("machine", detail);
            stop();
            // a stuck machine must not keep the pointer
            screen_->setCaptured(false);
            updateInputStatus();
        } else if (mac_->m68k() && mac_->m68k()->stopped()) {
            Log::debug("machine", "Processor is stopped, waiting for an interrupt");
        }
    }

    // whether the supply has gone from on to off
    bool supplyWentOff() { return supplyWentOff(mac_->supplyOn()); }
    bool supplyWentOff(bool on) {
        // a menu press is let go after a person's press
        if (powerButtonUntil_ && mac_->machine().scheduler().now() >= powerButtonUntil_) {
            powerButtonUntil_ = 0;
            mac_->powerKey(false);
        }
        if (frontPanelUntil_ && mac_->machine().scheduler().now() >= frontPanelUntil_) {
            frontPanelUntil_ = 0;
            mac_->frontPanelButton(frontPanelPressed_, false);
        }
        // let go once the supply answers or a second passes
        if (powerKeyHeld_ && (on || mac_->machine().scheduler().now() >= powerKeyUntil_)) {
            powerKeyHeld_ = false;
            mac_->powerKey(false);
        }
        // the duo's rear button may drop the supply; waited on as at power-on
        if (frontPanelUntil_ && !on) supplyWasOn_ = false;
        if (on) supplyWasOn_ = true;
        return supplyWasOn_ && !on && !mac_->asleep();
    }

    // the supply is off: save what it wrote, darken the screen
    void switchedOff() {
        saveFloppiesIfWritten();
        saveDiskIfWritten();
        saveParameterRam();
        Log::info("machine", "The machine switched its power off");
        poweredOff_ = true;
        stop();
        screen_->clear(ScreenWidget::Notice::PoweredOff);
        for (CardWindow* w : cardWindows_) w->off();
        screen_->setCaptured(false);
        updateInputStatus();
        speedStatus_->setText("Off");
        // close the window on shut down, queued
        if (config_.closeOnShutDown)
            QMetaObject::invokeMethod(this, &QWidget::close, Qt::QueuedConnection);
    }

    // "5.2M instructions/s"
    static QString formatRate(double perSecond) {
        if (perSecond >= 1e6)
            return QString("%1M instructions/s")
                .arg(perSecond / 1e6, 0, 'f', perSecond >= 1e7 ? 0 : 1);
        if (perSecond >= 1e3)
            return QString("%1K instructions/s").arg(perSecond / 1e3, 0, 'f', 0);
        return QString("%1 instructions/s").arg(perSecond, 0, 'f', 0);
    }

    ScreenWidget* screen_ = nullptr;
    std::vector<CardWindow*> cardWindows_;
    QAction* showCardsAction_ = nullptr;
    QLabel* inputStatus_ = nullptr;
    // which halt ending shows, or -1 while running
    int haltEnding_ = -1;
    QLabel* speedStatus_ = nullptr;
    QLabel* soundStatus_ = nullptr;
    QElapsedTimer speedTimer_;
    unsigned long long instructionsThisSecond_ = 0;
    QAction* runAction_ = nullptr;
    QAction* stopAction_ = nullptr;
    QAction* resetAction_ = nullptr;
    // where the pacing clock was last synchronised
    QElapsedTimer pace_;
    Tick paceOriginTicks_ = 0;
    Tick ticksAtLastReport_ = 0;
    unsigned long long frameAtLastSpeedReport_ = 0;
    QMenu* detachMenu_ = nullptr;
    QTimer timer_;
    std::optional<RomImage> rom_;
    std::unique_ptr<MachineHost> mac_;
    // the debugger host on its modem port; goes before the machine
    std::unique_ptr<NubHost> nubHost_;
    // which keys the machine believes are down
    std::vector<uint8_t> heldKeys_;
    // whether the machine's caps lock is down
    bool capsLockDown_ = false;
    Speaker speaker_;
    QAction* muteAction_ = nullptr;
    Microphone microphone_;
    QAction* microphoneAction_ = nullptr;
    // disks outlive the machine: a reset does not unplug them
    std::array<std::unique_ptr<ScsiDisk>, MachineConfig::kScsiIds> disks_;
    // the ide image, its container, and the last write count saved
    QString idePath_;
    DiskImage::Format ideFormat_ = DiskImage::Format::Raw;
    unsigned long long ideSavedWrites_ = 0;
    // the bay ide module's image, container, and write count
    QString bayPath_;
    DiskImage::Format bayFormat_ = DiskImage::Format::Raw;
    unsigned long long baySavedWrites_ = 0;
    // drives detached while running, kept until the machine is gone
    std::vector<std::unique_ptr<ScsiDisk>> retiredDisks_;
    // the cd-rom drives, one each of the settings'; they outlive resets
    std::vector<std::unique_ptr<ScsiCdRom>> cdroms_;
    std::unique_ptr<CdBayAudio> cdBay_;
    std::vector<QAction*> cdEjects_;  // eject disc, a drive each
    // the view menu's scale items
    std::vector<QAction*> scaleActions_;
    QAction* nearestAction_ = nullptr;
    QAction* linearAction_ = nullptr;
    QAction* fullScreenAction_ = nullptr;
    double windowedScale_ = 1.0;
    bool fittedOnShow_ = false;
    MachineProfile profile_ = profileFor(MachineKind::PowerMacintosh6100);
    QMenu* mediaMenu_ = nullptr;
    QMenu* toolsMenu_ = nullptr;
    QAction* turboAction_ = nullptr;
    // the screen's pointer input, for the emulation thread
    PointerQueue pointer_;
    // this machine: its folder and its settings
    MachineConfig config_;
    QPointer<ConsoleWindow> console_;
    unsigned long long totalInstructions_ = 0;
    bool stopLimitReached_ = false;
    // the machine switched itself off and is not on again
    bool poweredOff_ = false;
    // the supply has been on since the board was built
    bool supplyWasOn_ = false;
    // the power key is held for a supply that waits for it
    bool powerKeyHeld_ = false;
    Tick powerKeyUntil_ = 0;
    Tick powerButtonUntil_ = 0;
    QMenu* frontPanelMenu_ = nullptr;
    std::vector<std::string> frontPanelButtons_;
    unsigned frontPanelPressed_ = 0;
    Tick frontPanelUntil_ = 0;
    QAction* powerButtonAction_ = nullptr;
    // one floppy drive as the window serves it: the disk, its source, its tab
    struct FloppySlot {
        QString path;
        std::unique_ptr<GcrDisk> gcr;
        std::unique_ptr<MfmDisk> mfm;
        // a twiggy disk, for a twiggy drive
        std::unique_ptr<TwiggyDisk> twiggy;
        bool readOnly = false;
        bool wasInserted = false;
        QAction* create = nullptr;
        QAction* insert = nullptr;
        QAction* eject = nullptr;
        QAction* lock = nullptr;
    };
    std::array<FloppySlot, 1 + MachineConfig::kFloppyBays> floppies_;
    std::array<QString, MachineConfig::kScsiIds> diskPaths_;
    Tick cpuTick_ = 1;
    // each instruction's cost
    ProcessorPace processorPace_{1, 1};
    bool overlayWasActive_ = true;
    unsigned long long frameAtLastReport_ = 0;

    // --- the emulation thread ---
    // a slice's host time; the window waits at most about this long for the lock
    static constexpr qint64 kSliceMs = 4;
    // how often the window follows the machine
    static constexpr int kFollowMs = 8;
    // why the thread stopped running, for the window to act on
    enum class Stopping { None, SwitchedOff, Halted, Limit };
    Stopping stopping_ = Stopping::None;
    // a stall of machine time, reported once a session
    bool reportedStall_ = false;
    unsigned long long stepsSinceFollowed_ = 0;
    unsigned long long frameAtLastDraw_ = ~0ull;
    // last: stopped before anything it uses goes
    std::unique_ptr<EmulationThread> emulation_;
};

// --debug from the command line; extra > debug cannot undo it
bool& commandLineDebug() {
    static bool on = false;
    return on;
}

}  // namespace

// two programs in one: the manager, or with --machine-dir a machine
// --machine-dir FOLDER, --console, --debug, --browse-disk FILE
int main(int argc, char** argv) {
    QString machineDir;
    bool console = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--debug") == 0) commandLineDebug() = true;
        else if (std::strcmp(argv[i], "--console") == 0) console = true;
        else if (std::strcmp(argv[i], "--machine-dir") == 0 && i + 1 < argc)
            machineDir = QString::fromLocal8Bit(argv[++i]);
    }
    Log::debugEnabled() = commandLineDebug();
    installLogBook();
    if (console) LogBook::instance().echo = attachHostConsole();

    LockingApplication app(argc, argv);
    // the program's icon, compiled in
    app.setWindowIcon(QIcon(":/happymac_icon.ico"));
    Log::info("happymac", std::string(happymac::versionString()) + ", compiled " +
                              HAPPYMAC_BUILD_TIMESTAMP);
    if (Log::debugEnabled())
        Log::info("happymac", "Debug logging on");
    applyTheme();

    // the one machine lives beside the program, with everything it writes
    machineDir = QCoreApplication::applicationDirPath();
    {
        QFile probe(machineDir + "/.happymac-write-test");
        const bool writable = probe.open(QIODevice::WriteOnly);
        if (writable) {
            probe.close();
            probe.remove();
        } else {
            QMessageBox::critical(
                nullptr, "HappyMac",
                QString("HappyMac keeps its settings, parameter RAM and screenshots in its own "
                        "folder, but it cannot write to %1.\n\nPlease move the HappyMac folder "
                        "somewhere you can write to, such as your Documents folder, and open it "
                        "from there.")
                    .arg(QDir::toNativeSeparators(machineDir)));
            return 1;
        }
    }
    // the first launch: the settings made, the welcome shown
    if (!MachineConfig::exists(machineDir)) {
        MachineConfig fresh;
        fresh.folder = machineDir;
        fresh.name = QString::fromLatin1(fresh.profile().name);
        QString why;
        if (!fresh.save(&why)) {
            QMessageBox::critical(nullptr, "HappyMac",
                                  QString("The settings could not be created: %1.").arg(why));
            return 1;
        }
    }

    MachineConfig config;
    QString why;
    if (!config.load(machineDir, &why)) {
        QMessageBox::critical(nullptr, "HappyMac",
                              QString("This machine cannot be opened: %1.").arg(why));
        return 1;
    }
    // one process per machine folder, held by the lock
    QLockFile lock(config.lockPath());
    lock.setStaleLockTime(0);
    if (!lock.tryLock(0)) {
        QMessageBox::information(nullptr, "HappyMac",
                                 QString("%1 is already running.").arg(config.name));
        return 0;
    }
    if (config.debugLogging) Log::debugEnabled() = true;
    Log::info("happymac", "Machine " + config.name.toStdString() + " in " +
                              QDir::toNativeSeparators(config.folder).toStdString());

    MainWindow window(config);
    window.show();
    const int result = app.exec();
    Log::info("happymac", "Exit");
    Log::flush();
    return result;
}
