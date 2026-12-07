// console_window.hpp - tools > console, the program's log window
// references: none (host-side)

#pragma once

// the log, kept in memory and shown on demand; log.hpp's budget still applies

#include <QAction>
#include <QActionGroup>
#include <QCloseEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QStatusBar>
#include <QStringList>
#include <QTextStream>
#include <QCoreApplication>
#include <QThread>

#include <cstdio>
#include <algorithm>
#include <functional>
#include <string>

#include "happymac/core/log.hpp"

#include "emulation_thread.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace {

// every log line so far, oldest first, capped
class LogBook {
public:
    static constexpr int kMaxLines = 50000;

    static LogBook& instance() {
        static LogBook book;
        return book;
    }

    void append(const QString& line) {
        lines_.append(line);
        if (lines_.size() > kMaxLines) lines_.removeFirst();
        if (listener_) listener_(line);
    }
    const QStringList& lines() const { return lines_; }
    void setListener(std::function<void(const QString&)> l) {
        listener_ = std::move(l);
    }

    // whether a host console is attached, to echo lines to
    bool echo = false;

private:
    QStringList lines_;
    std::function<void(const QString&)> listener_;
};

// what the debugger host heard from the guest, and whether it is stopped
class DebugBook {
public:
    static constexpr int kMaxLines = 20000;

    static DebugBook& instance() {
        static DebugBook book;
        return book;
    }

    void append(const QString& line) {
        lines_.append(line);
        if (lines_.size() > kMaxLines) lines_.removeFirst();
        if (listener_) listener_(line);
    }
    void clear() { lines_.clear(); }
    const QStringList& lines() const { return lines_; }
    void setStopped(bool on) {
        stopped_ = on;
        if (stoppedListener_) stoppedListener_(on);
    }
    bool stopped() const { return stopped_; }
    void setListener(std::function<void(const QString&)> l) { listener_ = std::move(l); }
    void setStoppedListener(std::function<void(bool)> l) { stoppedListener_ = std::move(l); }

    // from the emulation thread: joins the book on the gui thread
    static void post(std::function<void()> f) {
        QCoreApplication* app = QCoreApplication::instance();
        if (!app) return;
        QMetaObject::invokeMethod(app, std::move(f), Qt::QueuedConnection);
    }

private:
    QStringList lines_;
    bool stopped_ = false;
    std::function<void(const QString&)> listener_;
    std::function<void(bool)> stoppedListener_;
};

// route the log into the book, and to a host console if any
inline void installLogBook() {
    happymac::Log::sink() = [](const std::string& line) {
        LogBook& book = LogBook::instance();
        if (book.echo) {
            std::printf("%s\n", line.c_str());
            std::fflush(stdout);
        }
        // a line from the emulation thread joins the book on the gui thread
        QCoreApplication* app = QCoreApplication::instance();
        if (app && QThread::currentThread() != app->thread()) {
            QMetaObject::invokeMethod(app, [text = QString::fromStdString(line)] {
                LogBook::instance().append(text);
            }, Qt::QueuedConnection);
            return;
        }
        book.append(QString::fromStdString(line));
    };
}

// --console: attach the parent's console, or open a new one
inline bool attachHostConsole() {
#ifdef _WIN32
    if (!AttachConsole(ATTACH_PARENT_PROCESS) && !AllocConsole()) return false;
    std::FILE* ignored = nullptr;
    freopen_s(&ignored, "CONOUT$", "w", stdout);
    freopen_s(&ignored, "CONOUT$", "w", stderr);
    return true;
#else
    return true;  // elsewhere stdout is already where it was started from
#endif
}

class ConsoleWindow : public QMainWindow {
public:
    explicit ConsoleWindow(const QString& machineName, QWidget* parent = nullptr)
        : QMainWindow(parent, Qt::Window), machineName_(machineName) {
        setWindowTitle(QString("Console - %1").arg(machineName));
        text_ = new QPlainTextEdit(this);
        text_->setReadOnly(true);
        // wrapped, so one long line does not scroll the view sideways
        text_->setLineWrapMode(QPlainTextEdit::WidgetWidth);
        text_->setMaximumBlockCount(LogBook::kMaxLines);
        text_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        pages_ = new QStackedWidget(this);
        pages_->addWidget(text_);
        pages_->addWidget(buildDebuggerPage());
        setCentralWidget(pages_);

        auto* file = menuBar()->addMenu("&File");
        auto* save = file->addAction("&Save Log...");
        save->setShortcut(QKeySequence::Save);
        connect(save, &QAction::triggered, this, &ConsoleWindow::saveLog);
        file->addSeparator();
        auto* close = file->addAction("&Close");
        close->setShortcut(QKeySequence::Close);
        connect(close, &QAction::triggered, this, &QWidget::close);

        // view: the log, or what the guest's debugger nub says
        auto* view = menuBar()->addMenu("&View");
        auto* views = new QActionGroup(view);
        logView_ = view->addAction("&Log");
        logView_->setShortcut(QKeySequence("Ctrl+1"));
        debuggerView_ = view->addAction("&Debugger");
        debuggerView_->setShortcut(QKeySequence("Ctrl+2"));
        for (QAction* a : {logView_, debuggerView_}) {
            a->setCheckable(true);
            views->addAction(a);
        }
        logView_->setChecked(true);
        connect(logView_, &QAction::triggered, this, [this] { showPage(0); });
        connect(debuggerView_, &QAction::triggered, this, [this] { showPage(1); });
        view->addSeparator();
        connected_ = view->addAction("Debugger on the &Modem Port");
        connected_->setCheckable(true);
        connect(connected_, &QAction::triggered, this, [this](bool on) {
            if (connect_) connect_(on);
        });

        // filter: one "[kind]" of line at a time, gathered when the menu opens
        filterMenu_ = menuBar()->addMenu("F&ilter");
        connect(filterMenu_, &QMenu::aboutToShow, this, &ConsoleWindow::buildFilterMenu);
        filterLabel_ = new QLabel(this);
        statusBar()->addWidget(filterLabel_);

        LogBook::instance().setListener([this](const QString& line) {
            if (matches(line)) text_->appendPlainText(line);
        });
        DebugBook::instance().setListener([this](const QString& line) {
            debugText_->appendPlainText(line);
        });
        // the log stays the view; a stop only readies the prompt
        DebugBook::instance().setStoppedListener([this](bool on) { showPrompt(on); });
        showLines();
        showDebugLines();
        resize(760, 420);
    }

    ~ConsoleWindow() override {
        LogBook::instance().setListener(nullptr);
        DebugBook::instance().setListener(nullptr);
        DebugBook::instance().setStoppedListener(nullptr);
    }

    // a command typed at the prompt; the answer is shown under it
    void setDebuggerCommand(std::function<QString(const QString&)> f) { command_ = std::move(f); }
    // the modem port's debugger switched on or off
    void setDebuggerConnect(std::function<void(bool)> f) { connect_ = std::move(f); }
    void setDebuggerConnected(bool on) { connected_->setChecked(on); }

private:
    QWidget* buildDebuggerPage() {
        auto* page = new QWidget(this);
        auto* layout = new QVBoxLayout(page);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->setSpacing(2);
        debugText_ = new QPlainTextEdit(page);
        debugText_->setReadOnly(true);
        debugText_->setLineWrapMode(QPlainTextEdit::WidgetWidth);
        debugText_->setMaximumBlockCount(DebugBook::kMaxLines);
        debugText_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        layout->addWidget(debugText_, 1);
        auto* row = new QHBoxLayout();
        row->setContentsMargins(4, 0, 4, 4);
        promptLabel_ = new QLabel("0:000>", page);
        promptLabel_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        prompt_ = new QLineEdit(page);
        prompt_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
        row->addWidget(promptLabel_);
        row->addWidget(prompt_, 1);
        layout->addLayout(row);
        connect(prompt_, &QLineEdit::returnPressed, this, &ConsoleWindow::enterCommand);
        showPrompt(DebugBook::instance().stopped());
        return page;
    }

    void showPage(int index) {
        pages_->setCurrentIndex(index);
        filterLabel_->setVisible(index == 0);
        filterMenu_->menuAction()->setVisible(index == 0);
        if (index == 1 && prompt_->isEnabled()) prompt_->setFocus();
    }

    // the prompt answers while the guest is stopped; "?" works at any time
    void showPrompt(bool stopped) {
        promptLabel_->setText(stopped ? "0:000>" : "*BUSY*");
        prompt_->setPlaceholderText(stopped ? "g to go on, ? for help" : "running - ? for help");
        if (stopped && pages_ && pages_->currentIndex() == 1) prompt_->setFocus();
    }

    void showDebugLines() {
        debugText_->setPlainText(DebugBook::instance().lines().join("\n"));
        debugText_->moveCursor(QTextCursor::End);
    }

    void enterCommand() {
        const QString typed = prompt_->text().trimmed();
        prompt_->clear();
        if (typed.isEmpty()) return;
        DebugBook& book = DebugBook::instance();
        book.append(QString("%1 %2").arg(promptLabel_->text(), typed));
        if (typed == ".cls") {
            book.clear();
            showDebugLines();
            return;
        }
        if (typed == "?" || typed == "help" || typed == ".help") {
            book.append("Commands:\n"
                        "  g      go on\n"
                        "  .cls   clear this window\n"
                        "  ?      this list");
            return;
        }
        const QString answer = command_ ? command_(typed) : QString("No machine.");
        if (!answer.isEmpty()) book.append(answer);
    }

    QStackedWidget* pages_ = nullptr;
    QPlainTextEdit* debugText_ = nullptr;
    QLabel* promptLabel_ = nullptr;
    QLineEdit* prompt_ = nullptr;
    QAction* logView_ = nullptr;
    QAction* debuggerView_ = nullptr;
    QAction* connected_ = nullptr;
    std::function<QString(const QString&)> command_;
    std::function<void(bool)> connect_;

    // "[scsi]" from "[scsi] Disk at ID 0 ...", or empty
    static QString kindOf(const QString& line) {
        if (!line.startsWith('[')) return QString();
        const int end = line.indexOf(']');
        return end > 1 ? line.left(end + 1) : QString();
    }

    bool matches(const QString& line) const {
        return filter_.isEmpty() || kindOf(line) == filter_;
    }

    void showLines() {
        QStringList shown;
        for (const QString& line : LogBook::instance().lines())
            if (matches(line)) shown << line;
        text_->setPlainText(shown.join("\n"));
        text_->moveCursor(QTextCursor::End);
        filterLabel_->setText(QString("Filtered by: %1")
                                  .arg(filter_.isEmpty() ? QString("All") : filter_));
    }

    void buildFilterMenu() {
        filterMenu_->clear();
        QStringList kinds;
        for (const QString& line : LogBook::instance().lines()) {
            const QString k = kindOf(line);
            if (!k.isEmpty() && !kinds.contains(k)) kinds << k;
        }
        if (!filter_.isEmpty() && !kinds.contains(filter_)) kinds << filter_;
        std::sort(kinds.begin(), kinds.end());
        auto* group = new QActionGroup(filterMenu_);
        auto add = [&](const QString& label, const QString& kind) {
            QAction* a = filterMenu_->addAction(label);
            a->setCheckable(true);
            a->setChecked(kind == filter_);
            group->addAction(a);
            connect(a, &QAction::triggered, this, [this, kind] {
                filter_ = kind;
                showLines();
            });
        };
        add("&All", QString());
        filterMenu_->addSeparator();
        for (const QString& k : kinds) add(k, k);
    }

    void saveLog() {
        const QString path = whileMachineRuns([&] { return QFileDialog::getSaveFileName(
            this, "Save the log",
            QString("%1 log.txt").arg(machineName_),
            "Text files (*.txt);;All files (*)"); });
        if (path.isEmpty()) return;
        QFile out(path);
        if (!out.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QMessageBox::warning(this, "HappyMac",
                                 QString("%1 could not be written.")
                                     .arg(QFileInfo(path).fileName()));
            return;
        }
        QTextStream stream(&out);
        for (const QString& line : LogBook::instance().lines())
            stream << line << "\n";
        happymac::Log::info("console", "Saved the log to " +
                                           QFileInfo(path).fileName().toStdString());
    }

    QString machineName_;
    QPlainTextEdit* text_ = nullptr;
    QMenu* filterMenu_ = nullptr;
    QLabel* filterLabel_ = nullptr;
    QString filter_;  // "[kind]", or empty for every line
};

}  // namespace
