// new_floppy_dialog.hpp - make a blank floppy image
// references: none (host-side)

#pragma once

// a blank raw image of a size the drive can read; formatting is the guest's

#include <QDialog>
#include <QDialogButtonBox>
#include <QCheckBox>
#include <QComboBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QVBoxLayout>

#include <string>
#include <vector>

#include "happymac/media/floppy_media.hpp"
#include "happymac/core/log.hpp"

#include "frontend_common.hpp"
#include "emulation_thread.hpp"

namespace {

// make a disk; its path, or empty if cancelled or failed
inline QString newFloppyDisk(QWidget* parent, const QString& drive,
                             const std::vector<happymac::FloppyMedium>& media) {
    if (media.empty()) return {};

    QDialog dialog(parent);
    dialog.setWindowTitle("New Floppy Disk");
    dialog.setMinimumWidth(460);
    auto* v = new QVBoxLayout(&dialog);

    if (!drive.isEmpty()) {
        auto* which = new QLabel(QString("Create a new floppy for the %1.").arg(drive.toLower()), &dialog);
        v->addWidget(which);
    }
    auto* form = new QFormLayout;
    auto* type = new QComboBox(&dialog);
    for (happymac::FloppyMedium m : media)
        type->addItem(happymac::floppyMediumName(m), int(m));
    form->addRow("Disk type:", type);

    auto* row = new QHBoxLayout;
    auto* file = new QLineEdit(&dialog);
    auto* browse = new QPushButton("Browse...", &dialog);
    row->addWidget(file, 1);
    row->addWidget(browse);
    form->addRow("File:", row);
    // the container: raw sectors, disk copy 4.2, or never formatted
    enum Kind { kRaw, kDiskCopy, kUnformatted };
    auto* kind = new QComboBox(&dialog);
    form->addRow("Image:", kind);
    v->addLayout(form);
    auto fitKinds = [type, kind] {
        const auto m = static_cast<happymac::FloppyMedium>(type->currentData().toInt());
        const int was = kind->currentData().isValid() ? kind->currentData().toInt() : kRaw;
        kind->clear();
        kind->addItem("Raw image (.img)", int(kRaw));
        if (happymac::floppyMediumHasDiskCopy(m))
            kind->addItem("Disk Copy 4.2 (.image)", int(kDiskCopy));
        if (happymac::floppyMediumUnformattable(m))
            kind->addItem("Unformatted, as a disk new from the box (.moof)", int(kUnformatted));
        const int at = kind->findData(was);
        kind->setCurrentIndex(at < 0 ? 0 : at);
    };
    fitKinds();
    QObject::connect(type, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog,
                     fitKinds);
    auto extension = [kind] {
        switch (kind->currentData().toInt()) {
            case kDiskCopy: return QString(".image");
            case kUnformatted: return QString(".moof");
            default: return QString(".img");
        }
    };

    auto* note = new QLabel(
        "Don't forget to initialize the disk before using it!",
        &dialog);
    note->setWordWrap(true);
    {
        QFont f = note->font();
        f.setPointSizeF(f.pointSizeF() * 0.9);
        note->setFont(f);
    }
    v->addWidget(note);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel,
                                         Qt::Horizontal, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText("Create");
    buttons->button(QDialogButtonBox::Ok)->setEnabled(false);
    v->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    QObject::connect(file, &QLineEdit::textChanged, &dialog, [buttons](const QString& t) {
        buttons->button(QDialogButtonBox::Ok)->setEnabled(!t.trimmed().isEmpty());
    });
    // an existing file is asked about once, below
    QObject::connect(browse, &QPushButton::clicked, &dialog, [&] {
        const QString ext = extension();
        const QString start = file->text().isEmpty()
                                  ? lastDirectory("floppy") + "/Untitled" + ext
                                  : file->text();
        const QString filter = QString("Floppy disk image (*%1);;All files (*)").arg(ext);
        const QString path = whileMachineRuns([&] { return QFileDialog::getSaveFileName(
            &dialog, "New floppy disk image", start, filter, nullptr,
            QFileDialog::DontConfirmOverwrite); });
        if (!path.isEmpty()) file->setText(QDir::toNativeSeparators(path));
    });

    if (dialog.exec() != QDialog::Accepted) return {};

    QString path = QDir::fromNativeSeparators(file->text().trimmed());
    const int chosen = kind->currentData().toInt();
    const bool blank = chosen == kUnformatted;
    // a bare name gets the kind's extension
    if (QFileInfo(path).suffix().isEmpty()) path += extension();
    const auto medium = static_cast<happymac::FloppyMedium>(type->currentData().toInt());

    if (QFileInfo::exists(path)) {
        const auto answer = QMessageBox::question(
            parent, "New Floppy Disk",
            QString("%1 already exists. Replace it with a blank disk?")
                .arg(QFileInfo(path).fileName()),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (answer != QMessageBox::Yes) return {};
        if (!QFile::remove(path)) {
            QMessageBox::warning(parent, "HappyMac",
                                 QString("%1 could not be replaced.").arg(QFileInfo(path).fileName()));
            return {};
        }
    }

    std::string why;
    bool made = false;
    if (chosen == kUnformatted)
        made = happymac::createUnformattedFloppy(path.toStdString(), medium, &why);
    else if (chosen == kDiskCopy)
        made = happymac::createDiskCopyFloppy(path.toStdString(), medium,
                                              QFileInfo(path).completeBaseName().toStdString(), &why);
    else
        made = happymac::createBlankFloppy(path.toStdString(), medium, &why);
    if (!made) {
        Log::info("floppy", "Could not create " + QFileInfo(path).fileName().toStdString() +
                                " - " + why);
        QMessageBox::warning(parent, "HappyMac",
                             QString("%1 could not be created: %2.")
                                 .arg(QFileInfo(path).fileName(), QString::fromStdString(why)));
        return {};
    }
    rememberDirectory("floppy", path);
    Log::info("floppy", std::string("Created ") + QFileInfo(path).fileName().toStdString() +
                            ", " + happymac::floppyMediumName(medium) + ", " +
                            std::to_string(QFileInfo(path).size()) + " bytes" + (blank ? ", unformatted" : ""));
    return QDir::toNativeSeparators(path);
}

}  // namespace
