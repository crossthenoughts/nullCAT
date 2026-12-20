// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
// ============================================================
// TestAppSettingsDialog - the desktop app's Application Settings carries
// the host settings it owns on the PC: the control loop's CPU and the
// shaker cards. What a config holds loads into the dialog and comes back
// out of it through OK (as a user saves), and an edit made in the dialog
// lands in the config as host.json stores it. The dialog is built and
// driven but never shown.
//
//   ctest -R AppSettingsDialog
// ============================================================
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QSpinBox>
#include <QtTest>
#include "ApplicationSettingsDialog.h"
#include "Config.h"
#include "PlatformRT.h"

class TestAppSettingsDialog : public QObject
{
    Q_OBJECT

    // Press OK as a user does: the fields go into the config, then accept.
    static AppConfig pressOk(ApplicationSettingsDialog& dlg)
    {
        for (QPushButton* b : dlg.findChildren<QPushButton*>())
            if (b->text() == "OK") { b->click(); break; }
        return dlg.getConfig();
    }
    template <class W> static W* field(ApplicationSettingsDialog& dlg, const char* name)
    {
        W* w = dlg.findChild<W*>(name);
        if (!w) qFatal("no field %s", name);
        return w;
    }

private slots:
    // Two cards (one the list does not have: typed in, kept as typed), the
    // loop unpinned on a chosen CPU: everything comes back as it went in.
    void loopCpuAndTwoCards_roundTrip()
    {
        const int cpu = std::min(2, PlatformRT::logicalCpuCount() - 1);
        AppConfig c;
        c.rtPinCore = false; c.rtCore = cpu;
        c.shakersEnabled = true;
        c.audioDevice = "null"; c.audioChannels = 2;
        c.audioDevices = { { "null", 2 }, { "A card that is not plugged in", 4 } };
        ApplicationSettingsDialog dlg(c);
        QVERIFY(dlg.result() == QDialog::Rejected);   // not yet accepted
        const AppConfig out = pressOk(dlg);
        QCOMPARE(dlg.result(), int(QDialog::Accepted));
        QCOMPARE(out.rtPinCore, false);
        QCOMPARE(out.rtCore, cpu);
        QCOMPARE(out.shakersEnabled, true);
        QCOMPARE(static_cast<int>(out.audioDevices.size()), 2);
        QCOMPARE(out.audioDevices[0].device, std::string("null"));
        QCOMPARE(out.audioDevices[0].channels, 2);
        QCOMPARE(out.audioDevices[1].device, std::string("A card that is not plugged in"));
        QCOMPARE(out.audioDevices[1].channels, 4);
        QCOMPARE(out.audioDevice, std::string("null"));   // the first card mirrored
        QCOMPARE(out.audioChannels, 2);
    }

    // "No hardware" (null) is the first card's alone: the second card's
    // list does not offer it, and typed there it is refused (OK greyed,
    // the dialog not accepted): as a second card it takes shaker numbers
    // and plays nothing. Breaks with the item back on both lists, or the
    // check gone from validateFields.
    void noHardware_firstCardOnly()
    {
        AppConfig c;
        c.shakersEnabled = true;
        c.audioDevices = { { "null", 2 }, { "A second card", 2 } };
        ApplicationSettingsDialog dlg(c);
        QComboBox* one = field<QComboBox>(dlg, "shakerDevice1");
        QComboBox* two = field<QComboBox>(dlg, "shakerDevice2");
        QVERIFY2(one->findData(QStringLiteral("null")) >= 0, "the first card's list offers no hardware");
        QVERIFY2(two->findData(QStringLiteral("null")) < 0, "the second card's list does not");
        two->setEditText("null");
        QPushButton* ok = nullptr;
        for (QPushButton* b : dlg.findChildren<QPushButton*>()) if (b->text() == "OK") ok = b;
        QVERIFY(ok);
        QVERIFY2(!ok->isEnabled(), "no hardware typed for the second card: OK is greyed");
        pressOk(dlg);
        QCOMPARE(dlg.result(), int(QDialog::Rejected));
        two->setEditText("A second card");
        QVERIFY2(ok->isEnabled(), "a named second card: OK again");
    }

    // An older host.json: one card in audioDevice/audioChannels, no list,
    // shakers off, the loop on auto. Saved as the page saves it: the card in
    // the list too.
    void oneCardDefaults_roundTrip()
    {
        AppConfig c;   // shakers off, audioDevice "" (the system default), auto loop CPU
        c.audioChannels = 6;
        ApplicationSettingsDialog dlg(c);
        const AppConfig out = pressOk(dlg);
        QCOMPARE(out.rtPinCore, true);
        QCOMPARE(out.rtCore, -1);
        QCOMPARE(out.shakersEnabled, false);
        QCOMPARE(static_cast<int>(out.audioDevices.size()), 1);
        QCOMPARE(out.audioDevices[0].device, std::string(""));
        QCOMPARE(out.audioDevices[0].channels, 6);
    }

    // Edits made in the dialog: shakers on, the null card picked from the
    // list, a second card ticked, the loop pinned to a CPU.
    void editsLand()
    {
        AppConfig c;
        ApplicationSettingsDialog dlg(c);
        field<QCheckBox>(dlg, "shakersEnabled")->setChecked(true);
        QComboBox* d1 = field<QComboBox>(dlg, "shakerDevice1");
        const int nullItem = d1->findData(QStringLiteral("null"));
        QVERIFY(nullItem >= 0);
        d1->setCurrentIndex(nullItem);
        field<QSpinBox>(dlg, "shakerChannels1")->setValue(3);
        field<QCheckBox>(dlg, "shaker2")->setChecked(true);
        field<QComboBox>(dlg, "shakerDevice2")->setEditText("USB Sound Device");
        field<QSpinBox>(dlg, "shakerChannels2")->setValue(2);
        field<QCheckBox>(dlg, "pinLoopCore")->setChecked(true);
        field<QSpinBox>(dlg, "loopCore")->setValue(0);
        const AppConfig out = pressOk(dlg);
        QCOMPARE(out.shakersEnabled, true);
        QCOMPARE(static_cast<int>(out.audioDevices.size()), 2);
        QCOMPARE(out.audioDevices[0].device, std::string("null"));
        QCOMPARE(out.audioDevices[0].channels, 3);
        QCOMPARE(out.audioDevices[1].device, std::string("USB Sound Device"));
        QCOMPARE(out.rtCore, 0);
    }

    // A level per card: what the config holds shows in the dialog and
    // comes back out of it through OK (the dialog rebuilds the card list
    // from its fields: a level it did not carry would go back to full at
    // every OK), an edit lands, and the first card's is mirrored in
    // audioLevel as its name and channels are.
    void cardLevels_roundTripAndEdit()
    {
        AppConfig c;
        c.shakersEnabled = true;
        c.audioDevice = "null"; c.audioChannels = 2; c.audioLevel = 0.35;
        c.audioDevices = { { "null", 2, 0.35 }, { "A second card", 2, 0.8 } };
        {
            ApplicationSettingsDialog dlg(c);
            QCOMPARE(field<QDoubleSpinBox>(dlg, "shakerLevel1")->value(), 0.35);
            QCOMPARE(field<QDoubleSpinBox>(dlg, "shakerLevel2")->value(), 0.8);
            const AppConfig out = pressOk(dlg);
            QCOMPARE(dlg.result(), int(QDialog::Accepted));
            QCOMPARE(static_cast<int>(out.audioDevices.size()), 2);
            QCOMPARE(out.audioDevices[0].level, 0.35);
            QCOMPARE(out.audioDevices[1].level, 0.8);
            QCOMPARE(out.audioLevel, 0.35);
        }
        {
            ApplicationSettingsDialog dlg(c);
            field<QDoubleSpinBox>(dlg, "shakerLevel1")->setValue(0.5);
            field<QDoubleSpinBox>(dlg, "shakerLevel2")->setValue(7.0);   // the box holds it to 1
            const AppConfig out = pressOk(dlg);
            QCOMPARE(out.audioDevices[0].level, 0.5);
            QCOMPARE(out.audioDevices[1].level, 1.0);
            QCOMPARE(out.audioLevel, 0.5);
        }
        // A config from before the setting (no level anywhere): full.
        {
            AppConfig old;
            ApplicationSettingsDialog dlg(old);
            QCOMPARE(field<QDoubleSpinBox>(dlg, "shakerLevel1")->value(), 1.0);
            const AppConfig out = pressOk(dlg);
            QCOMPARE(out.audioDevices[0].level, 1.0);
            QCOMPARE(out.audioLevel, 1.0);
        }
    }

    // More than 8 shaker channels across the cards: OK refuses (the
    // validator would refuse the file the same way).
    void tooManyChannelsRefused()
    {
        AppConfig c;
        c.shakersEnabled = true;
        c.audioDevices = { { "null", 6 }, { "null", 4 } };
        ApplicationSettingsDialog dlg(c);
        pressOk(dlg);
        QVERIFY(dlg.result() != QDialog::Accepted);
    }
};

int main(int argc, char** argv)
{
    // The platform nullCAT.exe itself uses (deployed beside it): the dialog
    // is built and driven but never shown, so no window appears.
    QApplication app(argc, argv);
    TestAppSettingsDialog t;
    return QTest::qExec(&t, argc, argv);
}

#include "TestAppSettingsDialog.moc"
