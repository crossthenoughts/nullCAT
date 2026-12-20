// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
// ============================================================
// TestCarTable.cpp - the shipped car table and the user's layer
//
//   - lookup is by game + car as the stream names them, normalised: the
//     game resolves through the file's alias map, case and punctuation
//     in the car string never miss an entry
//   - a long name the sim cut short (AC EVO: 31 characters) lands on the
//     one entry of the same game it begins; never two, never a short name;
//     every long name in the shipped table, cut so, finds its own entry
//   - a name with no entry of its own lands on a near match: the longest
//     entry of the same game it starts with, in whole words, two or more;
//     an exact entry always wins, a one-word prefix or another game never
//   - the user layer wins over stock on the same key; forget restores stock
//   - a car named by id and name: an entry of yours filed under the name
//     wins over a shipped one under the id (one filed under another car's
//     id with the same display name does not); else the id's, exact
//     before near
//   - the car defaults (a car with no entry, follow car on) carry exactly
//     the car-owned keys at a fresh install's values and move nothing else;
//     they only ever apply in a game the table covers (either layer)
//   - an entry applied through Config::readHapticsObject moves only the
//     five car-owned tiles and keeps every route, the slip tiles, master
//     gain and the follow switch exactly as they were
//   - save-for-this-car round trip: the car-owned fields come back, routes
//     and learned values do not
//   - the user file survives a save/load, and the shipped resources/
//     cars.json parses with the counts this build ships
//   - the titles added in 0.9.12 are found by what their sender sends: a
//     DiRT id (a shared one plays the car its notes name, which has an
//     entry of its own), a Project CARS name with or without its accents,
//     an iRacing car path, a RallySimFans name beside a number the table
//     does not hold
// ============================================================

#include <QtTest>
#include <QTemporaryDir>
#include <algorithm>
#include <map>
#include <set>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include "../src/CarTable.h"
#include "../src/Config.h"
#include "../src/HapticsRegistry.h"

class TestCarTable : public QObject
{
    Q_OBJECT

    static void writeText(const QString& path, const QByteArray& bytes)
    {
        QFile f(path); QVERIFY(f.open(QIODevice::WriteOnly)); f.write(bytes); f.close();
    }
    static QByteArray stockFile()
    {
        return R"({
  "games": { "ac": "AssettoCorsa", "ams2": ["Automobilista2", "AMS2"] },
  "cars": {
    "ac:ks_mazda_787b": {
      "name": "Mazda 787B",
      "engine": {"ampPct": 45, "cylinders": 4, "litres": 2.6, "layout": 3, "turbo": 0, "rock": 0.4, "thump": 0.5, "buzz": 1.0, "jitter": 0.2, "inertia": 0.35, "liftoff": 1.0, "pops": 0.8, "limHit": 1.2, "limHz": 14, "limJit": 0.3, "freqHz": 30},
      "limiter": {"ampPct": 35, "freqHz": 14, "jitter": 0.2},
      "driveline": {"ampPct": 35, "gearbox": 1, "whine": 0.6, "shunt": 0.6, "shuntHz": 45, "clutch": 0.8, "clutchHz": 12, "lug": 0.4, "lugHz": 8, "jitter": 0.2},
      "abs": {"ampPct": 0, "freqHz": 12}, "tc": {"ampPct": 0, "freqHz": 15},
      "notes": "four-rotor"
    },
    "ams2:Lotus 98T": {
      "engine": {"ampPct": 50, "cylinders": 6, "litres": 1.5, "layout": 1, "turbo": 1, "liftoff": 1.8},
      "limiter": {"ampPct": 30, "freqHz": 15},
      "driveline": {"ampPct": 30, "gearbox": 1, "whine": 0.9},
      "abs": {"ampPct": 0, "freqHz": 12}, "tc": {"ampPct": 0, "freqHz": 15},
      "notes": "Renault V6 turbo"
    }
  }
})";
    }
    static AppConfig rigWithRoutes()
    {
        AppConfig c;
        DriveConfig d; d.mode = "torque"; d.name = "belt";
        c.drives.push_back(d);
        c.numDrives = 1;
        const auto fx = [&c](haptics::Effect e) -> haptics::EffectParams& { return c.hapticsFx[static_cast<size_t>(e)]; };
        fx(haptics::Effect::Engine).ampPct = 20; fx(haptics::Effect::Engine).routes[0].axis = 0; fx(haptics::Effect::Engine).routes[0].gain = 0.7;
        fx(haptics::Effect::Limiter).routes[0].axis = 0; fx(haptics::Effect::Limiter).routes[0].gain = 0.3;
        fx(haptics::Effect::Driveline).routes[0].axis = 0; fx(haptics::Effect::Driveline).routes[0].gain = 1.1;
        fx(haptics::Effect::Skid).ampPct = 60; fx(haptics::Effect::Skid).routes[0].axis = 0; fx(haptics::Effect::Skid).routes[0].gain = 0.5;
        c.hapticsEngine.cylinders = 8; c.hapticsEngine.maxRpm = 7200; c.hapticsEngine.order = 3;
        c.hapticsSlipLat.peak = 6.5;
        c.hapticsMasterGain = 1.3;
        c.hapticsFollowCar = false;
        return c;
    }

private slots:
    // The car-owned settings per tile, pinned: what a car entry may set,
    // what "save for this car" keeps, what a starting point leaves alone.
    // CarTable::carKeys() reads them off the registry (the car flag on each
    // setting); this is the hand-kept table that flag replaced, so a lost
    // or stray flag shows up here.
    void carKeys_matchTheCarOwnedSettings()
    {
        const std::map<std::string, std::set<std::string>> golden = {
            { haptics::effectInfo(haptics::Effect::Engine).key,
              { "ampPct", "freqHz", "jitter", "cylinders", "litres", "layout", "maxRpm", "rock",
                "thump", "buzz", "limHit", "limHz", "limJit", "inertia", "turbo", "liftoff", "pops", "tcCut" } },
            { "limiter",   { "ampPct", "freqHz", "jitter" } },
            { "driveline", { "ampPct", "jitter", "clutch", "clutchHz", "lug", "lugHz", "gearbox", "whine",
                             "shunt", "shuntHz", "diff", "diffType", "diffHz", "driven" } },
            { "abs",       { "ampPct", "freqHz" } },
            { "tc",        { "ampPct", "freqHz" } },
        };
        for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
        {
            const std::string tile = haptics::effectInfo(i).key;
            const std::vector<std::string> got = CarTable::carKeys(tile);
            const std::set<std::string> gotSet(got.begin(), got.end());
            QCOMPARE(gotSet.size(), got.size());   // no key twice
            const auto it = golden.find(tile);
            const std::set<std::string> want = (it != golden.end()) ? it->second : std::set<std::string>{};
            QVERIFY2(gotSet == want, qPrintable(QString("the car-owned settings of %1").arg(QString::fromStdString(tile))));
        }
    }

    // The buzz order is the rig's (2026-10-24: a PC wants about 0.75, the
    // Pi 0, whatever the car). A car entry (even one that carries an order),
    // the car defaults and "save for this car" all leave it out, so a car
    // change keeps it as set: applying an entry moves only the keys it has.
    void buzzOrder_isTheRigsNotTheCars()
    {
        const QString eng = QString::fromStdString(haptics::effectInfo(haptics::Effect::Engine).key);
        QJsonObject e; e["cylinders"] = 6; e["order"] = 2.0;
        QJsonObject entry; entry["engine"] = e;
        const QJsonObject applied = CarTable::toHapticsObject(entry).value(eng).toObject();
        QVERIFY(applied.contains("cylinders"));
        QVERIFY2(!applied.contains("order"), "a car entry must not move the buzz order");
        QVERIFY2(!CarTable::defaultHapticsObject().value(eng).toObject().contains("order"),
                 "the car defaults must not move the buzz order");
        QJsonObject he; he["order"] = 0.75; he["cylinders"] = 4;
        QJsonObject h; h[eng] = he;
        QVERIFY2(!CarTable::fromHapticsObject(h, "x", "").value("engine").toObject().contains("order"),
                 "save for this car must not file the buzz order");
    }

    void lookup_normalisesGameAndCar()
    {
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", stockFile());
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));
        QCOMPARE(t.stockCount(), 2);
        QCOMPARE(t.userCount(), 0);

        CarTable::Match m = t.find("AssettoCorsa", "ks_mazda_787b");
        QCOMPARE(m.source, std::string("stock"));
        QCOMPARE(m.key, std::string("ac:ks_mazda_787b"));
        QCOMPARE(m.name, std::string("Mazda 787B"));
        QCOMPARE(m.notes, std::string("four-rotor"));

        // The alias map: either spelling of the game, any case; the car
        // string's case and punctuation do not matter either.
        QCOMPARE(t.find("Automobilista2", "Lotus 98T").source, std::string("stock"));
        QCOMPARE(t.find("ams2", "lotus-98t").source, std::string("stock"));
        QCOMPARE(t.find("AMS2", "LOTUS 98T ").key, std::string("ams2:Lotus 98T"));
        QCOMPARE(t.find("assettocorsa", "KS_MAZDA_787B").key, std::string("ac:ks_mazda_787b"));
        // No name in the entry: the key's car half stands in.
        QCOMPARE(t.find("ams2", "Lotus 98T").name, std::string("Lotus 98T"));

        // By the display name too: senders differ (SimHub names the car,
        // a shared-memory reader has the folder id), any of them must land.
        QCOMPARE(t.find("AssettoCorsa", "Mazda 787B").key, std::string("ac:ks_mazda_787b"));
        QCOMPARE(t.find("Assetto Corsa", "mazda-787b").key, std::string("ac:ks_mazda_787b"));
        QCOMPARE(t.find("AC", "MAZDA 787B").source, std::string("stock"));
        QVERIFY(t.find("Automobilista2", "Mazda 787B").source.empty());   // the name belongs to AC
        // findKey is keys only: a display name is not a key.
        QVERIFY(t.findKey("ac:Mazda 787B").source.empty());

        // Misses: wrong game, unknown car, no car at all.
        QVERIFY(t.find("Automobilista2", "ks_mazda_787b").source.empty());
        QVERIFY(t.find("AssettoCorsa", "ks_mazda_mx5").source.empty());
        QVERIFY(t.find("AssettoCorsa", "").source.empty());

        // keyFor files a new entry under the game's short id.
        QCOMPARE(t.keyFor("AssettoCorsa", " ks_ferrari_f40 "), std::string("ac:ks_ferrari_f40"));
        QCOMPARE(t.keyFor("RFactor2", "Some Car"), std::string("rfactor2:Some Car"));

        // The list: both games, sorted by game then name.
        const auto items = t.list();
        QCOMPARE(items.size(), size_t(2));
        QCOMPARE(items[0].game, std::string("ac"));
        QCOMPARE(items[1].game, std::string("ams2"));
    }

    void nearMatch_wholeWordsSameGame()
    {
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", R"({
  "games": { "ac": "AssettoCorsa", "ams2": ["Automobilista2", "AMS2"] },
  "cars": {
    "ams2:MINI Cooper S 1965": { "name": "MINI Cooper S 1965", "engine": {"ampPct": 42}, "notes": "base" },
    "ams2:MINI Cooper S":      { "name": "MINI Cooper S", "engine": {"ampPct": 40}, "notes": "tier 2" },
    "ams2:Caterham":           { "name": "Caterham", "engine": {"ampPct": 30}, "notes": "one word" },
    "ams2:Lotus 98T":          { "engine": {"ampPct": 50}, "notes": "turbo" },
    "ac:ks_mazda_787b":        { "name": "Mazda 787B", "engine": {"ampPct": 45}, "notes": "four-rotor" }
  }
})");
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));

        // The sim's "B" after the year: the longest entry it starts with.
        CarTable::Match m = t.find("Automobilista2", "MINI Cooper S 1965 B");
        QCOMPARE(m.key, std::string("ams2:MINI Cooper S 1965"));
        QCOMPARE(m.source, std::string("stock"));
        QVERIFY(m.nearMatch);
        QCOMPARE(m.notes, std::string("base"));
        // Without the year's entry the shorter one is next.
        m = t.find("ams2", "MINI Cooper S 1966");
        QCOMPARE(m.key, std::string("ams2:MINI Cooper S"));
        QVERIFY(m.nearMatch);
        // An exact entry always beats a prefix.
        m = t.find("ams2", "MINI Cooper S 1965");
        QCOMPARE(m.key, std::string("ams2:MINI Cooper S 1965"));
        QVERIFY(!m.nearMatch);
        m = t.find("AMS2", "mini cooper s");
        QCOMPARE(m.key, std::string("ams2:MINI Cooper S"));
        QVERIFY(!m.nearMatch);
        // One word is not a car: a make alone never matches.
        QVERIFY(t.find("ams2", "Caterham Seven 620R").source.empty());
        // Whole words only, never part of one.
        QVERIFY(t.find("ams2", "Lotus 98Turbo Special").source.empty());
        // Another game's entries never match, however close.
        QVERIFY(t.find("AssettoCorsa", "MINI Cooper S 1965 B").source.empty());
        QVERIFY(t.find("rFactor2", "MINI Cooper S 1965 B").source.empty());
        // A content folder id breaks into words at its underscores; a
        // display name matches the same way.
        m = t.find("AssettoCorsa", "ks_mazda_787b_le_mans");
        QCOMPARE(m.key, std::string("ac:ks_mazda_787b"));
        QVERIFY(m.nearMatch);
        m = t.find("AC", "Mazda 787B Le Mans");
        QCOMPARE(m.key, std::string("ac:ks_mazda_787b"));
        QVERIFY(m.nearMatch);
        // A variant suffix on top of the near match still lands.
        m = t.find("ams2", "MINI Cooper S 1965 B - Wet");
        QCOMPARE(m.key, std::string("ams2:MINI Cooper S 1965"));
        QVERIFY(m.nearMatch);
        // Exact only, when asked: no near match.
        QVERIFY(t.find("ams2", "MINI Cooper S 1965 B", false).source.empty());
        // Your own entry for the car itself is exact and wins.
        QJsonObject mine; mine["name"] = "MINI Cooper S 1965 B"; mine["notes"] = "mine";
        t.putUser(t.keyFor("Automobilista2", "MINI Cooper S 1965 B"), mine);
        m = t.find("AMS2", "MINI Cooper S 1965 B");
        QCOMPARE(m.source, std::string("user"));
        QVERIFY(!m.nearMatch);
        // ...and the base car is still the stock base car.
        QCOMPARE(t.find("AMS2", "MINI Cooper S 1965").source, std::string("stock"));
    }

    // What a sender says about the engine, as the engine tile's settings:
    // only what it sends, clamped to each setting's range; nothing sent,
    // nothing to merge. The type of car names its starting point.
    void senderFacts_engineAndType()
    {
        bool have[NcxTok::TokenCount] = {}; double val[NcxTok::TokenCount] = {};
        QVERIFY(CarTable::engineFromSender(have, val).isEmpty());
        have[NcxTok::EngCylinders] = true; val[NcxTok::EngCylinders] = 8.0;
        have[NcxTok::EngLayout]    = true; val[NcxTok::EngLayout]    = 1.0;
        have[NcxTok::EngLitres]    = true; val[NcxTok::EngLitres]    = 5.24;
        have[NcxTok::EngTurbo]     = true; val[NcxTok::EngTurbo]     = 0.0;
        have[NcxTok::EngLimitHz]   = true; val[NcxTok::EngLimitHz]   = 6.7;
        const QJsonObject h = CarTable::engineFromSender(have, val);
        const QJsonObject e = h.value(haptics::effectInfo(haptics::Effect::Engine).key).toObject();
        QCOMPARE(h.size(), 1);
        QCOMPARE(e.value("cylinders").toDouble(), 8.0);
        QCOMPARE(e.value("layout").toDouble(), 1.0);
        QCOMPARE(e.value("litres").toDouble(), 5.2);
        QCOMPARE(e.value("turbo").toDouble(), 0.0);
        QCOMPARE(e.value("limHz").toDouble(), 7.0);
        // out of range: clamped; a layout past electric is electric
        val[NcxTok::EngCylinders] = 40.0; val[NcxTok::EngLayout] = 9.0; val[NcxTok::EngLimitHz] = 1.0;
        const QJsonObject c = CarTable::engineFromSender(have, val).value(haptics::effectInfo(haptics::Effect::Engine).key).toObject();
        QCOMPARE(c.value("cylinders").toDouble(), 16.0);
        QCOMPARE(c.value("layout").toDouble(), 5.0);
        QCOMPARE(c.value("limHz").toDouble(), 4.0);
        // one field alone: that field alone
        bool one[NcxTok::TokenCount] = {}; one[NcxTok::EngTurbo] = true; val[NcxTok::EngTurbo] = 1.0;
        const QJsonObject t = CarTable::engineFromSender(one, val).value(haptics::effectInfo(haptics::Effect::Engine).key).toObject();
        QCOMPARE(t.size(), 1);
        QCOMPARE(t.value("turbo").toDouble(), 1.0);
        QCOMPARE(QString::fromStdString(CarTable::startingPointForCarType(0)), QString("Road car"));
        QCOMPARE(QString::fromStdString(CarTable::startingPointForCarType(1)), QString("Cup car"));
        QCOMPARE(QString::fromStdString(CarTable::startingPointForCarType(4)), QString("Rally gravel"));
        QCOMPARE(QString::fromStdString(CarTable::startingPointForCarType(5)), QString("Rally tarmac"));
        QVERIFY(CarTable::startingPointForCarType(6).empty() && CarTable::startingPointForCarType(-1).empty());
    }

    void coversGame_byEitherLayer()
    {
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", stockFile());
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));
        // The games the table has entries for, by any of their names.
        QVERIFY(t.coversGame("ac"));
        QVERIFY(t.coversGame("AssettoCorsa"));
        QVERIFY(t.coversGame("Automobilista2"));
        QVERIFY(t.coversGame("AMS2"));
        QVERIFY(!t.coversGame("iRacing"));
        QVERIFY(!t.coversGame("AssettoCorsaCompetizione"));
        QVERIFY(!t.coversGame(""));
        // One entry of yours is enough for a game to be covered, and
        // forgetting it uncovers it again.
        QJsonObject mine; mine["name"] = "Dallara IR18";
        t.putUser(t.keyFor("iRacing", "Dallara IR18"), mine);
        QVERIFY(t.coversGame("iracing"));
        QVERIFY(t.removeUser("iRacing:Dallara IR18"));
        QVERIFY(!t.coversGame("iRacing"));
        // Any entry at all is a table (a car it has no entry for, in any
        // game, then gets the defaults); an empty one is none (the user's
        // settings stay).
        QVERIFY(t.anyEntries());
        CarTable none;
        QVERIFY(!none.anyEntries());
        none.putUser(none.keyFor("iRacing", "Dallara IR18"), mine);
        QVERIFY(none.anyEntries());
    }

    void defaults_carKeysAtFreshValues()
    {
        const AppConfig fresh;
        const QJsonObject freshH = Config::writeHapticsObject(fresh);
        const QJsonObject d = CarTable::defaultHapticsObject();
        // Exactly the five car tiles, each with exactly its car-owned keys,
        // at a fresh install's values, each tile's strength at the table's
        // typical one (a fresh install's 0 silenced every car with no
        // entry); never a route.
        const auto freshWant = [&](const QString& tile, const QString& key) -> QJsonValue
        {
            if (key != "ampPct") return freshH.value(tile).toObject().value(key);
            return tile == QLatin1String(haptics::effectInfo(haptics::Effect::Engine).key) ? 48.0
                 : tile == "limiter" ? 30.0 : tile == "driveline" ? 34.0 : 40.0;
        };
        QCOMPARE(d.size(), 5);
        for (auto it = d.begin(); it != d.end(); ++it)
        {
            const std::vector<std::string> keys = CarTable::carKeys(it.key().toStdString());
            QVERIFY2(!keys.empty(), qPrintable(it.key()));
            const QJsonObject o = it.value().toObject();
            QCOMPARE(o.size(), static_cast<int>(keys.size()));
            for (const std::string& k : keys)
            {
                const QString qk = QString::fromStdString(k);
                QVERIFY2(o.contains(qk), qPrintable(it.key() + "." + qk));
                QVERIFY2(o.value(qk) == freshWant(it.key(), qk), qPrintable(it.key() + "." + qk));
            }
            QVERIFY2(o.value("ampPct").toDouble() > 0.0, qPrintable(it.key() + " plays"));
        }

        // Over a rig carrying another car (the 787B, a front-drive spool
        // left from before): every car-owned key goes back to the fresh
        // install's, every other key, route, the master and the switch stay.
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", stockFile());
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));
        AppConfig c = rigWithRoutes();
        Config::readHapticsObject(CarTable::toHapticsObject(t.find("AssettoCorsa", "ks_mazda_787b").entry), c);
        c.hapticsDriveline.driven = 1.0; c.hapticsDriveline.diffType = 1.0; c.hapticsDriveline.whinePitch = 2.0;
        c.hapticsTc.sharp = 0.9;
        const QJsonObject before = Config::writeHapticsObject(c);
        Config::readHapticsObject(d, c);
        const QJsonObject after = Config::writeHapticsObject(c);
        QCOMPARE(after.keys(), before.keys());
        for (auto it = after.begin(); it != after.end(); ++it)
        {
            if (!it.value().isObject())
            {
                QVERIFY2(it.value() == before.value(it.key()), qPrintable(it.key()));
                continue;
            }
            const std::vector<std::string> car = CarTable::carKeys(it.key().toStdString());
            const QJsonObject o = it.value().toObject(), was = before.value(it.key()).toObject();
            for (auto kt = o.begin(); kt != o.end(); ++kt)
            {
                const bool owned = std::find(car.begin(), car.end(), kt.key().toStdString()) != car.end();
                const QJsonValue want = owned ? freshWant(it.key(), kt.key()) : was.value(kt.key());
                QVERIFY2(kt.value() == want, qPrintable(it.key() + "." + kt.key()));
            }
        }
        QCOMPARE(c.hapticsEngine.cylinders, fresh.hapticsEngine.cylinders);
        QCOMPARE(c.hapticsDriveline.driven, fresh.hapticsDriveline.driven);
        QCOMPARE(c.hapticsDriveline.whinePitch, 2.0);   // the rig's, not the car's
        QCOMPARE(c.hapticsTc.sharp, 0.9);
        QCOMPARE(c.hapticsFx[static_cast<size_t>(haptics::Effect::Engine)].routes[0].gain, 0.7);
        QCOMPARE(c.hapticsMasterGain, 1.3);
        QCOMPARE(c.hapticsFollowCar, false);
    }

    void userLayer_winsAndForgets()
    {
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", stockFile());
        const std::string anchor = (dir.path() + "/config.json").toStdString();
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));
        QVERIFY(!t.loadUser(anchor));   // no file yet is not an error worth more than false

        QJsonObject mine; mine["name"] = "Mazda 787B"; mine["notes"] = "softer";
        QJsonObject eng; eng["ampPct"] = 25; mine["engine"] = eng;
        t.putUser(t.keyFor("AssettoCorsa", "ks_mazda_787b"), mine);
        QCOMPARE(t.userCount(), 1);
        CarTable::Match m = t.find("AssettoCorsa", "KS_MAZDA_787B");
        QCOMPARE(m.source, std::string("user"));
        QCOMPARE(m.notes, std::string("softer"));
        QCOMPARE(m.entry.value("engine").toObject().value("ampPct").toDouble(), 25.0);
        // ...and by name, the user layer still wins over the stock name.
        QCOMPARE(t.find("AssettoCorsa", "Mazda 787B").source, std::string("user"));
        // An entry saved under a sender's display name (no id known) is
        // found by that name and by the stock key's name alike.
        QJsonObject byName; byName["name"] = "Lotus 98T"; byName["notes"] = "mine";
        t.putUser(t.keyFor("Automobilista2", "Lotus 98T"), byName);
        QCOMPARE(t.find("AMS2", "lotus 98t").source, std::string("user"));
        QVERIFY(t.removeUser("ams2:Lotus 98T"));

        // A car the sender names by id and name. Shipped only: the id's
        // entry. Yours filed under the name (saved while the sender sent no
        // id): yours wins over the shipped one under the id. Another car's
        // entry of yours that shares the display name does not. Breaks with
        // the id looked up first across both layers, or with any entry of
        // yours by that name winning.
        t.removeUser("ac:ks_mazda_787b");
        QCOMPARE(t.findCar("AssettoCorsa", "Mazda 787B", "ks_mazda_787b").source, std::string("stock"));
        QCOMPARE(t.findCar("AssettoCorsa", "Mazda 787B Le Mans", "ks_mazda_787b").key, std::string("ac:ks_mazda_787b"));
        QJsonObject named; named["name"] = "Mazda 787B"; named["notes"] = "by name";
        QJsonObject soft; soft["ampPct"] = 20; named["engine"] = soft;
        t.putUser(t.keyFor("AssettoCorsa", "Mazda 787B"), named);
        const CarTable::Match both = t.findCar("AssettoCorsa", "Mazda 787B", "ks_mazda_787b");
        QCOMPARE(both.source, std::string("user"));
        QCOMPARE(both.notes, std::string("by name"));
        QCOMPARE(t.findCar("AssettoCorsa", "Other Car", "ks_mazda_787b").source, std::string("stock"));   // the name is someone else's: the id's
        QCOMPARE(t.findCar("AssettoCorsa", "Mazda 787B Le Mans", "ks_mazda_787b").source, std::string("stock"));   // yours only near by the name: the id's exact
        QVERIFY(t.removeUser("ac:Mazda 787B"));
        QJsonObject modCar; modCar["name"] = "Mazda 787B"; modCar["notes"] = "a mod car";
        t.putUser(t.keyFor("AssettoCorsa", "x_mod_787b"), modCar);   // another car, the same display name
        QCOMPARE(t.findCar("AssettoCorsa", "Mazda 787B", "ks_mazda_787b").source, std::string("stock"));
        QCOMPARE(t.findCar("AssettoCorsa", "Mazda 787B", "x_mod_787b").notes, std::string("a mod car"));
        QVERIFY(t.removeUser("ac:x_mod_787b"));
        t.putUser(t.keyFor("AssettoCorsa", "ks_mazda_787b"), mine);   // (the entry the checks below expect)

        // Both layers show in the list (game, then name, then the layer:
        // stock before user for the same car).
        const auto items = t.list();
        QCOMPARE(items.size(), size_t(3));
        QCOMPARE(items[0].source, std::string("stock"));
        QCOMPARE(items[1].source, std::string("user"));
        QCOMPARE(items[1].key, std::string("ac:ks_mazda_787b"));

        // Persisted, reloaded, still wins; forgotten, stock is back.
        QVERIFY(t.saveUser(anchor));
        CarTable t2;
        QVERIFY(t2.loadUser(anchor));
        QVERIFY(t2.loadStock((dir.path() + "/cars.json").toStdString()));
        QCOMPARE(t2.find("AssettoCorsa", "ks_mazda_787b").source, std::string("user"));
        QVERIFY(t2.removeUser("ac:ks_mazda_787b"));
        QVERIFY(!t2.removeUser("ac:ks_mazda_787b"));
        QCOMPARE(t2.find("AssettoCorsa", "ks_mazda_787b").source, std::string("stock"));
        QVERIFY(t2.saveUser(anchor));
        CarTable t3;
        QVERIFY(t3.loadUser(anchor));
        QCOMPARE(t3.userCount(), 0);
    }

    void apply_movesFiveTilesOnly()
    {
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", stockFile());
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));
        const CarTable::Match m = t.find("AssettoCorsa", "ks_mazda_787b");

        AppConfig c = rigWithRoutes();
        const QJsonObject h = CarTable::toHapticsObject(m.entry);
        QVERIFY(h.contains(haptics::effectInfo(haptics::Effect::Engine).key));
        QVERIFY(!h.contains("masterGain"));
        QVERIFY(!h.contains("followCar"));
        QVERIFY(!h.contains("slipLat"));
        for (const QString& k : h.keys()) QVERIFY2(!h.value(k).toObject().contains("routes"), "an entry must never carry routes");
        Config::readHapticsObject(h, c);

        const auto fx = [&c](haptics::Effect e) -> const haptics::EffectParams& { return c.hapticsFx[static_cast<size_t>(e)]; };
        // The five tiles took the car's values...
        QCOMPARE(fx(haptics::Effect::Engine).ampPct, 45.0);
        QCOMPARE(fx(haptics::Effect::Engine).freqHz, 30.0);
        QCOMPARE(fx(haptics::Effect::Engine).jitter, 0.2);
        QCOMPARE(c.hapticsEngine.cylinders, 4.0);
        QCOMPARE(c.hapticsEngine.layout, 3.0);
        QCOMPARE(c.hapticsEngine.pops, 0.8);
        QCOMPARE(fx(haptics::Effect::Limiter).ampPct, 35.0);
        QCOMPARE(fx(haptics::Effect::Driveline).ampPct, 35.0);
        QCOMPARE(c.hapticsDriveline.gearbox, 1.0);
        QCOMPARE(c.hapticsDriveline.whine, 0.6);
        QCOMPARE(fx(haptics::Effect::Abs).ampPct, 0.0);
        QCOMPARE(fx(haptics::Effect::Tc).freqHz, 15.0);
        // ...with the learned redline back to "learn" (it belongs to the car too)...
        QCOMPARE(c.hapticsEngine.maxRpm, 0.0);
        // ...the buzz order as the rig had it (the rig's, not the car's, since
        // 2026-10-24: a car change used to put it back to automatic)...
        QCOMPARE(c.hapticsEngine.order, 3.0);
        // ...and every route, the other tiles, master gain and the switch untouched.
        QCOMPARE(fx(haptics::Effect::Engine).routes[0].axis, 0);
        QCOMPARE(fx(haptics::Effect::Engine).routes[0].gain, 0.7);
        QCOMPARE(fx(haptics::Effect::Limiter).routes[0].gain, 0.3);
        QCOMPARE(fx(haptics::Effect::Driveline).routes[0].gain, 1.1);
        QCOMPARE(fx(haptics::Effect::Skid).ampPct, 60.0);
        QCOMPARE(fx(haptics::Effect::Skid).routes[0].gain, 0.5);
        QCOMPARE(c.hapticsSlipLat.peak, 6.5);
        QCOMPARE(c.hapticsMasterGain, 1.3);
        QCOMPARE(c.hapticsFollowCar, false);

        // A sparse entry (the 98T names a few engine fields) leaves the
        // fields it does not name as they were.
        const CarTable::Match s = t.find("ams2", "Lotus 98T");
        Config::readHapticsObject(CarTable::toHapticsObject(s.entry), c);
        QCOMPARE(c.hapticsEngine.cylinders, 6.0);
        QCOMPARE(c.hapticsEngine.turbo, 1.0);
        QCOMPARE(c.hapticsEngine.pops, 0.8);   // from the 787B apply, not named by the 98T
        QCOMPARE(fx(haptics::Effect::Engine).routes[0].gain, 0.7);

        // A hand-written entry carrying rig-owned keys (an ABS "sharp",
        // the driveline's "whinePitch", a route, a transient's durMs) moves
        // none of them: only the car-owned keys cross over. Reverting
        // toHapticsObject's carKeys cut (back to "remove routes") moves
        // sharp and whinePitch here.
        {
            QJsonObject e;
            QJsonObject abs; abs["ampPct"] = 50.0; abs["sharp"] = 1.0; abs["spread"] = 0.0; e["abs"] = abs;
            QJsonObject dl; dl["gearbox"] = 1.0; dl["whinePitch"] = 3.0; dl["ignoreN"] = 0.0; dl["diffHz"] = 20.0; e["driveline"] = dl;
            QJsonObject eng; eng["ampPct"] = 40.0; eng["durMs"] = 99.0; eng["peakPct"] = 5.0; eng["foldback"] = 2.0;
            QJsonArray routes; { QJsonObject ro; ro["axis"] = 0; ro["gain"] = 2.0; routes.append(ro); } eng["routes"] = routes;
            e["engine"] = eng;
            const QJsonObject h = CarTable::toHapticsObject(e);
            QVERIFY(!h.value("abs").toObject().contains("sharp"));
            QVERIFY(!h.value("abs").toObject().contains("spread"));
            QVERIFY(!h.value("driveline").toObject().contains("whinePitch"));
            QVERIFY(!h.value("driveline").toObject().contains("ignoreN"));
            QVERIFY(h.value("driveline").toObject().contains("diffHz"));   // the car's
            QVERIFY(!h.value(haptics::effectInfo(haptics::Effect::Engine).key).toObject().contains("routes"));
            QVERIFY(!h.value(haptics::effectInfo(haptics::Effect::Engine).key).toObject().contains("durMs"));
            QVERIFY(!h.value(haptics::effectInfo(haptics::Effect::Engine).key).toObject().contains("peakPct"));
            QVERIFY(!h.value(haptics::effectInfo(haptics::Effect::Engine).key).toObject().contains("foldback"));   // yours, not the car's
            AppConfig r = rigWithRoutes();
            r.hapticsAbs.sharp = 0.3; r.hapticsDriveline.whinePitch = 1.0;
            Config::readHapticsObject(h, r);
            QCOMPARE(r.hapticsAbs.sharp, 0.3);
            QCOMPARE(r.hapticsDriveline.whinePitch, 1.0);
            QCOMPARE(r.hapticsDriveline.diffHz, 20.0);
            QCOMPARE(r.hapticsFx[static_cast<size_t>(haptics::Effect::Abs)].ampPct, 50.0);
            QCOMPARE(r.hapticsFx[static_cast<size_t>(haptics::Effect::Engine)].routes[0].gain, 0.7);
            QCOMPARE(r.hapticsFx[static_cast<size_t>(haptics::Effect::Engine)].durMs, haptics::effectInfo(haptics::Effect::Engine).defaults.durMs);
        }
    }

    void saveForThisCar_roundTrip()
    {
        AppConfig c = rigWithRoutes();
        const QJsonObject e = CarTable::fromHapticsObject(Config::writeHapticsObject(c), "Mine", "my notes");
        QCOMPARE(e.value("name").toString(), QString("Mine"));
        QCOMPARE(e.value("notes").toString(), QString("my notes"));
        const QJsonObject eng = e.value("engine").toObject();
        QCOMPARE(eng.value("ampPct").toDouble(), 20.0);
        QCOMPARE(eng.value("cylinders").toDouble(), 8.0);
        QCOMPARE(eng.value("maxRpm").toDouble(), 7200.0);   // set by hand: kept
        QVERIFY2(!eng.contains("order"), "the buzz order is the rig's: never filed with a car");
        QVERIFY(!eng.contains("routes"));
        QVERIFY(!eng.contains("durMs"));
        QVERIFY(!eng.contains("peakPct"));
        QVERIFY(!e.value("driveline").toObject().contains("routes"));
        QVERIFY(!e.contains("slipLat"));
        QVERIFY(!e.contains("masterGain"));
        for (const char* k : { "engine", "limiter", "driveline", "abs", "tc" })
            QVERIFY2(e.value(k).isObject(), k);

        // A redline at "learn" is not written.
        c.hapticsEngine.maxRpm = 0;
        const QJsonObject e2 = CarTable::fromHapticsObject(Config::writeHapticsObject(c), "Mine", "");
        QVERIFY(!e2.value("engine").toObject().contains("maxRpm"));

        // Applied to a fresh rig, the entry reproduces the car-owned values.
        AppConfig d;
        Config::readHapticsObject(CarTable::toHapticsObject(e), d);
        QCOMPARE(d.hapticsFx[static_cast<size_t>(haptics::Effect::Engine)].ampPct, 20.0);
        QCOMPARE(d.hapticsEngine.cylinders, 8.0);
        QCOMPARE(d.hapticsEngine.maxRpm, 7200.0);
        QCOMPARE(d.hapticsFx[static_cast<size_t>(haptics::Effect::Engine)].routes[0].axis, -1);
        QCOMPARE(d.hapticsMasterGain, 1.0);

        // The diff: what the car has and which wheels it drives are the
        // car's, so an entry that does not say resets them (no spool or
        // front drive carried over from the last car); how strongly it plays
        // is the rig's and stays.
        {
            AppConfig r; r.hapticsDriveline.diff = 0.5; r.hapticsDriveline.diffHz = 9.0;
            r.hapticsDriveline.diffType = 1.0; r.hapticsDriveline.driven = 1.0;   // the last car: a front-drive spool
            QJsonObject entry; QJsonObject dl; dl["gearbox"] = 1.0; entry["driveline"] = dl;
            Config::readHapticsObject(CarTable::toHapticsObject(entry), r);
            QCOMPARE(r.hapticsDriveline.diffType, 0.0); QCOMPARE(r.hapticsDriveline.driven, 0.0);
            QCOMPARE(r.hapticsDriveline.diff, 0.5);     QCOMPARE(r.hapticsDriveline.diffHz, 9.0);
        }

        // The keys the tiles tint as "follows the car" are exactly what an
        // entry stores: every stored key is one, ignore neutral and whine
        // pitch (the rig's) are not, and a tile the table never touches has
        // none.
        {
            AppConfig r = rigWithRoutes(); r.hapticsEngine.maxRpm = 7000; r.hapticsEngine.order = 2;
            const QJsonObject all = CarTable::fromHapticsObject(Config::writeHapticsObject(r), "x", "");
            const std::pair<const char*, const char*> tiles[] = {
                { "engine", haptics::effectInfo(haptics::Effect::Engine).key }, { "limiter", "limiter" },
                { "driveline", "driveline" }, { "abs", "abs" }, { "tc", "tc" } };
            for (const auto& [section, tile] : tiles)
            {
                const std::vector<std::string> keys = CarTable::carKeys(tile);
                const QJsonObject o = all.value(section).toObject();
                QCOMPARE(static_cast<int>(keys.size()), o.size());
                for (const std::string& k : keys) QVERIFY2(o.contains(QString::fromStdString(k)), k.c_str());
            }
            const std::vector<std::string> dl = CarTable::carKeys("driveline");
            QVERIFY(std::find(dl.begin(), dl.end(), "whine") != dl.end());
            QVERIFY(std::find(dl.begin(), dl.end(), "ignoreN") == dl.end());
            QVERIFY(std::find(dl.begin(), dl.end(), "whinePitch") == dl.end());
            QVERIFY(CarTable::carKeys("slipLat").empty());
        }
    }

    void followCar_inRigJsonNotInProfiles()
    {
        AppConfig c;
        QCOMPARE(c.hapticsFollowCar, true);
        c.hapticsFollowCar = false;
        const QJsonObject h = Config::writeHapticsObject(c);
        QVERIFY(h.contains("followCar"));
        QCOMPARE(h.value("followCar").toBool(true), false);
        AppConfig d;
        Config::readHapticsObject(h, d);
        QCOMPARE(d.hapticsFollowCar, false);
        // Absent (an older file, a profile): keeps what the rig has.
        QJsonObject h2 = h; h2.remove("followCar");
        AppConfig e; e.hapticsFollowCar = true;
        Config::readHapticsObject(h2, e);
        QCOMPARE(e.hapticsFollowCar, true);
    }

    // Each title files its cars under its own prefix (the shipped table's
    // games list): Competizione, Le Mans Ultimate, EVO and Rally each have
    // theirs, apart from AC's (EVO shares some content ids with AC). A car of
    // each is found by its id and by the name the game shows. An entry saved
    // for a Competizione car before its prefix existed is still found.
    void cutName_theOneEntryOfTheGame()
    {
        QTemporaryDir dir; QVERIFY(dir.isValid());
        writeText(dir.path() + "/cars.json", R"JSON({
  "games": { "acevo": ["AssettoCorsaEVO", "AC EVO"], "ams2": ["Automobilista2", "AMS2"], "ac": "AssettoCorsa" },
  "cars": {
    "acevo:ks_bmw_m3_e30_evo_iii": { "name": "BMW M3 E30 Sport Evo (Evolution III)", "notes": "e30" },
    "acevo:ks_cup_sprint":         { "name": "Porsche 911 GT3 Cup (992) Edition Sprint", "notes": "sprint" },
    "acevo:ks_cup_endurance":      { "name": "Porsche 911 GT3 Cup (992) Edition Endurance", "notes": "endurance" },
    "acevo:ks_bmw_m4_csl":         { "name": "BMW M4 CSL", "notes": "m4" },
    "ams2:Toyota Corolla GT-S AE86 Trueno Group A": { "notes": "keyed by its name" },
    "ac:bmw_m3_e30_evo":           { "name": "BMW M3 E30 Sport Evo (Evolution) AC", "notes": "ac" }
  }
})JSON");
        CarTable t;
        QVERIFY(t.loadStock((dir.path() + "/cars.json").toStdString()));

        // AC EVO's 31-character cut lands on its car, as a near match.
        CarTable::Match m = t.find("AssettoCorsaEVO", "BMW M3 E30 Sport Evo (Evolution");
        QCOMPARE(m.key, std::string("acevo:ks_bmw_m3_e30_evo_iii"));
        QCOMPARE(m.notes, std::string("e30"));
        QVERIFY(m.nearMatch);
        // A game keyed by the name itself lands the same way.
        m = t.find("Automobilista2", "Toyota Corolla GT-S AE86 Trueno");
        QCOMPARE(m.key, std::string("ams2:Toyota Corolla GT-S AE86 Trueno Group A"));
        QVERIFY(m.nearMatch);
        // Two cars it could be: neither.
        QVERIFY(t.find("AssettoCorsaEVO", "Porsche 911 GT3 Cup (992) Edition").source.empty());
        // A short name never lands on a longer car's entry, nor does a full
        // name shorter than a cut one.
        QVERIFY(t.find("AssettoCorsaEVO", "BMW M4").source.empty());
        QVERIFY(t.find("AssettoCorsaEVO", "BMW M3 E30 Sport Evo (Evolu").source.empty());
        // Only the same game's entries.
        m = t.find("AssettoCorsa", "BMW M3 E30 Sport Evo (Evolution");
        QCOMPARE(m.key, std::string("ac:bmw_m3_e30_evo"));
        QVERIFY(t.find("Automobilista2", "BMW M3 E30 Sport Evo (Evolution").source.empty());
        // Exact only, when asked.
        QVERIFY(t.find("AssettoCorsaEVO", "BMW M3 E30 Sport Evo (Evolution", false).source.empty());
        // Your copy of the stock car (the same key) is the one it lands on.
        QJsonObject mine; mine["name"] = "BMW M3 E30 Sport Evo (Evolution III)"; mine["notes"] = "mine";
        t.putUser("acevo:ks_bmw_m3_e30_evo_iii", mine);
        m = t.find("AssettoCorsaEVO", "BMW M3 E30 Sport Evo (Evolution");
        QCOMPARE(m.source, std::string("user"));
        QCOMPARE(m.notes, std::string("mine"));
        // A second car of yours that also fits: two cars, neither.
        QJsonObject other; other["name"] = "BMW M3 E30 Sport Evo (Evolution II)"; other["notes"] = "evo ii";
        t.putUser("acevo:my_evo_ii", other);
        QVERIFY(t.find("AssettoCorsaEVO", "BMW M3 E30 Sport Evo (Evolution").source.empty());
    }

    void shippedTable_longNamesCutShortFindTheirCar()
    {
        const QString path = QString(NULLCAT_SOURCE_DIR) + "/resources/cars.json";
        CarTable t;
        QVERIFY(t.loadStock(path.toStdString()));
        const auto norm = [](const std::string& s)
        {
            std::string out;
            for (unsigned char c : s) if (std::isalnum(c)) out.push_back(static_cast<char>(std::tolower(c)));
            return out;
        };
        const std::vector<CarTable::Item> items = t.list();
        int unique = 0, shared = 0;
        for (const CarTable::Item& it : items)
        {
            if (it.name.size() <= 31) continue;
            const std::string sent = it.name.substr(0, 31);
            // The cars of the game this cut could be.
            std::set<std::string> fits;
            for (const CarTable::Item& o : items)
                if (o.game == it.game && norm(o.name).compare(0, norm(sent).size(), norm(sent)) == 0)
                    fits.insert(o.key);
            const CarTable::Match m = t.find(it.game, sent);
            const std::string what = it.key + " cut to '" + sent + "' found '" + m.key + "'";
            if (fits.size() == 1)
            {
                ++unique;
                QVERIFY2(m.key == it.key, qPrintable(QString::fromStdString(what)));
            }
            else
            {
                // Two or more cars begin so: the cut picks none of them.
                ++shared;
                QVERIFY2(!fits.count(m.key), qPrintable(QString::fromStdString(what)));
            }
        }
        QVERIFY2(unique >= 10, "the shipped table has long names to cut");
        qInfo("long names cut to 31: %d find their car, %d share the cut with another car", unique, shared);
        QCOMPARE(t.find("AssettoCorsaEVO", "BMW M3 E30 Sport Evo (Evolution").key,
                 std::string("acevo:ks_bmw_m3_e30_evo_iii"));
    }

    void shippedTable_eachTitleItsOwnPrefix()
    {
        const QString path = QString(NULLCAT_SOURCE_DIR) + "/resources/cars.json";
        CarTable t;
        QVERIFY(t.loadStock(path.toStdString()));
        QCOMPARE(t.keyFor("AssettoCorsaCompetizione", "x"), std::string("acc:x"));
        QCOMPARE(t.keyFor("Assetto Corsa Competizione", "x"), std::string("acc:x"));
        QCOMPARE(t.keyFor("LMU", "x"), std::string("lmu:x"));
        QCOMPARE(t.keyFor("Le Mans Ultimate", "x"), std::string("lmu:x"));
        QCOMPARE(t.keyFor("AssettoCorsa", "x"), std::string("ac:x"));
        QCOMPARE(t.keyFor("AssettoCorsaEVO", "x"), std::string("acevo:x"));
        QCOMPARE(t.keyFor("Assetto Corsa EVO", "x"), std::string("acevo:x"));
        QCOMPARE(t.keyFor("AssettoCorsaRally", "x"), std::string("acr:x"));
        QCOMPARE(t.keyFor("Assetto Corsa Rally", "x"), std::string("acr:x"));
        QCOMPARE(t.find("AssettoCorsaCompetizione", "porsche_991ii_gt3_r").key, std::string("acc:porsche_991ii_gt3_r"));
        QCOMPARE(t.find("LMU", "Ferrari_499P_2023").key, std::string("lmu:Ferrari_499P_2023"));
        QCOMPARE(t.find("LMU", "Ferrari 499P").key, std::string("lmu:Ferrari_499P_2023"));
        QCOMPARE(t.find("AssettoCorsaRally", "Lancia Delta Integrale Evo").key, std::string("acr:Lancia Delta Integrale Evo"));
        QCOMPARE(t.find("AssettoCorsaEVO", "ks_ferrari_f2004").key, std::string("acevo:ks_ferrari_f2004"));
        QCOMPARE(t.find("AssettoCorsa", "ks_ferrari_f2004").key, std::string("ac:ks_ferrari_f2004"));   // AC's own, not EVO's
        CarTable u;
        QJsonObject mine; mine["name"] = "Porsche 992 GT3 R"; mine["notes"] = "mine";
        u.putUser("assettocorsacompetizione:Porsche 992 GT3 R", mine);
        QVERIFY(u.loadStock(path.toStdString()));
        QCOMPARE(u.find("AssettoCorsaCompetizione", "Porsche 992 GT3 R").source, std::string("user"));
    }

    // The titles added in 0.9.12, by what their sender (simzero) sends:
    // DiRT Rally 1 and 2 an id made of the red line, the idle and the gear
    // count (a few cars share one: the id names them together and plays the
    // car picked for it, and each has an entry of its own to pick by hand);
    // Project CARS 1 and 2 the game's own name; iRacing the car path as the
    // id beside the screen name; Richard Burns Rally the RallySimFans name
    // and a number the table does not have.
    void shippedTable_theNewerTitles()
    {
        const QString path = QString(NULLCAT_SOURCE_DIR) + "/resources/cars.json";
        CarTable t;
        QVERIFY(t.loadStock(path.toStdString()));
        QCOMPARE(t.keyFor("DiRT Rally", "x"), std::string("dirt:x"));
        QCOMPARE(t.keyFor("DiRT Rally 2.0", "x"), std::string("dirt2:x"));
        QCOMPARE(t.keyFor("Project CARS", "x"), std::string("pcars:x"));
        QCOMPARE(t.keyFor("Project CARS 2", "x"), std::string("pcars2:x"));
        QCOMPARE(t.keyFor("iRacing", "x"), std::string("iracing:x"));
        QCOMPARE(t.keyFor("Richard Burns Rally", "x"), std::string("rbr:x"));
        // The third Project CARS has no entries yet: it is its own game,
        // never the first one's.
        QCOMPARE(t.keyFor("Project CARS 3", "x"), std::string("projectcars3:x"));
        QVERIFY(t.findCar("Project CARS 3", "McLaren P1 \xE2\x84\xA2", "McLaren P1 \xE2\x84\xA2").source.empty());

        const auto engine = [](const CarTable::Match& m, const char* k) { return m.entry.value("engine").toObject().value(k).toDouble(-1); };
        const auto driven = [](const CarTable::Match& m) { return m.entry.value("driveline").toObject().value("driven").toDouble(0); };

        // DiRT: by the id, whatever the name beside it.
        const CarTable::Match s1 = t.findCar("DiRT Rally", "Audi Sport Quattro S1 PP", "rpm8250-idle1350-gears6");
        QCOMPARE(s1.key, std::string("dirt:rpm8250-idle1350-gears6"));
        QCOMPARE(s1.name, std::string("Audi Sport Quattro S1 PP"));
        QCOMPARE(engine(s1, "cylinders"), 5.0);
        QCOMPARE(driven(s1), 2.0);
        QVERIFY(!s1.nearMatch);
        QCOMPARE(t.findCar("DiRT Rally", "rpm8250-idle1350-gears6", "rpm8250-idle1350-gears6").key, s1.key);
        // An id of the second game is not the first game's.
        QVERIFY(t.findCar("DiRT Rally", "", "rpm7400-idle1700-gears6").source.empty());
        // An id two cars share: the entry names both and plays the one
        // picked (the Skoda: an inline four); the other car has its own
        // entry under its name (the Subaru: a flat four), for the another
        // car box.
        const CarTable::Match both = t.findCar("DiRT Rally 2.0", "Subaru WRX STI RX or Skoda Fabia Rally", "rpm7400-idle1700-gears6");
        QCOMPARE(both.key, std::string("dirt2:rpm7400-idle1700-gears6"));
        QCOMPARE(both.name, std::string("Subaru WRX STI RX or Skoda Fabia Rally"));
        QCOMPARE(engine(both, "layout"), 0.0);
        QVERIFY(QString::fromStdString(both.notes).contains("Skoda Fabia Rally"));
        const CarTable::Match subaru = t.find("DiRT Rally 2.0", "Subaru WRX STI RX");
        QCOMPARE(subaru.key, std::string("dirt2:Subaru WRX STI RX"));
        QCOMPARE(engine(subaru, "layout"), 2.0);
        QCOMPARE(driven(subaru), 2.0);
        // Every shared id says which car it plays, and that car has an
        // entry of its own in the same game with the same engine (so what
        // the notes say is what plays, and it can be picked back by hand).
        {
            int ids = 0, sharedIds = 0;
            const QRegularExpression plays("This plays the (.+?)\\. For ");
            for (const CarTable::Item& it : t.list())
            {
                if ((it.game != "dirt" && it.game != "dirt2") || it.key.compare(it.game.size() + 1, 3, "rpm") != 0) continue;
                ++ids;
                const CarTable::Match id = t.find(it.game, it.key.substr(it.game.size() + 1));
                QCOMPARE(id.key, it.key);
                const QRegularExpressionMatch m = plays.match(QString::fromStdString(id.notes));
                if (!m.hasMatch()) continue;
                ++sharedIds;
                const CarTable::Match own = t.find(it.game, m.captured(1).toStdString());
                QVERIFY2(!own.source.empty() && own.key != id.key && !own.nearMatch, qPrintable(QString::fromStdString(it.key) + ": no entry for " + m.captured(1)));
                for (const char* k : { "cylinders", "litres", "layout", "turbo" })
                    QVERIFY2(engine(own, k) == engine(id, k), qPrintable(QString::fromStdString(it.key) + ": " + k + " differs from " + m.captured(1)));
            }
            QVERIFY2(ids >= 100, "the DiRT ids are in the table");
            QVERIFY2(sharedIds >= 15, "the shared DiRT ids name the car they play");
        }

        // Project CARS: the game's own name, accents and signs as it writes
        // them or dropped (both sides match on letters and digits alone).
        QCOMPARE(t.findCar("Project CARS", "McLaren P1\xE2\x84\xA2", "McLaren P1\xE2\x84\xA2").key, std::string("pcars:McLaren P1\xE2\x84\xA2"));
        const CarTable::Match megane = t.findCar("Project CARS 2", "Renault M\xC3\xA9gane R.S. 275 Trophy-R", "Renault M\xC3\xA9gane R.S. 275 Trophy-R");
        QCOMPARE(megane.key, std::string("pcars2:Renault M\xC3\xA9gane R.S. 275 Trophy-R"));
        QCOMPARE(driven(megane), 1.0);
        QVERIFY(!megane.nearMatch);
        QCOMPARE(t.find("Project CARS 2", "Renault M\xE9gane R.S. 275 Trophy-R").key, megane.key);   // sent in Latin-1
        // The same car in the two games is two entries, each its own.
        QCOMPARE(t.find("Project CARS", "Sauber C9 Mercedes-Benz").key, std::string("pcars:Sauber C9 Mercedes-Benz"));
        QCOMPARE(t.find("Project CARS 2", "Sauber C9 Mercedes-Benz").key, std::string("pcars2:Sauber C9 Mercedes-Benz"));

        // iRacing: by the car path, with any name or none beside it; by the
        // screen name alone too.
        const CarTable::Match mx5 = t.findCar("iRacing", "Mazda MX-5 Cup", "mx5 mx52016");
        QCOMPARE(mx5.key, std::string("iracing:mx5 mx52016"));
        QCOMPARE(t.findCar("iRacing", "a name the roster never saw", "mx5 mx52016").key, mx5.key);
        QCOMPARE(t.find("iRacing", "Mazda MX-5 Cup").key, mx5.key);
        const CarTable::Match sprint = t.findCar("iRacing", "", "dirtsprint winged 410");
        QCOMPARE(sprint.key, std::string("iracing:dirtsprint winged 410"));
        QCOMPARE(engine(sprint, "cylinders"), 8.0);
        QCOMPARE(engine(sprint, "layout"), 1.0);

        // Richard Burns Rally: by the name; the number sent beside it is
        // not in the table and must not find another car.
        const CarTable::Match mini = t.findCar("Richard Burns Rally", "Mini JCW WRC", "101");
        QCOMPARE(mini.key, std::string("rbr:Mini JCW WRC"));
        QVERIFY(!mini.nearMatch);
        QCOMPARE(driven(mini), 2.0);
        for (const CarTable::Item& it : t.list())
            if (it.game == "rbr")
                for (const char* number : { "1", "13", "101", "206", "911" })
                    QVERIFY2(t.findCar("Richard Burns Rally", it.name, number).key == it.key, it.key.c_str());
        // A name the game's list cuts at 32 characters finds the whole one.
        QCOMPARE(t.find("Richard Burns Rally", "Ford Escort Mk V RS Cosworth Grp").key, std::string("rbr:Ford Escort Mk V RS Cosworth GrpA"));
        QCOMPARE(t.find("Richard Burns Rally", "Ford Escort Mk V RS Cosworth GrpA").key, std::string("rbr:Ford Escort Mk V RS Cosworth GrpA"));
    }

    // Which wheels the engine drives, in the entries written before the
    // table could say so (they all read as rear-driven): the front-drivers
    // and the four-wheel-drive cars say it now, the rear-drivers beside them
    // and the hybrids with an electric front axle still read as rear, and a
    // newer entry that takes its feel from one of them keeps its own wheels.
    void shippedTable_drivenWheelsOfTheOlderEntries()
    {
        QFile f(QString(NULLCAT_SOURCE_DIR) + "/resources/cars.json");
        QVERIFY(f.open(QIODevice::ReadOnly));
        const QJsonObject cars = QJsonDocument::fromJson(f.readAll()).object().value("cars").toObject();
        QVERIFY(cars.size() >= 1440);
        const auto driven = [&cars](const char* key) {
            if (!cars.contains(key)) return -1.0;
            return cars.value(key).toObject().value("driveline").toObject().value("driven").toDouble(0.0);
        };
        for (const char* k : { "ac:abarth500", "ac:ks_abarth_595ss_s2", "ac:alfa_romeo_giulietta_qv", "ac:ks_alfa_mito_qv", "ac:ks_audi_tt_cup",
                               "ams2:Copa Uno", "ams2:Gol Classic B", "ams2:Passat Hot Cars", "ams2:Volkswagen Virtus GTS", "ams2:MINI Cooper JCW" })
            QVERIFY2(driven(k) == 1.0, k);
        for (const char* k : { "ac:ks_audi_sport_quattro", "ac:ks_audi_sport_quattro_rally", "ac:ks_nissan_gtr", "ac:ks_nissan_skyline_r34",
                               "ac:ks_ruf_rt12r_awd", "ac:ks_toyota_celica_st185", "ac:ks_porsche_991_turbo_s",
                               "ams2:Mitsubishi Lancer R", "ams2:Audi V8 quattro DTM", "ams2:Volkswagen Polo RX", "ams2:Lamborghini Veneno Roadster" })
            QVERIFY2(driven(k) == 2.0, k);
        // Rear: the plain ones, the rear-drive twins of the cars above, the
        // racer built on a front-drive road car's name, and the hybrids.
        for (const char* k : { "ac:ks_mazda_787b", "ac:ks_ruf_rt12r", "ac:ks_nissan_gtr_gt3", "ac:ks_lamborghini_huracan_st", "ac:ks_maserati_quattroporte",
                               "ac:ks_porsche_918_spyder", "ac:ks_porsche_919_hybrid_2016", "ac:ks_toyota_ts040", "ac:ks_audi_r18_etron_quattro",
                               "ams2:Copa Montana", "ams2:Audi R8 V10 GT", "ams2:Lamborghini Revuelto", "ams2:Copa Fusca" })
            QVERIFY2(driven(k) == 0.0, k);
        // Newer entries that borrow the feel of a front- or four-wheel-drive
        // entry and are rear-driven themselves.
        for (const char* k : { "pcars:BMW 320 TC", "pcars2:BMW 320 TC (E90)", "pcars2:Porsche Carrera GT", "iracing:bmwm2g87" })
            QVERIFY2(driven(k) == 0.0, k);
        // ...and one that is the same wheels as its base says so still.
        QCOMPARE(driven("iracing:rufrt12r awd"), 2.0);
        QCOMPARE(driven("rbr:Lada Kalina RC2 GrpA"), 1.0);
        for (auto it = cars.begin(); it != cars.end(); ++it)
        {
            const double d = it.value().toObject().value("driveline").toObject().value("driven").toDouble(0.0);
            QVERIFY2(d == 0.0 || d == 1.0 || d == 2.0, qPrintable(it.key()));
        }
    }

    void shippedTable_parses()
    {
        const QString path = QString(NULLCAT_SOURCE_DIR) + "/resources/cars.json";
        CarTable t;
        QVERIFY2(t.loadStock(path.toStdString()), "resources/cars.json missing or unreadable");
        QVERIFY2(t.stockCount() >= 1440, "the shipped table lost cars");
        QCOMPARE(t.find("AssettoCorsa", "ks_mazda_787b").source, std::string("stock"));
        QCOMPARE(t.find("Automobilista2", "Lotus 98T").source, std::string("stock"));
        QCOMPARE(t.find("Automobilista2", "McLaren MP4/4").source, std::string("stock"));
        // SimHub names AC cars by display name: the shipped names are the
        // game's own (ui_car.json), so that path lands too.
        QCOMPARE(t.find("AssettoCorsa", "Mazda 787B").key, std::string("ac:ks_mazda_787b"));
        QCOMPARE(t.find("AssettoCorsa", "Nissan 370z Nismo").key, std::string("ac:ks_nissan_370z"));
        QCOMPARE(t.find("AssettoCorsa", "Ferrari F40").key, std::string("ac:ferrari_f40"));
        // AMS2 keys are the game's own strings (SimHub's car list), with an
        // aero variant folding onto its base car.
        QCOMPARE(t.find("Automobilista2", "BMW M3 Sport Evo Group A").source, std::string("stock"));
        QCOMPARE(t.find("Automobilista2", "Porsche 963 - Low Downforce").key, std::string("ams2:Porsche 963"));
        QCOMPARE(t.find("Automobilista2", "Formula USA 2023 - Speedway").key, std::string("ams2:Formula USA 2023"));
        QCOMPARE(t.find("Automobilista2", "McLaren MP4_4 - Low Downforce").key, std::string("ams2:McLaren MP4/4"));
        QCOMPARE(t.find("Automobilista2", "Fusca 1 Hot Cars").source, std::string("stock"));
        QVERIFY(t.find("Automobilista2", "Some Car - Low Downforce").source.empty());
        // Names the sim gives that the roster first missed, and the Minis
        // driving their front wheels; another suffix after the Mini's year
        // lands on it as a near match.
        {
            const CarTable::Match b = t.find("Automobilista2", "MINI Cooper S 1965 B");
            QCOMPARE(b.key, std::string("ams2:MINI Cooper S 1965 B"));
            QVERIFY(!b.nearMatch);
            for (const char* mini : { "MINI Cooper S 1965 B", "MINI Cooper S 1965", "MINI Cooper S" })
                QCOMPARE(t.find("Automobilista2", mini).entry.value("driveline").toObject().value("driven").toDouble(-1), 1.0);
            const CarTable::Match c = t.find("Automobilista2", "MINI Cooper S 1965 C");
            QCOMPARE(c.key, std::string("ams2:MINI Cooper S 1965"));
            QVERIFY(c.nearMatch);
            QCOMPARE(t.find("Automobilista2", "Porsche 911 GT3 Cup 4.0").key, std::string("ams2:Porsche 911 GT3 Cup 4.0"));
            QVERIFY(!t.find("Automobilista2", "Porsche 911 GT3 Cup 4.0").nearMatch);
        }
        // The sim names the trophy truck in the plural (its class name). The
        // entry was singular and never matched: the extra letter is not a
        // whole word, so the near match could not catch it either.
        {
            const CarTable::Match tt = t.find("Automobilista2", "Super Trophy Trucks");
            QCOMPARE(tt.key, std::string("ams2:Super Trophy Trucks"));
            QVERIFY(!tt.nearMatch);
            // The singular (SimHub's car list writes it so) still lands on it.
            QCOMPARE(t.find("Automobilista2", "Super Trophy Truck").key, std::string("ams2:Super Trophy Trucks"));
            // The sim's Formula V8 Gen2 name has a model suffix and lands on
            // its base car as a near match (seen in the logs, 2026-10-23).
            const CarTable::Match fv8 = t.find("Automobilista2", "Formula V8 Gen2 Model1");
            QCOMPARE(fv8.key, std::string("ams2:Formula V8 Gen2"));
            QVERIFY(fv8.nearMatch);
        }
        // Every entry has the five sections, notes, and never routes; every
        // key in a section is one the car owns (carKeys for that tile);
        // the keys are unique per game once normalised (two entries that
        // normalise alike would silently collapse to one); and every entry
        // applied over a fresh one-axis rig validates clean, so the table
        // can never put a value the strip refuses into a rig.
        QFile f(path); QVERIFY(f.open(QIODevice::ReadOnly));
        const QJsonObject root = QJsonDocument::fromJson(f.readAll()).object();
        const QJsonObject cars = root.value("cars").toObject();
        const QStringList games = root.value("games").toObject().keys();   // every entry under a declared game
        const std::pair<const char*, const char*> sections[] = {
            { "engine", haptics::effectInfo(haptics::Effect::Engine).key }, { "limiter", "limiter" },
            { "driveline", "driveline" }, { "abs", "abs" }, { "tc", "tc" } };
        QTemporaryDir dir; QVERIFY(dir.isValid());
        Config base; QVERIFY(base.load((dir.path() + "/config.json").toStdString()));   // a fresh one-axis rig
        QVERIFY(base.get().validate().empty());
        std::set<std::string> seen;
        int n = 0;
        for (auto it = cars.begin(); it != cars.end(); ++it, ++n)
        {
            const QJsonObject e = it.value().toObject();
            for (const auto& [section, tile] : sections)
            {
                QVERIFY2(e.value(section).isObject(), qPrintable(it.key() + ": " + section));
                const QJsonObject o = e.value(section).toObject();
                QVERIFY2(!o.contains("routes"), qPrintable(it.key() + ": routes in " + section));
                const std::vector<std::string> keys = CarTable::carKeys(tile);
                for (auto kt = o.begin(); kt != o.end(); ++kt)
                    QVERIFY2(std::find(keys.begin(), keys.end(), kt.key().toStdString()) != keys.end(),
                             qPrintable(it.key() + ": " + section + "." + kt.key() + " is not a car-owned key"));
            }
            QVERIFY2(e.value("notes").isString() && !e.value("notes").toString().isEmpty(), qPrintable(it.key() + ": notes"));
            QVERIFY2(games.contains(it.key().section(':', 0, 0)), qPrintable(it.key() + ": not under a game the table declares"));
            const std::string key = it.key().toStdString();
            const size_t colon = key.find(':');
            const std::string nk = key.substr(0, colon) + ":" + CarTable::normalise(key.substr(colon + 1));
            QVERIFY2(seen.insert(nk).second, qPrintable(it.key() + ": normalises like another entry"));
            AppConfig c = base.get();
            Config::readHapticsObject(CarTable::toHapticsObject(e), c);
            const std::vector<std::string> errs = c.validate();
            QVERIFY2(errs.empty(), qPrintable(it.key() + ": " + QString::fromStdString(errs.empty() ? "" : errs[0])));
        }
        QCOMPARE(n, t.stockCount());
    }
};

QTEST_MAIN(TestCarTable)
#include "TestCarTable.moc"
