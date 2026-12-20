// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// ============================================================
// WebServer.h
//
// Embedded HTTP + WebSocket server using cpp-httplib.
// Runs in its own thread at normal priority - completely
// isolated from the RT loop by the command queue.
//
// Serves (core set; config, toggle and lifecycle endpoints are
// registered in WebServer.cpp):
//   GET  /          → web/index.html
//   GET  /app.js    → web/app.js
//   GET  /api/status → JSON snapshot (polled fallback)
//   WS   /ws        → 10Hz state push (JSON)
//   POST /api/start      → start the control loop
//   POST /api/stop       → stop control loop
//   POST /api/estop      → set emergency stop
//   POST /api/estop/release → clear emergency stop
//   POST /api/home       → enqueue StartHoming (all axes)
//   POST /api/park       → enqueue StartPark
//   POST /api/reset-fault → clear fault lockout
//
// Thread safety:
//   All state reads go through MotionController::getMotionStatus()
//   (shared_mutex protected snapshot) and ControlLoop::getStats()
//   (shared_mutex). Commands go through enqueueCommand() or the
//   atomic setEmergencyStop(). No direct access to RT state.
// ============================================================

#include "MotionController.h"
#include "AxisKind.h"
#include "ControlLoop.h"
#include "EtherCATMaster.h"
#include "Config.h"
#include "Logging.h"
#include "EffectStatus.h"
#include "HapticsProfiles.h"
#include "CarTable.h"
#include "HapticsPresets.h"
#include "ShakerBank.h"

#include <string>
#include <thread>
#include <atomic>
#include <random>
#include <functional>
#include <mutex>
#include <ctime>
#include <chrono>
#include <vector>
#include <map>

// Forward declaration - avoids pulling the heavy httplib.h into every TU
// that includes WebServer.h.
namespace httplib { class Server; }

class WebServer
{
public:
    WebServer();
    ~WebServer();

    // Call before start(). webRoot is the path to the web/ directory.
    void setComponents(MotionController* motion,
                       ControlLoop*      loop,
                       EtherCATMaster*   master,
                       const AppConfig*  config);

    void setWebRoot(const std::string& path)    { m_webRoot    = path; }
    // Path to config.json - enables GET/POST /api/config (passthrough save).
    void setConfigPath(const std::string& path) { m_configPath = path; }
    // The shipped car table (cars.json beside the executable). Set before
    // start(); the user layer is found beside the config.
    void setCarTablePath(const std::string& path) { m_stockCarsPath = path; }
    // The shipped starting points (presets.json beside the executable, like
    // cars.json). Set before start(); missing = none offered.
    void setPresetsPath(const std::string& path)  { m_presetsPath = path; }
    // Telemetry handle - lets /api/status report the receiving indicator.
    void setTelemetry(TelemetryInput* s)              { m_telemetry     = s; }
    // The shaker sound card (status, device list, tone test); may be null.
    void setShakerOutput(haptics::ShakerBank* s)      { m_shakers       = s; }
    // A saved card list's levels, to the cards that are playing: the one
    // way in for the web's host save and the desktop's settings window
    // (ShakerBank::applyCardLevels has the rule). Any thread. Returns how
    // many cards took one.
    int applyCardLevels(const std::vector<AppConfig::AudioDevice>& cards)
    { return m_shakers ? m_shakers->applyCardLevels(haptics::ShakerBank::specsFrom(cards)) : 0; }
    // host.json and the restart it may be waiting for, as GET /api/meta
    // reports it: a web save that needs one, or a file newer than the last
    // one this process wrote or took. For the desktop's settings window,
    // which writes host.json itself: asked BEFORE its save...
    bool hostRestartPending() const;
    // ...and called after a save of its that needs no restart (a sound
    // card's level alone) when nothing was waiting before: the file as it
    // is now is taken, so its new time does not read as an edit to pick up.
    void hostFileTaken();
    void setPort(int port)                      { m_port       = port; }
    // Bind address. Defaults to 127.0.0.1 (loopback - no firewall prompt).
    // Set to "0.0.0.0" to allow remote access (RPi headless, phone, etc.)
    void setBindAddr(const std::string& addr)   { m_bindAddr   = addr; }
    // Extra Host-header names the operator allows (host.json webAllowedHosts,
    // e.g. an mDNS name). Local interface addresses + localhost forms are
    // always allowed; this only appends.
    void setAllowedHosts(std::vector<std::string> hosts) { m_extraHosts = std::move(hosts); }

    // ---- JSON text helpers for the hand-built status (public statics:
    // unit-tested). jsonStr escapes quote, backslash and every control
    // character; jsonDouble prints a non-finite value as 0 (JSON has no
    // nan or inf, and one in the text made the whole status unparseable).
    static std::string jsonStr(const std::string& s);
    static std::string jsonDouble(double v, int prec = 2);

    // ---- Host-header validation helpers (public statics: unit-tested) ----
    // Hostname part of a Host header, lowercased, port stripped. Handles
    // "name", "name:port", "1.2.3.4:port", "[::1]:port".
    static std::string hostHeaderName(const std::string& hostHeader);
    // True for loopback, RFC1918, IPv4 link-local, IPv6 loopback/link-local/
    // ULA - i.e. a client on the local machine or a private LAN. Gates the
    // destructive endpoints (/api/shutdown, /api/restart): they must never be
    // driveable from a non-private source address.
    static bool isPrivateClientAddr(const std::string& addr);

    void setOnStopRequested(std::function<void()> cb)         { m_onStopRequested  = std::move(cb); }
    // GPIO panel LED self-test trigger (wired to GpioPanel in main_headless).
    void setOnLedTest(std::function<void()> cb)               { m_onLedTest       = std::move(cb); }
    // Reload the AppConfig from disk (host.json/rig.json). Called by the
    // init worker before re-applying config to the motion controller, so a
    // web save made while EtherCAT was up takes effect on the NEXT
    // Initialize. The Qt build reloads via its file watcher; the headless
    // build has no watcher, so WITHOUT this hook a Pi re-init silently
    // applied the boot-time config - saved axes/settings looked dead until
    // a full service restart (found on the bench, 0.9.5 beta).
    void setConfigReloader(std::function<bool()> cb)          { m_configReloader   = std::move(cb); }
    // exitCode 0 = clean quit (watchdog does not relaunch)
    // exitCode 2 = restart requested (watchdog relaunches after 500ms)
    void setOnExitRequested(std::function<void(int)> cb)  { m_onExitRequested     = std::move(cb); }

    // Pi click-updater hook: launch the updater for a bare "x.y.z" version
    // string (endpoint-sanitized; the hook must sanitize again). Returns ""
    // on success or a human-readable error. Left unset on builds that
    // update by other means (Windows: the release zip) -- the endpoint
    // then refuses with a clear message.
    void setUpdateStarter(std::function<std::string(const std::string&)> fn)
    { m_onUpdateStart = std::move(fn); }

    bool start();
    void stop();
    bool isRunning() const { return m_running.load(); }

    // Trigger the async EtherCAT init / de-init on the shared worker thread.
    // Used by the web endpoints AND the GPIO panel (single init path). Return
    // false if not currently possible (components missing, already
    // operational/initialized, or a request is in flight).
    bool requestInit();
    bool requestDeinit();
    // Why the last requestInit/requestDeinit returned false. Set on every
    // refusal path so the caller can report ONE true reason instead of a
    // list of maybes.
    std::string lastRefusal() const;

    // The command table: every command a surface can press (the HID button
    // boxes, the GPIO panel, the page's keys) runs through here by name,
    // the same code its HTTP route runs: one place for the guards and the
    // reply. A reader in this process calls it directly, so the web token
    // stays a gate for the network alone. The reply is the route's: 200 or
    // 400 and its JSON body; 404 for a name the table does not know (the
    // power and update endpoints are routes only, never commands). Filled
    // in start() before the server thread exists; callable from any thread
    // from then on, with or without the listener up.
    struct CommandReply { int status = 404; std::string body; };
    CommandReply runCommand(const std::string& cmd);

    // Per-drive BELT mask from config, consumed by the StatusModel
    // aggregate derivations (buildStatusJson + belts-toggle). A belt is a
    // belt-typed torque axis (Stage C re-key): torque mode alone must not
    // classify an axis as a belt, or the 0.9.5 device family (shifter,
    // pedal) would be gripped by the belts controls.
    // Returns the number of config drives written (clamped to MAX_DRIVES).
    int beltAxisMask(bool out[]) const
    {
        int n = m_config ? static_cast<int>(m_config->drives.size()) : 0;
        if (n > MAX_DRIVES) n = MAX_DRIVES;
        for (int i = 0; i < n; ++i)
        {
            const AxisCaps c = axisCaps(m_config->drives[i].axisType,
                                        m_config->drives[i].mode);
            out[i] = c.beltType && c.torqueMode;
        }
        return n;
    }

    // Per-drive DEVICE mask (shifter/pedal families), the device-toggle's
    // twin of beltAxisMask.
    int deviceAxisMask(bool out[]) const
    {
        int n = m_config ? static_cast<int>(m_config->drives.size()) : 0;
        if (n > MAX_DRIVES) n = MAX_DRIVES;
        for (int i = 0; i < n; ++i)
            out[i] = axisCaps(m_config->drives[i].axisType,
                              m_config->drives[i].mode).isDevice();
        return n;
    }

    // Platform-specific physical-button backend.
    // The web wizard's capture flow and the hot-apply notification route
    // through these; the WebServer itself stays platform-agnostic. Unset
    // hooks degrade gracefully (capture reports no backend; save still works).
    struct ButtonBackendHooks
    {
        std::function<bool()>        armCapture;      // arm one-shot capture of the next press
        std::function<std::string()> pollCapture;     // JSON {"captured":...}
        std::function<void()>        bindingsChanged; // buttons.json saved -> hot-apply
    };
    void setButtonHooks(ButtonBackendHooks h) { m_buttonHooks = std::move(h); }
    bool isInitBusy() const { return m_initBusy.load(); }

    int port() const { return m_port; }

private:
    MotionController* m_motion  = nullptr;
    ControlLoop*      m_loop    = nullptr;
    EtherCATMaster*   m_master  = nullptr;
    const AppConfig*  m_config  = nullptr;
    TelemetryInput*      m_telemetry  = nullptr;

    std::string m_webRoot   = "web";
    std::string m_configPath;          // config.json path (for /api/config)
    // /api/meta reports <ns>PendingRestart. Server-owned so the pill survives
    // page reloads / multiple clients. A namespace is pending when (a) a web
    // save changed something this process has not picked up (rig: anything
    // outside the live-applied haptics/device tuning, cleared on Initialize;
    // host: anything, cleared only by a restart), or (b) the file's mtime is
    // newer than the last one this process wrote or loaded (an external
    // edit). Unchanged saves are not written, so they never light the pill.
    time_t      m_processStart = ::time(nullptr);
    std::atomic<bool>      m_rigNeedsInit{false};
    std::atomic<bool>      m_hostNeedsRestart{false};
    std::atomic<long long> m_rigKnownMtime{0};    // 0 = use m_processStart
    std::atomic<long long> m_hostKnownMtime{0};
    ButtonBackendHooks m_buttonHooks;
    std::map<std::string, std::function<CommandReply()>> m_commands;   // see runCommand
    void fillCommandTable();                                              // start(), before its thread
    CommandReply enqueueMotion(MotionCommand::Type type, int axisIndex);   // for the RT thread; -1: every axis
    int         m_port      = 8080;
    std::string m_bindAddr  = "127.0.0.1";

    std::thread       m_thread;
    std::atomic<bool> m_running{false};

    // Sticky per-sim effect status (effectstatus.json): sampled from the
    // published status at a few Hz on its own thread (no browser needed),
    // saved when dirty every few seconds and at stop().
    EffectStatus      m_effectStatus;
    std::thread       m_statusThread;
    void sampleEffectStatus();

    // Haptics profiles (profiles.json): named copies of the rig haptics
    // object with car/game bindings; the sampler switches on identity.
    HapticsProfiles   m_profiles;
    haptics::ShakerBank*   m_shakers = nullptr;
    // One reader or writer of rig.json at a time: every server-side apply
    // writes it under this, and every read of it (a profile snapshot, save
    // for this car, the Test endpoint, the follow switch) takes it too, so
    // none can read a half-written file. Never held across a motion
    // command or another lock; mutable for the const readers.
    mutable std::mutex m_profilesIo;
    // One host save at a time: the file write and the card levels it
    // applies stay one step (two saves at once could leave the file with
    // one level and the card playing the other).
    std::mutex m_hostIo;
    // The pending rule of GET /api/meta for one file (see m_rigNeedsInit).
    bool filePending(const char* which, bool flag, long long known) const;
    std::string       m_lastIdentity;        // "car|game" last looked up
    bool loadProfile(const std::string& name, std::string& err);
    bool snapshotProfile(const std::string& name, std::string& err);
    // Merge a (partial) haptics object over the live set: rig.json first,
    // then staged live. Caller holds m_profilesIo.
    bool applyHapticsObjectLocked(const QJsonObject& h, std::string& err, bool* changed = nullptr);

    // Car table (cars.json shipped beside the executable + cars.local.json
    // beside the config): the entry for the car the sim names, applied by
    // the sampler when the strip follows the car, or on request.
    CarTable          m_cars;
    std::string       m_stockCarsPath;
    // car = the name the sim shows (what profiles bind to), carId = its
    // stable id when the plugin sends one; the table is looked up by the
    // id first, then the name, and a saved entry files under the id.
    // defaults: the car has no entry and follow car put its tiles on the
    // defaults (until the next car, or a pull, save or profile load).
    // described / typed: what the sender says about such a car, its engine
    // (protocol 1.11 eng*) and its type of car (carType), has been put on
    // top of the defaults, once per car.
    // ...and the starting point in force for the car (type) and where it
    // came from (typeFrom: "game" the sender's type of car, "you" applied
    // from the page; "" none), so the row can say what plays and why.
    struct CarState { CarTable::Match match; std::string car, carId, game; bool applied = false; bool defaults = false;
                      bool described = false; bool typed = false; std::string type, typeFrom; };
    CarState          m_carState;            // guarded by m_carMx
    mutable std::mutex m_carMx;              // mutable: read by the const status builder
    // Bumps on every rewrite of the live haptics set: the server's own (a
    // car entry, the car defaults, a starting point, a profile) and a web
    // save that changed rig.json (the saving page takes the new value from
    // the reply), so every page can refresh its copy. GET /api/rig hands it
    // out with the file (X-Nullcat-Gen) and POST /api/rig refuses a save
    // made against an older one (409), so a page with unsaved edits can
    // never write a stale copy over an apply or another page's save.
    // Starts at a value of its own each run, never 0: a page that loaded
    // its copy before a restart can never match the new run's count.
    std::atomic<int>  m_carGen{ static_cast<int>(std::random_device{}() & 0x3fffffffu) | 0x1000 };
    // The table's memory of the car it last acted on by itself: the
    // identity, and whether the tiles carry its entry (applied) or the
    // defaults. Unlike m_lastIdentity it survives a stream dropout, so a
    // pause (the plugin goes quiet) and the same car coming back is not a
    // new car: the strip follows CAR CHANGES, never a returning stream, or
    // a tweak made in the pits would be undone on unpause. Kept beside the
    // rig config (carstate.json) so a restart is no new car either: the
    // same car keeps its tiles as they are (tuned by hand since, perhaps),
    // whether it got an entry or the defaults, and the car row reads the
    // same. Guarded by m_carMx; written outside it.
    struct CarMemory { std::string ident; bool applied = false; bool defaults = false;
                       bool described = false; bool typed = false; std::string type, typeFrom; };
    CarMemory         m_carMem;
    void loadCarMemory();                       // start(): carstate.json, else the older cardefaults.txt
    // A car on the defaults: the sender's engine description and type of
    // car on top, once per car (status thread, after carIdentity).
    void senderCarFacts(const TelemetryData& td);
    // The starting point in force on the tiles, a car named or not, and
    // where it came from ("game", "you", "last car": the game's, for the
    // car before); remembered with the car (carstate.json).
    void setCarType(const std::string& type, const std::string& from);
    // Direct telemetry (protocol 1.9): the rig's choice for the channel
    // sender's direct source, -1 = left to the sender, 0 off, 1 on. Kept
    // in senderstate.json beside the rig config (machine state, so a page
    // save never touches it). The status thread asks the sender, at most
    // once a second, whenever it reports otherwise.
    std::atomic<int>     m_directWant{-1};
    std::atomic<int64_t> m_directAskedMs{0};
    void loadSenderState();
    bool saveSenderState();
    void serviceDirectTelemetry(bool now);
    void saveCarMemory(const CarMemory& mem);
    // The car row's flags; remembered too when the car is the one the
    // table acted on, so a restart reads the row the same.
    void setCarFlags(bool applied, bool defaults);
    void carIdentity(const std::string& game, const std::string& car, const std::string& carId, bool mayApply);
    CarTable::Match findCar(const std::string& game, const std::string& car, const std::string& carId) const;
    std::string carKeyFor(const std::string& game, const std::string& car, const std::string& carId) const;
    // changed (optional): whether the set moved (only then is the apply
    // generation bumped)
    bool applyCarEntry(const CarTable::Match& m, std::string& err, bool* changed = nullptr);
    bool applyCarDefaults(std::string& err, bool* changed = nullptr);
    bool followCarEnabled() const;

    // Starting points (presets.json beside the executable): a type of car's
    // slip, road, kerb, wheels and impacts settings, merged over the live
    // set like a car entry; never routes, master or the settings the car
    // table owns.
    HapticsPresets    m_presets;
    std::string       m_presetsPath;
    bool applyPreset(const std::string& name, std::string& err);

    // Set inside the server thread once svr is constructed; used by stop()
    // to call svr.stop() and unblock svr.listen().
    std::atomic<httplib::Server*> m_svr{nullptr};

    // Async init - pre-created thread waits for signal, runs initializeAndEnterOp,
    // then waits again. Avoids cold thread creation at click time.
    std::thread            m_initThread;
    std::atomic<bool>      m_initBusy{false};
    std::string            m_initLastError;
    std::string            m_lastRefusal;      // guarded by m_initMutex
    mutable std::mutex     m_initMutex;   // mutable: lastRefusal() is const
    std::condition_variable m_initCv;
    bool                   m_initRequested{false};
    bool                   m_deinitRequested{false};  // de-init: drives OP→INIT, master closed
    bool                   m_initThreadStop{false};

    std::function<void()>        m_onStopRequested;
    std::function<void()>        m_onLedTest;
    std::function<bool()>        m_configReloader;
    std::function<void(int)> m_onExitRequested;
    std::function<std::string(const std::string&)> m_onUpdateStart;

    // ---- Host-header allowlist (DNS-rebinding defense) ----
    // A request is served only when its Host header names this machine:
    // localhost forms, the configured bind address, any address currently on
    // a local interface, or an operator-listed name. A rebinding page carries
    // its OWN hostname in Host, which can never match. Fail-closed: rejected
    // requests get 421 before any handler runs.
    bool hostAllowed(const std::string& hostHeader);
    // Current local interface addresses (getifaddrs / GetAdaptersAddresses).
    static std::vector<std::string> collectLocalAddrs();
    std::mutex               m_hostCacheMutex;
    std::vector<std::string> m_localAddrs;       // cached; rescanned on miss
    std::chrono::steady_clock::time_point m_lastAddrScan{};
    std::vector<std::string> m_extraHosts;       // webAllowedHosts (host.json)

    void setRefusal(const char* why);

    // Builds the JSON status string pushed over WebSocket and returned by /api/status
    std::string buildStatusJson() const;

    // Reads a file from m_webRoot and returns its contents.
    // Returns empty string if the file cannot be opened.
    std::string readWebFile(const std::string& filename) const;

    // Returns MIME type for common web extensions.
    static const char* mimeType(const std::string& filename);
};
