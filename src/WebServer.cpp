// SPDX-FileCopyrightText: 2026 Tim Palmgren (Ø Werks) <tim@zerowerks.co.nz>
// SPDX-License-Identifier: GPL-3.0-or-later
// ============================================================
// WebServer.cpp - embedded HTTP + WebSocket control/status
// server. Endpoint contracts and threading notes in WebServer.h.
// ============================================================

// httplib uses platform sockets - suppress Windows warnings
#ifdef _WIN32
#  define WIN32_LEAN_AND_MEAN
#  define NOMINMAX
#  define _WINSOCK_DEPRECATED_NO_WARNINGS
#endif

#include "WebServer.h"
#include <cmath>
#include "httplib.h"
#include "Logging.h"
#include "StatusModel.h"   // shared canonical status (additive emit)
#include "A6FaultCodes.h"  // decoded fault names on the drive cards
#include "CommissioningMode.h"  // test-mode plan builders (/api/test/*)
#include "AxisKind.h"           // axis classification authority
#include "HapticsHelp.h"        // each haptic setting's hover text (schema "help")
#include "SupportRedact.h"      // the web password blanked in the support bundle
#include <QJsonDocument>   // /api/test/start body parsing
#include <QJsonObject>
#include <QJsonArray>
#include <QSaveFile>
#include "SdoWorker.h"     // IGBT temp readout for the drive cards (OP-time round-robin poll)
#include "DriveProvisioner.h" // role check: drive-resident params vs axis role (PreOp, read-only)
#include <vector>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <chrono>
#include <sys/stat.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <regex>
#include <algorithm>
#include <map>
#include <set>

// Local interface enumeration for the Host-header allowlist.
#ifdef _WIN32
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  include <iphlpapi.h>
#  pragma comment(lib, "iphlpapi.lib")
#else
#  include <ifaddrs.h>
#  include <netinet/in.h>
#  include <arpa/inet.h>
#endif

// ---- JSON helpers (no external dependency) ----

// A JSON string: quote, backslash and every control character escaped
// (the short forms where JSON has them, \u00XX for the rest). A raw
// control character from a sender's car name made the whole status
// unparseable, and the page's poll loop swallowed the error.
std::string WebServer::jsonStr(const std::string& s)
{
    std::string out;
    out.reserve(s.size() + 2);
    out += '"';
    for (char c : s)
    {
        const unsigned char u = static_cast<unsigned char>(c);
        if      (c == '"')  out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else if (c == '\t') out += "\\t";
        else if (c == '\b') out += "\\b";
        else if (c == '\f') out += "\\f";
        else if (u < 0x20)
        {
            char buf[8];
            snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(u));
            out += buf;
        }
        else                out += c;
    }
    out += '"';
    return out;
}

static std::string jsonBool(bool v)  { return v ? "true" : "false"; }
static std::string jsonInt(int v)    { return std::to_string(v); }
// A number with prec decimals. JSON has no nan or inf: a non-finite value
// prints as 0 (the page reads every number as (+v||0), so 0 is what it
// would have shown; "nan" in the text broke the whole status instead).
std::string WebServer::jsonDouble(double v, int prec)
{
    if (!std::isfinite(v)) v = 0.0;
    char buf[32];
    snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return buf;
}

// Sibling file in the same directory as the config.json anchor (host.json / rig.json).
static std::string siblingFile(const std::string& anchor, const char* name)
{
    auto pos = anchor.find_last_of("/\\");
    std::string dir = (pos == std::string::npos) ? std::string() : anchor.substr(0, pos + 1);
    return dir + name;
}

static long long fileMtime(const std::string& path)
{
    struct stat st{};
    return (::stat(path.c_str(), &st) == 0) ? static_cast<long long>(st.st_mtime) : 0;
}

static bool readWholeFile(const std::string& path, std::string& out)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return true;
}

// A file written whole or not at all: QSaveFile writes a temporary of its
// own beside it (two saves of one file at once never share one), flushes
// it to disk and renames it over the target on commit; a failed attempt
// leaves the old file as it was and no temporary behind. Retried for a
// moment: on Windows a reader (antivirus, the desktop app's file watcher)
// holding the target for a few tens of ms after the last write fails the
// replace with a sharing violation.
static bool writeFileAtomic(const std::string& path, const QByteArray& data)
{
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        QSaveFile f(QString::fromStdString(path));
        if (f.open(QIODevice::WriteOnly) && f.write(data) == data.size() && f.commit()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return false;
}

// Structural JSON equality (key order and number formatting do not count),
// so a save that changes nothing is recognised as such and not written.
static bool jsonEqual(const std::string& a, const std::string& b)
{
    const QJsonDocument da = QJsonDocument::fromJson(QByteArray::fromStdString(a));
    const QJsonDocument db = QJsonDocument::fromJson(QByteArray::fromStdString(b));
    if (da.isNull() || db.isNull()) return false;
    return da == db;
}

// A belt's g shape: applied live on save (MotionController::stageBeltG).
// The belt's source, torque range and guards are not in it: they wait for
// an Initialize.
static const char* const kBeltGLiveKeys[] = { "beltGMode", "beltGSway", "beltGSwayMix", "beltGHeave", "beltGHeaveMix",
                                              "beltGFromG", "beltGFullG", "beltGCurve", "beltGSmoothMs", "beltGCrashPct" };

// True when two rig bodies differ ONLY in the parts the running process
// applies live on save (haptics tuning, per-device feel, a belt's g shape,
// the shakers' EQ and compressor), i.e. nothing that needs an Initialize
// changed. Unparseable bodies count as "needs init".
static bool rigDiffIsLiveOnly(const std::string& oldBody, const std::string& newBody)
{
    auto strip = [](const std::string& s, QJsonObject& out) -> bool
    {
        const QJsonDocument d = QJsonDocument::fromJson(QByteArray::fromStdString(s));
        if (!d.isObject()) return false;
        out = d.object();
        QJsonObject g = out.value("global").toObject();
        g.remove("haptics");
        g.remove("shakerShaping");
        out.insert("global", g);
        QJsonArray axes = out.value("axes").toArray();
        for (int i = 0; i < axes.size(); ++i)
        {
            QJsonObject a = axes.at(i).toObject();
            a.remove("device");
            for (const char* k : kBeltGLiveKeys) a.remove(QLatin1String(k));
            axes.replace(i, a);
        }
        out.insert("axes", axes);
        return true;
    };
    QJsonObject a, b;
    if (!strip(oldBody, a) || !strip(newBody, b)) return false;
    return a == b;
}

// True when two rig bodies differ in a setting the car table owns (the
// car-owned keys of the engine, limiter, driveline, ABS and TC tiles, see
// CarTable::carKeys): after such a save the tiles no longer carry the car's
// entry. An unparseable body counts as changed.
static bool carOwnedKeysChanged(const std::string& oldBody, const std::string& newBody)
{
    const QJsonDocument da = QJsonDocument::fromJson(QByteArray::fromStdString(oldBody));
    const QJsonDocument db = QJsonDocument::fromJson(QByteArray::fromStdString(newBody));
    if (!da.isObject() || !db.isObject()) return true;
    const QJsonObject ha = da.object().value("global").toObject().value("haptics").toObject();
    const QJsonObject hb = db.object().value("global").toObject().value("haptics").toObject();
    for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
    {
        const char* tile = haptics::effectInfo(i).key;
        const QJsonObject ta = ha.value(tile).toObject(), tb = hb.value(tile).toObject();
        for (const std::string& k : CarTable::carKeys(tile))
            if (ta.value(QString::fromStdString(k)) != tb.value(QString::fromStdString(k))) return true;
    }
    return false;
}

// Who owns host.json on THIS build. Keyed off HAS_QT_CONFIG (a native config UI
// is compiled in), NOT the OS - so a future headless x86/Windows NUC build,
// which omits the Qt config UI, correctly reports "web" and lets the browser
// edit host fields. PC (Qt) = "native"; headless (Pi, or headless NUC) = "web".
static const char* hostOwner()
{
#ifdef HAS_QT_CONFIG
    return "native";
#else
    return "web";
#endif
}

// ============================================================

// ============================================================
// Host-header allowlist (DNS-rebinding defense; see WebServer.h)
// ============================================================

std::string WebServer::hostHeaderName(const std::string& hostHeader)
{
    std::string h = hostHeader;
    // Trim surrounding whitespace.
    while (!h.empty() && (h.front() == ' ' || h.front() == '\t')) h.erase(0, 1);
    while (!h.empty() && (h.back()  == ' ' || h.back()  == '\t')) h.pop_back();
    if (h.empty()) return h;

    if (h.front() == '[')
    {
        // Bracketed IPv6 literal: "[::1]" or "[::1]:8080".
        const size_t close = h.find(']');
        h = (close == std::string::npos) ? std::string() : h.substr(1, close - 1);
    }
    else
    {
        // Strip ":port" - but a bare (non-bracketed) IPv6 literal has multiple
        // colons and carries no port; leave it whole.
        const size_t first = h.find(':');
        if (first != std::string::npos && h.find(':', first + 1) == std::string::npos)
            h.erase(first);
    }
    std::transform(h.begin(), h.end(), h.begin(),
                   [](unsigned char c) { return (char)std::tolower(c); });
    return h;
}

bool WebServer::isPrivateClientAddr(const std::string& addr)
{
    in6_addr a6{};
    if (inet_pton(AF_INET6, addr.c_str(), &a6) == 1)
    {
        if (IN6_IS_ADDR_LOOPBACK(&a6) || IN6_IS_ADDR_LINKLOCAL(&a6)) return true;
        const unsigned char* b = (const unsigned char*)&a6;
        if ((b[0] & 0xFE) == 0xFC) return true;                    // ULA fc00::/7
        if (IN6_IS_ADDR_V4MAPPED(&a6))                             // ::ffff:a.b.c.d
            return isPrivateClientAddr(std::to_string(b[12]) + "." + std::to_string(b[13])
                                       + "." + std::to_string(b[14]) + "." + std::to_string(b[15]));
        return false;
    }
    in_addr a4{};
    if (inet_pton(AF_INET, addr.c_str(), &a4) != 1) return false;  // unparseable: fail closed
    const uint32_t ip = ntohl(a4.s_addr);
    return (ip >> 24) == 127                                       // loopback
        || (ip >> 24) == 10                                        // 10/8
        || (ip >> 20) == (172u << 4 | 1u)                          // 172.16/12
        || (ip >> 16) == (192u << 8 | 168u)                        // 192.168/16
        || (ip >> 16) == (169u << 8 | 254u);                       // link-local
}

std::vector<std::string> WebServer::collectLocalAddrs()
{
    std::vector<std::string> out;
#ifdef _WIN32
    ULONG sz = 16 * 1024;
    std::vector<unsigned char> buf(sz);
    auto* aa = reinterpret_cast<IP_ADAPTER_ADDRESSES*>(buf.data());
    if (GetAdaptersAddresses(AF_UNSPEC, GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST
                             | GAA_FLAG_SKIP_DNS_SERVER, nullptr, aa, &sz) == NO_ERROR)
    {
        for (auto* ad = aa; ad; ad = ad->Next)
            for (auto* ua = ad->FirstUnicastAddress; ua; ua = ua->Next)
            {
                char host[NI_MAXHOST] = {};
                if (getnameinfo(ua->Address.lpSockaddr, (socklen_t)ua->Address.iSockaddrLength,
                                host, sizeof(host), nullptr, 0, NI_NUMERICHOST) == 0)
                    out.emplace_back(host);
            }
    }
#else
    ifaddrs* ifa0 = nullptr;
    if (getifaddrs(&ifa0) == 0)
    {
        for (ifaddrs* ifa = ifa0; ifa; ifa = ifa->ifa_next)
        {
            if (!ifa->ifa_addr) continue;
            char host[64] = {};
            if (ifa->ifa_addr->sa_family == AF_INET)
                inet_ntop(AF_INET, &((sockaddr_in*)ifa->ifa_addr)->sin_addr, host, sizeof(host));
            else if (ifa->ifa_addr->sa_family == AF_INET6)
                inet_ntop(AF_INET6, &((sockaddr_in6*)ifa->ifa_addr)->sin6_addr, host, sizeof(host));
            else
                continue;
            if (host[0]) out.emplace_back(host);
        }
        freeifaddrs(ifa0);
    }
#endif
    for (auto& s : out)
    {
        // Drop an IPv6 scope suffix ("fe80::1%eth0") - Host headers never carry one.
        const size_t pct = s.find('%');
        if (pct != std::string::npos) s.erase(pct);
        std::transform(s.begin(), s.end(), s.begin(),
                       [](unsigned char c) { return (char)std::tolower(c); });
    }
    return out;
}

bool WebServer::hostAllowed(const std::string& hostHeader)
{
    const std::string name = hostHeaderName(hostHeader);
    if (name.empty()) return false;   // HTTP/1.1 requires Host; absent = fail closed

    if (name == "localhost" || name == "127.0.0.1" || name == "::1") return true;

    // This machine's own hostname is always allowed, bare and as the mDNS
    // ".local" form -- browsing the controller by its advertised name must
    // work with zero configuration.
    static const std::string ownHost = []{
        char hn[256] = {};
        if (gethostname(hn, sizeof(hn) - 1) != 0) return std::string();
        std::string h(hn);
        std::transform(h.begin(), h.end(), h.begin(),
                       [](unsigned char c) { return (char)std::tolower(c); });
        return h;
    }();
    if (!ownHost.empty() && (name == ownHost || name == ownHost + ".local")) return true;
    if (!m_bindAddr.empty() && m_bindAddr != "0.0.0.0" && name == m_bindAddr) return true;
    for (const auto& h : m_extraHosts)
        if (name == hostHeaderName(h)) return true;

    std::lock_guard<std::mutex> lk(m_hostCacheMutex);
    auto inCache = [&] {
        return std::find(m_localAddrs.begin(), m_localAddrs.end(), name) != m_localAddrs.end();
    };
    if (inCache()) return true;
    // Miss: the interface set may have changed (DHCP renew, USB NIC replug -     // the eth1 class of event). Rescan at most once per 5s, then re-check.
    const auto now = std::chrono::steady_clock::now();
    if (now - m_lastAddrScan > std::chrono::seconds(5))
    {
        m_lastAddrScan = now;
        m_localAddrs   = collectLocalAddrs();
        if (inCache()) return true;
    }
    return false;
}

WebServer::WebServer() = default;

WebServer::~WebServer()
{
    stop();
}

void WebServer::setComponents(MotionController* motion,
                               ControlLoop*      loop,
                               EtherCATMaster*   master,
                               const AppConfig*  config)
{
    m_motion = motion;
    m_loop   = loop;
    m_master = master;
    m_config = config;
}

// ============================================================
// buildStatusJson
// ============================================================
std::string WebServer::buildStatusJson() const
{
    // Gather state from thread-safe accessors only
    bool estop      = m_motion ? m_motion->isEmergencyStop() : false;
    bool loopRunning = m_loop  ? m_loop->isRunning()         : false;
    bool masterOp   = m_master ? m_master->isOperational()   : false;

    LoopStats stats;
    if (m_loop) stats = m_loop->getStats();

    MotionStatus ms;
    if (m_motion) ms = m_motion->getMotionStatus();

    // Rig-level aggregates: SINGLE SOURCE in StatusModel --
    // the same derivations resolve the toggle endpoints, so the dashboard
    // and a physical toggle button can never disagree about parked/slack.
    const status::MotionAggregates magg =
        status::deriveMotionAggregates(ms.axisState, ms.numDrives);
    bool beltMask[MAX_DRIVES] = {};
    const int nCfg = beltAxisMask(beltMask);
    const status::BeltAggregates bagg =
        status::deriveBeltAggregates(ms.axisState, ms.numDrives, beltMask, nCfg);
    bool devMask[MAX_DRIVES] = {};
    deviceAxisMask(devMask);
    const status::DeviceAggregates dagg =
        status::deriveDeviceAggregates(ms.axisState, ms.numDrives, ms.homed, devMask, nCfg);
    const bool anyHoming = magg.anyHoming;
    const bool allParked = magg.allParked;
    const bool hasBelts  = bagg.hasBelts;
    const bool beltsSlack = bagg.beltsSlack;

    // Cards come from config so they render before Initialize/Start; slavesFound
    // is the live count from the master. Per-drive live fields are gated on the loop.
    int numDrives   = m_config ? static_cast<int>(m_config->drives.size()) : ms.numDrives;
    if (numDrives == 0) numDrives = ms.numDrives;
    int slavesFound = m_master ? m_master->getSlaveCount() : 0;

    // Unix-ms timestamp so the browser can detect stale data
    int64_t tsMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    // ---- Build JSON manually ----
    std::string s;
    s.reserve(512);
    s += "{";
    s += "\"ts\":"           + std::to_string(tsMs)            + ",";
    s += "\"loopRunning\":"  + jsonBool(loopRunning)           + ",";
    s += "\"masterOp\":"     + jsonBool(masterOp)             + ",";
    s += "\"estop\":"        + jsonBool(estop)                + ",";
    // The e-stop's parts: the input held now, and the trip (any e-stop since
    // the last initialize) with what tripped it and how long ago, so the
    // dashboard can say why the rig will not move.
    if (m_motion)
    {
        s += "\"estopInput\":"   + jsonBool(m_motion->isEstopInputHeld()) + ",";
        s += "\"estopTripped\":" + jsonBool(m_motion->isEstopTripped())   + ",";
        if (m_motion->isEstopTripped())
        {
            const int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const int64_t at = m_motion->estopTripMs();
            s += "\"estopSource\":" + jsonStr(MotionController::estopSourceName(m_motion->estopTripSource())) + ",";
            s += "\"estopTripAgoSec\":" + std::to_string(at > 0 ? std::max<int64_t>(0, (nowMs - at) / 1000) : 0) + ",";
        }
    }
    s += "\"needsRehome\":"  + jsonBool(ms.needsRehome)       + ",";
    s += "\"homing\":"       + jsonBool(anyHoming)            + ",";
    s += "\"stopGate\":"     + jsonBool(magg.stopGate)        + ",";
    s += "\"parked\":"       + jsonBool(allParked)            + ",";
    s += "\"hasBelts\":"     + jsonBool(hasBelts)             + ",";
    s += "\"beltsSlack\":"   + jsonBool(beltsSlack)           + ",";
    // Device toggle state (shared derivation with /api/device-toggle).
    s += "\"hasDevices\":"   + jsonBool(dagg.hasDevices)      + ",";
    s += "\"devEngaged\":"   + jsonBool(dagg.anyEngaged)      + ",";
    s += "\"devAllHomed\":"  + jsonBool(dagg.allHomed)        + ",";
    s += "\"numDrives\":"    + jsonInt(numDrives)             + ",";
    s += "\"slavesFound\":"  + jsonInt(slavesFound)           + ",";
    s += "\"loopHz\":"       + jsonDouble(stats.loopHz, 1)    + ",";
    s += "\"maxJitterUs\":"  + jsonDouble(stats.maxJitterUs, 1) + ",";
    s += "\"wkcErrors\":"    + jsonInt(stats.wkcErrors)       + ",";
    s += "\"initBusy\":"   + jsonBool(m_initBusy.load())          + ",";
    s += "\"telemetryReceiving\":" + jsonBool(m_telemetry && m_telemetry->hasRecentData()) + ",";
    s += "\"telemetryInit\":"      + jsonBool(m_telemetry && m_telemetry->isInitialized()) + ",";
    // Two programs sending the motion line at once (the rig follows
    // whichever line came last): the page warns, and names the two.
    {
        const bool mixed = m_telemetry && m_telemetry->motionSendersMixed();
        s += "\"motionMixed\":" + jsonBool(mixed) + ",";
        s += "\"motionMixedSenders\":" + jsonStr(mixed ? m_telemetry->motionMixedSenders() : std::string()) + ",";
    }
    // NULLCATX channel stream indicator (device state effects wire) + how
    // many gear ratios the learner currently considers usable.
    s += "\"ncxRx\":"              + jsonBool(m_telemetry && m_telemetry->hasRecentNcx()) + ",";
    {
        // Direct telemetry: what the channel sender says it does ("" when
        // it never said, "none" when it has no direct source for the game,
        // "only" when it is one and cannot switch: it is never asked) and
        // what the rig asks of it ("" when it leaves it to the sender).
        const char said = (m_telemetry && m_telemetry->hasRecentNcx()) ? m_telemetry->channelSenderDirect() : 0;
        const int  want = m_directWant.load();
        s += std::string("\"directSender\":\"") + (said == 'y' ? "on" : said == 'n' ? "off" : said == '-' ? "none"
                                                  : said == 'o' ? "only" : "") + "\",";
        s += std::string("\"directWant\":\"")   + (want == 1 ? "on" : want == 0 ? "off" : "") + "\",";
        // Another sender's channel lines set aside while the direct one sends.
        s += "\"directSetAside\":" + jsonBool(m_telemetry && m_telemetry->channelLinesSetAside()) + ",";
    }
    {
        // The kerbs channel arriving by name: a game's own kerb signal. The
        // numbered line carries the slot whatever the game has (0 in
        // Assetto Corsa), so its presence there says nothing; the Rumble
        // strip tile tells a game with no kerb signal from this.
        bool curbsNamed = false;
        if (m_telemetry)
        {
            const TelemetryData td = m_telemetry->getLatestData(/*wait=*/true);
            curbsNamed = td.ncxFresh && td.ncyHave[NcxTok::Curbs];
        }
        s += "\"curbsNamed\":" + jsonBool(curbsNamed) + ",";
    }
    {
        // Haptics surface: fired counter, mute, live fx levels, and which
        // NCX tokens the wire is delivering (per-tile channel-health chips;
        // array order = NcxValues::Token order = the protocol registry).
        s += "\"hapFired\":" + std::to_string(ms.hapticsFired) + ",";
        s += "\"hapMuted\":" + jsonBool(ms.hapticsMuted) + ",";
        s += "\"hapMute\":[";   // per tile, registry order
        for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
            s += std::string(i ? "," : "") + (((ms.hapticsMuteMask >> i) & 1ull) ? "true" : "false");
        s += "],\"hapFx\":[";
        for (int i = 0; i < haptics::FX_TYPE_COUNT; ++i)
            s += (i ? "," : "") + jsonDouble(ms.hapticsFxLevel[i], 3);
        // Tile readouts: what each effect is driven with (hapIn, with its
        // session peak hapInPk), the per-wheel sets [lateral severity,
        // longitudinal severity, road travel mm] now and at peak, and the
        // channel values with their peaks (same order as ncxHave).
        s += "],\"hapIn\":[";
        for (int i = 0; i < haptics::FX_TYPE_COUNT; ++i)
            s += (i ? "," : "") + jsonDouble(ms.hapticsIn[i], 3);
        s += "],\"hapInPk\":[";
        for (int i = 0; i < haptics::FX_TYPE_COUNT; ++i)
            s += (i ? "," : "") + jsonDouble(ms.hapticsInPk[i], 3);
        // The road heights' rate, then each tile's triggers since Reset
        // peaks and the seconds since the last (-1: none), registry order
        // (the next array's opening closes hapAgo).
        s += "],\"hapHeightsHz\":" + jsonDouble(ms.hapHeightsHz, 1);
        s += ",\"hapCount\":[";
        for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
            s += (i ? "," : "") + std::to_string(ms.hapticsCount[i]);
        // None counted reads -1 here, not from the snapshot: before anything
        // has stepped the haptics (no loop, no shakers) it holds 0, "just now".
        s += "],\"hapAgo\":[";
        for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
            s += (i ? "," : "") + (ms.hapticsCount[i] ? jsonDouble(ms.hapticsAgoSec[i], 1) : std::string("-1.0"));
        s += "],\"hapWheels\":[";
        for (int k = 0; k < MotionStatus::HAP_WHEEL_SETS; ++k)
        {
            s += (k ? ",[" : "[");
            for (int w = 0; w < 4; ++w) s += (w ? "," : "") + jsonDouble(ms.hapticsWheel[k][w], 3);
            s += "]";
        }
        s += "],\"hapWheelsPk\":[";
        for (int k = 0; k < MotionStatus::HAP_WHEEL_SETS; ++k)
        {
            s += (k ? ",[" : "[");
            for (int w = 0; w < 4; ++w) s += (w ? "," : "") + jsonDouble(ms.hapticsWheelPk[k][w], 3);
            s += "]";
        }
        s += "],\"ncxHave\":[";
        for (int i = 0; i < NcxValues::TokenCount; ++i)
            s += std::string(i ? "," : "") + (ms.ncxHave[i] ? "true" : "false");
        s += "],\"ncxVal\":[";
        for (int i = 0; i < NcxValues::TokenCount; ++i)
            s += (i ? "," : "") + jsonDouble(ms.ncxVal[i], 3);
        s += "],\"ncxPk\":[";
        for (int i = 0; i < NcxValues::TokenCount; ++i)
            s += (i ? "," : "") + jsonDouble(ms.ncxPk[i], 3);
        s += "],";
        // ABS: on the sim's flag, from the wheels (and their rate); the
        // lateral baseline's straight-line learning time.
        s += "\"hapAbs\":{\"flag\":" + jsonBool(ms.hapAbsFlag) + ",\"wheels\":" + jsonBool(ms.hapAbsWheels)
           + ",\"hz\":" + jsonDouble(ms.hapAbsWheelHz, 1) + ",\"seen\":" + jsonBool(ms.hapAbsFlagSeen) + "},";
        s += "\"hapLatBaseSec\":" + jsonDouble(ms.hapLatBaseSec, 1) + ",\"hapLatSrc\":" + std::to_string(ms.hapLatSrc)
           + ",\"hapLatSense\":" + std::to_string(ms.hapLatSense)
           + ",\"hapLatMode\":" + std::to_string(ms.hapLatMode) + ",\"hapLatLearned\":" + jsonBool(ms.hapLatLearned) + ","
           + "\"hapGrip\":{\"f\":" + jsonDouble(ms.hapGripLat[0], 2) + ",\"r\":" + jsonDouble(ms.hapGripLat[1], 2)
           + ",\"sec\":" + jsonDouble(ms.hapGripSec, 0) + ",\"wf\":" + jsonDouble(ms.hapGripW[0], 2) + ",\"wr\":" + jsonDouble(ms.hapGripW[1], 2) + ",\"src\":" + std::to_string(ms.hapGripSrc)
           + ",\"turn\":" + std::to_string(ms.hapGripTurn) + ",\"lon\":" + jsonDouble(ms.hapGripLon, 3)
           + ",\"lock\":" + jsonDouble(ms.hapGripLock, 3) + "},"
           + "\"hapRoadFull\":{\"mm\":" + jsonDouble(ms.hapRoadFullMm, 1) + ",\"sec\":" + jsonDouble(ms.hapRoadFullSec, 0) + "},"
           + "\"hapRoadShk\":{\"routes\":" + std::to_string(ms.hapRoadShkRoutes) + ",\"bumps\":" + jsonDouble(ms.hapRoadShk[0], 3)
           + ",\"grain\":" + jsonDouble(ms.hapRoadShk[1], 3) + ",\"tex\":" + jsonDouble(ms.hapRoadShk[2], 3)
           + ",\"src\":" + jsonStr(haptics::RoadTexture::sourceName(ms.hapRoadTexSrc)) + ",\"rate\":" + jsonDouble(ms.hapRoadTexRate, 0)
           + ",\"carried\":" + jsonBool(ms.hapRoadTexCarried) + "},";
        // Sim identity from NULLCATY (empty until a sender names it).
        if (m_telemetry)
        {
            const TelemetryData td = m_telemetry->getLatestData(/*wait=*/true);
            s += "\"simGame\":" + jsonStr((td.ncxFresh || td.ncxFrozen) ? td.game : "") + ",";
            s += "\"simCar\":"  + jsonStr((td.ncxFresh || td.ncxFrozen) ? td.car  : "") + ",";
            // Packets arriving but every value unchanged for 2 s (paused sim):
            // effects are released; the header shows it instead of "receiving".
            s += "\"ncxFrozen\":" + jsonBool(td.ncxFrozen) + ",";
            // The telemetry recording (Record in the haptics strip).
            const TelemetryRecorder::Status rs = m_telemetry->recorder().status();
            s += "\"record\":{\"on\":" + jsonBool(rs.on) + ",\"file\":" + jsonStr(rs.file)
               + ",\"bytes\":" + std::to_string(rs.bytes) + ",\"packets\":" + std::to_string(rs.packets)
               + ",\"dropped\":" + std::to_string(rs.dropped) + ",\"sec\":" + jsonDouble(rs.sec, 0)
               + ",\"note\":" + jsonStr(rs.note) + "},";
        }
        // Shaker sink: the sound card state and per-channel output levels.
        {
            s += "\"shakers\":{";
            if (m_shakers)
            {
                s += "\"enabled\":" + jsonBool(m_config && m_config->shakersEnabled) + ",";
                s += "\"open\":" + jsonBool(m_shakers->anyOpen()) + ",";
                s += "\"channels\":" + jsonInt(m_shakers->totalChannels()) + ",";
                s += "\"devices\":[";
                bool first = true;
                for (const haptics::ShakerBank::Info& i : m_shakers->info())
                {
                    s += std::string(first ? "" : ",") + "{";
                    first = false;
                    s += "\"name\":" + jsonStr(i.open ? i.name : i.wanted) + ",";
                    s += "\"open\":" + jsonBool(i.open) + ",";
                    s += "\"error\":" + jsonStr(i.error) + ",";
                    s += "\"first\":" + jsonInt(i.firstShaker) + ",";
                    s += "\"channels\":" + jsonInt(i.channels) + ",";
                    s += "\"channelsWanted\":" + jsonInt(i.channelsWanted) + ",";
                    s += "\"rate\":" + jsonInt(i.sampleRate) + ",";
                    s += "\"bufferMs\":" + jsonDouble(i.bufferMs, 1) + ",";
                    s += "\"latencyMs\":" + jsonDouble(i.latencyMs, 1) + ",";
                    s += "\"underruns\":" + std::to_string(i.underruns) + ",";
                    s += "\"volumeResets\":" + std::to_string(i.volumeResets) + ",";
                    s += "\"systemDefault\":" + jsonBool(i.systemDefault) + ",";
                    s += "\"cardLevel\":" + jsonDouble(i.cardLevel, 3) + ",";   // the card's level as it plays (host.json); "levels" are the meters
                    s += "\"fill\":" + jsonInt(i.fill) + ",";
                    s += "\"levels\":[";
                    for (size_t c = 0; c < i.levels.size(); ++c)
                        s += (c ? "," : "") + jsonDouble(std::fabs(i.levels[c]), 3);
                    s += "],\"gr\":[";
                    for (size_t c = 0; c < i.gr.size(); ++c)
                        s += (c ? "," : "") + jsonDouble(std::isfinite(i.gr[c]) ? i.gr[c] : 0.0, 1);
                    s += "],\"testHz\":[";
                    for (size_t c = 0; c < i.testHz.size(); ++c)
                        s += (c ? "," : "") + jsonDouble(std::isfinite(i.testHz[c]) ? i.testHz[c] : 0.0, 1);
                    s += "]}";
                }
                s += "]";
            }
            else s += "\"enabled\":false,\"open\":false,\"channels\":0,\"devices\":[]";
            s += "},";
        }
        // Sticky per-sim effect dots for the current game, registry order:
        // 0 never delivered, 1 delivered but never produced, 2 has produced.
        {
            const std::string game = m_effectStatus.currentGame();
            const EffectStatus::Records rec = m_effectStatus.records(game);
            s += "\"hapProfile\":" + jsonStr(m_profiles.active()) + ",";
            // The car table's view of the current car: its entry (key,
            // name, where from), whether that entry is what the tiles
            // carry, whether the tiles are on the defaults because the car
            // has no entry, and a generation that bumps on every apply so a
            // page can refresh its copy of the config.
            {
                std::lock_guard<std::mutex> lk(m_carMx);
                s += "\"hapCar\":" + jsonStr(m_carState.car) + ",";
                s += "\"hapCarId\":" + jsonStr(m_carState.carId) + ",";
                s += "\"hapCarKey\":" + jsonStr(m_carState.match.key) + ",";
                s += "\"hapCarName\":" + jsonStr(m_carState.match.name) + ",";
                s += "\"hapCarSrc\":" + jsonStr(m_carState.match.source) + ",";
                s += std::string("\"hapCarApplied\":") + (m_carState.applied ? "true" : "false") + ",";
                s += std::string("\"hapCarDefault\":") + (m_carState.defaults ? "true" : "false") + ",";
                s += "\"hapCarType\":" + jsonStr(m_carState.type) + ",\"hapCarTypeFrom\":" + jsonStr(m_carState.typeFrom) + ",";
            }
            s += "\"hapCarGen\":" + jsonInt(m_carGen.load()) + ",";
            s += "\"hapGame\":" + jsonStr(game) + ",\"hapDots\":[";
            for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
            {
                const EffectRecord& r = rec[static_cast<size_t>(i)];
                s += std::string(i ? "," : "") + (r.produced ? "2" : (r.delivered ? "1" : "0"));
            }
            s += "],";
        }
    }
    {
        int known = 0;
        for (int g = 1; g < MAX_GEARS; ++g) if (ms.gearRatioKnown[g]) ++known;
        s += "\"gearsKnown\":" + jsonInt(known) + ",";
    }
    // UDP telemetry-rate diagnostic (-1 when diagnostics off / no window yet).
    s += "\"udpArrivalHz\":" + jsonDouble(m_telemetry ? m_telemetry->getUdpArrivalHz() : -1.0, 0) + ",";
    s += "\"udpNewHz\":"     + jsonDouble(m_telemetry ? m_telemetry->getUdpNewHz()     : -1.0, 0) + ",";
    s += "\"udpHoldPct\":"   + jsonDouble(m_telemetry ? m_telemetry->getUdpHoldPct()   : -1.0, 0) + ",";
    s += "\"drives\":[";
    // Canonical status (shared StatusModel): per-drive indicator collected here so
    // the aggregate below is computed by the model's single precedence rule, not a
    // second copy. Additive -- existing fields (sw/state/...) are untouched, so the
    // current web renderer is unaffected until it is refactored to consume `ind`.
    std::vector<status::AxisIndicator> inds;
    inds.reserve(numDrives);
    for (int i = 0; i < numDrives; ++i)
    {
        // index first (no leading comma); every later field is comma-prefixed,
        // so omitting the live block when the loop is stopped stays valid JSON.
        s += "{\"index\":" + jsonInt(i);

        // config fields - always present, so cards render before Initialize
        if (m_config && i < static_cast<int>(m_config->drives.size()))
        {
            const DriveConfig& dc = m_config->drives[i];
            s += ",\"name\":"           + jsonStr(dc.name);
            s += ",\"axisType\":"       + jsonStr(dc.axisType);
            s += ",\"mode\":"           + jsonStr(dc.mode);   // csp/pp/torque - card hides position rows in torque
            s += ",\"invertDir\":"      + jsonBool(dc.invertDir);
            s += ",\"strokeMm\":"       + jsonDouble(dc.strokeMm, 1);
            s += ",\"ballscrewPitch\":" + jsonDouble(dc.ballscrewPitch, 2);
            s += ",\"reductionRatio\":" + jsonStr(dc.reductionRatio);  // rotary card shows the gear ratio
            s += ",\"maxAccel\":"       + jsonDouble(dc.maxAccelerationMmS2, 0); // Amax, for the accel bar
        }

        // electrical/PDO fields - available whenever the master is OP, including
        // during init/enable before the loop runs (statusword, position, torque
        // read straight from the drive's live PDO).
        if (masterOp && m_master && i < m_master->getDriveCount() && m_master->getDrive(i))
        {
            A6Drive* dr = m_master->getDrive(i);
            s += ",\"sw\":"  + jsonInt(dr->getStatusword());
            s += ",\"pos\":" + jsonDouble(dr->getActualPosition(), 3);
            s += ",\"trq\":" + jsonDouble(dr->getTorquePercent(), 1);
            // IGBT temperature from the SdoWorker's OP-time round-robin poll (~15s/drive).
            if (m_config && i < static_cast<int>(m_config->drives.size()))
            {
                SdoWorker* sw = m_master->sdoWorker();
                int slave = m_config->drives[i].slaveIndex;
                if (sw && sw->tempValid(static_cast<uint16_t>(slave)))
                    s += ",\"igbtC\":" + jsonDouble(sw->tempLatestC(static_cast<uint16_t>(slave)), 0);
            }
        }
        // motion-layer + loop-computed fields - only while the control loop runs
        if (loopRunning)
        {
            if (i < ms.numDrives)
            {
                s += ",\"state\":" + jsonStr(ms.axisStateName[i]);
                s += ",\"homed\":" + jsonBool(ms.homed[i]);
                // Device axes: live lever position in home-frame revs
                // (web teach capture). Meaningful once homed.
                if (m_config && i < static_cast<int>(m_config->drives.size()))
                {
                    const std::string& at = m_config->drives[i].axisType;
                    if (at == "shifter" || at == "pedal")
                    {
                        s += ",\"devRev\":" + jsonDouble(ms.devPosRev[i], 4);
                        s += ",\"devMin\":" + jsonDouble(ms.devPosMin[i], 4);
                        s += ",\"devMax\":" + jsonDouble(ms.devPosMax[i], 4);
                    }
                }
                s += ",\"accelPeakMms2\":" + jsonDouble(ms.accelWinPeakMms2[i], 0); // peak WINDOWED commanded accel (headroom gauge)
                s += ",\"accelClipPct\":"  + jsonDouble(ms.accelClipPct[i], 1);     // % cycles accel clamp bound
                s += ",\"accelBindPct\":"  + jsonDouble(ms.accelBindPct[i], 1);     // % cycles braking clamp bound
            }
            DriveStatus ds;
            if (m_loop) ds = m_loop->getDriveStatus(i);
            s += ",\"vel\":"        + jsonDouble(ds.velocity, 2);
            s += ",\"target\":"     + jsonDouble(ds.targetPos, 3);
            s += ",\"followErrPeak\":" + jsonDouble(ds.peakFollowingError, 3);      // latched, soft-reset
            // Torque-axis card telemetry: commanded tension, thermal duty RMS, shaft
            // rpm (velocity is in pseudo-mm units; one rev = encCountsPerRev/countsPerMm),
            // and guard state (sticky trip reason so a trip is card-visible, not log-only).
            if (m_config && i < static_cast<int>(m_config->drives.size())
                && m_config->drives[i].mode == "torque")
            {
                const DriveConfig& tdc = m_config->drives[i];
                s += ",\"cmdTrq\":" + jsonDouble((i < ms.numDrives) ? ms.beltCmdPct[i] : 0.0, 1);
                s += ",\"rms\":"    + jsonDouble(ds.torqueRms60, 0);
                double unitsPerRev = (tdc.countsPerMm > 0.0)
                                   ? tdc.encoderCountsPerRev / tdc.countsPerMm : 0.0;
                if (unitsPerRev > 0.0)
                    s += ",\"rpm\":" + jsonDouble(ds.velocity / unitsPerRev * 60.0, 0);
                static const char* GUARD[] = { "", "overspeed", "travel", "relaxed" };
                uint8_t g = (i < ms.numDrives && ms.beltGuard[i] <= 3) ? ms.beltGuard[i] : 0;
                s += ",\"guard\":" + jsonStr(GUARD[g]);
            }
        }

        // Canonical indicator (additive) - derived from the same inputs the web uses
        // (statusword when OP, motion state when the loop runs). state/text/fault +
        // the shared colour class/pattern, so any renderer shows the same thing.
        bool hasSw = (masterOp && m_master && i < m_master->getDriveCount() && m_master->getDrive(i));
        uint16_t sw = hasSw ? m_master->getDrive(i)->getStatusword() : 0;
        AxisMotionState mst = (loopRunning && i < ms.numDrives) ? ms.axisState[i]
                                                                : AxisMotionState::PARKED;
        DriveState rawDrive = (loopRunning && m_loop) ? m_loop->getDriveStatus(i).state
                                                      : DriveState::Unknown;
        status::AxisIndicator ind = status::deriveAxis(
            i, mst,
            (loopRunning && i < ms.numDrives) ? ms.axisStateName[i] : std::string(),
            hasSw, sw, rawDrive, loopRunning, estop);
        const status::Style& stl = status::styleOf(ind.state);
        s += ",\"ind\":{\"state\":"  + jsonStr(status::indicatorToken(ind.state))
           + ",\"text\":"    + jsonStr(ind.text)
           + ",\"fault\":"   + jsonBool(ind.fault)
           + ",\"cls\":"     + jsonStr(stl.webClass)
           + ",\"pattern\":" + jsonStr(stl.pattern);
        // Decoded fault identity (additive): the 603F class from the live
        // PDO word plus the candidate Er codes it covers. The exact sub-code
        // is on the drive panel; nothing here reads the mailbox.
        if (ind.fault && hasSw)
        {
            A6Drive* dp = m_master->getDrive(i);
            uint16_t bus = dp ? dp->getFaultCode() : 0;
            if (bus != 0)
                s += ",\"faultCode\":" + jsonStr(strf("0x%04x", bus))
                   + ",\"faultText\":" + jsonStr(a6BusFaultCandidates(bus));
        }
        s += "}";
        inds.push_back(ind);

        s += "}";
        if (i < numDrives - 1) s += ",";
    }
    s += "]";

    // Aggregate / summary indicator - single precedence rule, in the model.
    status::Indicator agg = status::deriveAggregate(inds.data(), static_cast<int>(inds.size()),
                                                    loopRunning, estop);
    const status::Style& aggStl = status::styleOf(agg);
    s += ",\"aggregate\":{\"state\":" + jsonStr(status::indicatorToken(agg))
       + ",\"cls\":"     + jsonStr(aggStl.webClass)
       + ",\"pattern\":" + jsonStr(aggStl.pattern) + "}";
    s += "}";
    return s;
}

// ============================================================
// readWebFile
// ============================================================
std::string WebServer::readWebFile(const std::string& filename) const
{
    std::string path = m_webRoot + "/" + filename;
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) return {};
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

const char* WebServer::mimeType(const std::string& filename)
{
    if (filename.size() >= 5 && filename.substr(filename.size() - 5) == ".html") return "text/html";
    if (filename.size() >= 3 && filename.substr(filename.size() - 3) == ".js")   return "application/javascript";
    if (filename.size() >= 4 && filename.substr(filename.size() - 4) == ".css")  return "text/css";
    if (filename.size() >= 5 && filename.substr(filename.size() - 5) == ".json") return "application/json";
    return "text/plain";
}

// ============================================================
// EtherCAT bring-up requests (shared by web endpoints + GPIO panel)
// ============================================================
void WebServer::setRefusal(const char* why)
{
    std::lock_guard<std::mutex> lk(m_initMutex);
    m_lastRefusal = why;
    LOG_WARNING(std::string("WebServer: request refused -- ") + why);
}

std::string WebServer::lastRefusal() const
{
    std::lock_guard<std::mutex> lk(m_initMutex);
    return m_lastRefusal.empty() ? std::string("request refused") : m_lastRefusal;
}

// Pending truth is SERVER-owned so it survives page reloads and every
// client agrees: a web save that changed something this process has not
// picked up (see WebServer.h), or a file whose mtime is newer than the
// last one we wrote/loaded (external edit).
bool WebServer::filePending(const char* which, bool flag, long long known) const
{
    if (flag) return true;
    if (m_configPath.empty()) return false;
    const long long mt = fileMtime(siblingFile(m_configPath, which));
    return mt > (known ? known : static_cast<long long>(m_processStart));
}

bool WebServer::hostRestartPending() const
{
    return filePending("host.json", m_hostNeedsRestart.load(), m_hostKnownMtime.load());
}

void WebServer::hostFileTaken()
{
    if (!m_configPath.empty()) m_hostKnownMtime.store(fileMtime(siblingFile(m_configPath, "host.json")));
}

WebServer::CommandReply WebServer::runCommand(const std::string& cmd)
{
    const auto it = m_commands.find(cmd);
    if (it == m_commands.end())
    {
        CommandReply r;
        r.status = 404;
        r.body   = "{\"ok\":false,\"error\":" + jsonStr("not a command: " + cmd) + "}";
        return r;
    }
    return it->second();
}

// ---- The command table ----
// The reply helpers mirror the routes' okResp / errResp for a command run
// by name.
namespace {
WebServer::CommandReply cmdReply(int status, std::string body)
{
    WebServer::CommandReply r;
    r.status = status;
    r.body   = std::move(body);
    return r;
}
WebServer::CommandReply cmdOk()                         { return cmdReply(200, "{\"ok\":true}"); }
WebServer::CommandReply cmdErr(const std::string& msg)  { return cmdReply(400, "{\"ok\":false,\"error\":" + WebServer::jsonStr(msg) + "}"); }
WebServer::CommandReply cmdResolved(const char* action) { return cmdReply(200, std::string("{\"ok\":true,\"resolved\":\"") + action + "\"}"); }
// A toggle's cooldown: 1.5 s per toggle swallows a double press and a
// bouncing contact's flip-flop.
bool toggleReady(std::atomic<int64_t>& lastMs)
{
    const int64_t now = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (now - lastMs.load() < 1500) return false;
    lastMs.store(now);
    return true;
}
} // namespace

WebServer::CommandReply WebServer::enqueueMotion(MotionCommand::Type type, int axisIndex)
{
    if (!m_motion) return cmdErr("Motion controller not ready.");
    MotionCommand cmd;
    cmd.type   = type;
    cmd.intVal = axisIndex;   // -1: every axis
    m_motion->enqueueCommand(cmd);
    return cmdOk();
}

void WebServer::fillCommandTable()
{
    if (!m_commands.empty()) return;   // a server started again keeps its table

    // Initialize: async, returns at once; progress is in /api/status
    // (initBusy, masterOp). De-initialize: the inverse, the loop stopped
    // first, the drives OP to INIT and the master closed, so they leave OP
    // cleanly (no DC-sync fault) and Initialize re-enables.
    m_commands["init"] = [this]() -> CommandReply
    {
        if (!requestInit()) return cmdErr(lastRefusal());
        return cmdReply(200, "{\"ok\":true,\"status\":\"starting\"}");
    };
    m_commands["deinit"] = [this]() -> CommandReply
    {
        if (!requestDeinit()) return cmdErr(lastRefusal());
        return cmdReply(200, "{\"ok\":true,\"status\":\"stopping\"}");
    };

    // Start the loop (the master must be operational) and stop it.
    m_commands["start"] = [this]() -> CommandReply
    {
        if (!m_loop) return cmdErr("Components not ready.");
        if (!m_master || !m_master->isOperational()) return cmdErr("EtherCAT not operational. Run /api/init first.");
        if (m_loop->isRunning()) return cmdOk();
        if (m_motion && m_motion->isEmergencyStop()) return cmdErr("E-STOP tripped -- re-initialize the drives to resume.");
        m_loop->start();
        return cmdOk();
    };
    m_commands["stop"] = [this]() -> CommandReply
    {
        if (m_onStopRequested) m_onStopRequested();
        return cmdOk();
    };

    m_commands["estop"] = [this]() -> CommandReply
    {
        if (!m_motion || !m_master) return cmdErr("Components not ready.");
        // The motion e-stop first: the cycle that carries out the stop
        // below then disables in process() too. The bus owner disables
        // every drive before its next frame (the RT loop, or the pump
        // while the loop is stopped). The hardware e-stop stays the
        // safety layer.
        m_motion->setEmergencyStop(true, MotionController::EstopSource::Web);
        m_master->requestStopAll();
        return cmdOk();
    };

    // Home every axis (the route also homes one axis: hexapods home their
    // legs one at a time); park and unpark; the belt pair and the device
    // pair, two explicit idempotent commands each, NOT a toggle, so a
    // physical button bound to "tension" can never slack you mid-lap
    // because UI state drifted. Belts: torque axes only. Devices: the
    // shifter and pedal families only (the RT side filters on
    // caps.isDevice()); the pair is the GPIO panel's DEVICE key, a box
    // binds device-toggle.
    m_commands["home"]           = [this]() { return enqueueMotion(MotionCommand::Type::StartHoming,   -1); };
    m_commands["park"]           = [this]() { return enqueueMotion(MotionCommand::Type::StartPark,     -1); };
    m_commands["unpark"]         = [this]() { return enqueueMotion(MotionCommand::Type::StartUnpark,   -1); };
    m_commands["belts/slack"]    = [this]() { return enqueueMotion(MotionCommand::Type::SlackBelts,    -1); };
    m_commands["belts/tension"]  = [this]() { return enqueueMotion(MotionCommand::Type::TensionBelts,  -1); };
    m_commands["device/engage"]  = [this]() { return enqueueMotion(MotionCommand::Type::EngageDevice,  -1); };
    m_commands["device/release"] = [this]() { return enqueueMotion(MotionCommand::Type::ReleaseDevice, -1); };

    m_commands["reset-fault"] = [this]() -> CommandReply
    {
        if (!m_master || !m_loop) return cmdErr("Components not ready.");
        // Two-step: clear physical drive faults via EtherCAT (the RT
        // loop runs the reset sequence), then clear software lockout
        m_master->requestFaultResetAll();
        m_loop->clearFaultLockout(-1);
        return cmdOk();
    };

    // ---- Toggles: ONE physical button per stateful pair (the dashboard
    // and the GPIO panel's park button). Resolution happens HERE against
    // canonical engine state (server-side: cannot drift), with two guards
    // a single button needs that a pair doesn't:
    //   1. transitions are NO-OPS, never reversals - a toggle only acts
    //      from a settled state (press during PARKING must not unpark);
    //   2. a per-toggle cooldown swallows double-press/bounce flip-flops.
    // Discrete commands stay for the dashboard, scripts, and legacy maps.
    m_commands["init-toggle"] = [this]() -> CommandReply
    {
        static std::atomic<int64_t> last{0};
        if (!toggleReady(last)) return cmdErr("Toggle cooldown.");
        // requestInit/requestDeinit already refuse while busy - guard 1 is
        // inherited for the whole bring-up/teardown window.
        if (m_master && m_master->isOperational())
        {
            if (!requestDeinit()) return cmdErr(lastRefusal());
            return cmdResolved("deinit");
        }
        if (!requestInit()) return cmdErr(lastRefusal());
        return cmdResolved("init");
    };

    m_commands["run-toggle"] = [this]() -> CommandReply
    {
        if (!m_loop) return cmdErr("Components not ready.");
        static std::atomic<int64_t> last{0};
        if (!toggleReady(last)) return cmdErr("Toggle cooldown.");
        if (m_loop->isRunning())
        {
            if (m_onStopRequested) m_onStopRequested();
            return cmdResolved("stop");
        }
        if (!m_master || !m_master->isOperational()) return cmdErr("EtherCAT not operational. Run init first.");
        if (m_motion && m_motion->isEmergencyStop()) return cmdErr("E-STOP tripped -- re-initialize the drives to resume.");
        m_loop->start();
        return cmdResolved("start");
    };

    m_commands["park-toggle"] = [this]() -> CommandReply
    {
        if (!m_motion) return cmdErr("Motion controller not ready.");
        static std::atomic<int64_t> last{0};
        if (!toggleReady(last)) return cmdErr("Toggle cooldown.");
        MotionStatus ms = m_motion->getMotionStatus();
        // Single-source aggregates (StatusModel): identical
        // derivation to /api/status, pinned by TestStatusModel.
        const status::MotionAggregates agg =
            status::deriveMotionAggregates(ms.axisState, ms.numDrives);
        if (agg.transitional) return cmdErr("Transitioning -- toggle ignored.");
        if (agg.allParked && m_motion->isEmergencyStop())
            return cmdErr("E-STOP tripped -- re-initialize the drives to resume.");
        MotionCommand c;
        c.type = agg.allParked ? MotionCommand::Type::StartUnpark : MotionCommand::Type::StartPark;
        m_motion->enqueueCommand(c);
        return cmdResolved(agg.allParked ? "unpark" : "park");
    };

    m_commands["belts-toggle"] = [this]() -> CommandReply
    {
        if (!m_motion) return cmdErr("Motion controller not ready.");
        static std::atomic<int64_t> last{0};
        if (!toggleReady(last)) return cmdErr("Toggle cooldown.");
        MotionStatus ms = m_motion->getMotionStatus();
        // Single-source aggregates (StatusModel): identical
        // derivation to /api/status, pinned by TestStatusModel.
        bool beltMask[MAX_DRIVES] = {};
        const int nCfg = beltAxisMask(beltMask);
        const status::BeltAggregates agg =
            status::deriveBeltAggregates(ms.axisState, ms.numDrives, beltMask, nCfg);
        const bool beltsSlack = agg.beltsSlack;
        if (!agg.hasBelts)    return cmdErr("No torque axes on this rig.");
        if (agg.transitional) return cmdErr("Belt transitioning -- toggle ignored.");
        // Make the e-stop refusal VISIBLE here (the engine would refuse
        // silently): a blind press must not read as accepted.
        if (beltsSlack && m_motion->isEmergencyStop())
            return cmdErr("E-STOP tripped -- re-initialize the drives to resume.");
        MotionCommand c;
        c.type = beltsSlack ? MotionCommand::Type::TensionBelts : MotionCommand::Type::SlackBelts;
        m_motion->enqueueCommand(c);
        return cmdResolved(beltsSlack ? "belts/tension" : "belts/slack");
    };

    // The three-state device button: unhomed devices home (the press IS
    // the deliberate authorization - devices never home with the rig),
    // homed+limp engage, any engaged releases. One resolution for web,
    // HID binds, and the GPIO panel via the shared StatusModel derivation.
    m_commands["device-toggle"] = [this]() -> CommandReply
    {
        if (!m_motion) return cmdErr("Motion controller not ready.");
        static std::atomic<int64_t> last{0};
        if (!toggleReady(last)) return cmdErr("Toggle cooldown.");
        MotionStatus ms = m_motion->getMotionStatus();
        bool devMask[MAX_DRIVES] = {};
        const int nCfg = deviceAxisMask(devMask);
        const status::DeviceAggregates agg =
            status::deriveDeviceAggregates(ms.axisState, ms.numDrives, ms.homed, devMask, nCfg);
        if (!agg.hasDevices)   return cmdErr("No device axes on this rig.");
        if (agg.transitional)  return cmdErr("Device transitioning -- toggle ignored.");
        if (!agg.anyEngaged && m_motion->isEmergencyStop())
            return cmdErr("E-STOP tripped -- re-initialize the drives to resume.");
        MotionCommand c;
        c.type   = agg.anyEngaged ? MotionCommand::Type::ReleaseDevice
                                  : MotionCommand::Type::EngageDevice;
        c.intVal = -1;
        m_motion->enqueueCommand(c);
        return cmdResolved(agg.anyEngaged ? "device/release"
                           : agg.allHomed  ? "device/engage" : "device/home");
    };
}

bool WebServer::requestInit()
{
    if (!m_master || !m_config)
    { setRefusal("components not ready (no master/config)"); return false; }
    if (m_master->isOperational())
    { setRefusal("already operational -- run Stop EtherCAT first"); return false; }
    if (m_initBusy.load())
    { setRefusal("an init/de-init is already in progress"); return false; }
    // The desktop window runs its Initialize on its own thread and refuses
    // while this worker's is in flight; the same courtesy the other way, so
    // the worker never re-applies the config under a running desktop init.
    if (m_master->isInitializing())
    { setRefusal("an Initialize is already in progress (the desktop app's)"); return false; }

    m_initBusy.store(true);
    {
        std::lock_guard<std::mutex> lk(m_initMutex);
        m_initLastError.clear();
        m_lastRefusal.clear();
        m_initRequested = true;
    }
    m_initCv.notify_one();
    return true;
}

bool WebServer::requestDeinit()
{
    if (!m_master)
    { setRefusal("components not ready (no master)"); return false; }
    if (!m_master->isInitialized())
    { setRefusal("EtherCAT is not initialized"); return false; }
    if (m_initBusy.load())
    { setRefusal("an init/de-init is already in progress"); return false; }

    m_initBusy.store(true);
    {
        std::lock_guard<std::mutex> lk(m_initMutex);
        m_lastRefusal.clear();
        m_deinitRequested = true;
    }
    m_initCv.notify_one();
    return true;
}

// ============================================================
// start / stop
// ============================================================
bool WebServer::start()
{
    if (m_running.load()) return true;

    // Pre-create the init worker thread so it is warm and scheduled by the
    // time the user clicks Init. Avoids 1-5ms cold thread creation at click
    // time, which can push SOEM init past its timing margin and fail it.
    m_initThreadStop = false;
    m_initThread = std::thread([this]()
    {
#ifdef _WIN32
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
#endif
        while (true)
        {
            std::unique_lock<std::mutex> lk(m_initMutex);
            m_initCv.wait(lk, [this]{ return m_initRequested || m_deinitRequested || m_initThreadStop; });
            if (m_initThreadStop) break;
            bool doInit   = m_initRequested;
            bool doDeinit = m_deinitRequested;
            m_initRequested   = false;
            m_deinitRequested = false;
            lk.unlock();

            if (doDeinit)
            {
                // Quiet the mailbox FIRST, while the loop still runs: the SDO
                // worker's in-flight transfer (temp poll) completes under the
                // live handler and the whole teardown below is mailbox-silent.
                // Stopping later (shutdown) risked an op dying half-conversed
                // when the loop had already exited.
                if (m_master) m_master->stopSdoWorker();
                // Inverse of Initialize. The control loop hands PDO cycling to
                // the background pump when it stops, so the drives sit in OP
                // with no clean way down. shutdown() disables the drives, walks
                // the slaves OP→INIT and closes the NIC - drives leave OP
                // without a DC-sync fault. Stop the loop first so the RT thread
                // has released SOEM before we tear the master down. masterOp
                // goes false afterwards, which re-enables Initialize.
                if (m_loop && m_loop->isRunning())
                {
                    // Defensive (the UI only enables Stop EtherCAT when stopped): a plain
                    // stop -- the axes park and stay energized in OP under the pump. Seating
                    // is NOT done here; it belongs to the de-energize step below.
                    m_loop->stop();
                    m_loop->waitForStop();
                }
                // Loop is now stopped, drives held in OP by the pump. Seat the vertical axes
                // onto the bottom stop (homing-based) and de-energize ON the stop, so the
                // OP→INIT teardown below doesn't free-fall them (the 1.5mm drop/thunk).
                if (m_loop) m_loop->seatThenStop();
                if (m_master) m_master->shutdown();
            }
            else if (doInit)
            {
                // An e-stop from here on needs an initialize of its own.
                const uint32_t estopEvents = m_motion ? m_motion->estopEventCount() : 0;
                // Mirror the Qt Initialize button: reload the config from DISK
                // (headless has no file watcher - without this a Pi re-init
                // silently applied the boot-time config, so web saves looked
                // dead until a service restart), then re-apply it to the
                // motion controller so a rig.json save made while EtherCAT
                // was up takes effect on THIS init. Guarded on the loop being
                // stopped: configure() reseats axes to parkPos and clears
                // homed/arms rehome, which must never run under a live RT
                // thread.
                if (m_motion && m_config && !(m_loop && m_loop->isRunning()))
                {
                    bool reloaded = true;
                    if (m_configReloader)
                    {
                        // rig.json read under the lock every other read of
                        // it and every apply takes (a car apply or a save
                        // landing mid-reload).
                        std::lock_guard<std::mutex> io(m_profilesIo);
                        reloaded = m_configReloader();
                        // rig.json is now what this process runs: the pill
                        // for it goes out (host.json still needs a restart).
                        // Under the reload's lock, so a save landing after
                        // the read keeps its own pill.
                        if (reloaded)
                        {
                            m_rigNeedsInit.store(false);
                            if (!m_configPath.empty())
                                m_rigKnownMtime.store(fileMtime(siblingFile(m_configPath, "rig.json")));
                        }
                    }
                    if (!reloaded)
                        LOG_WARNING("WebServer: config reload from disk failed -- "
                                    "initializing with the in-memory config.");
                    m_motion->configure(*m_config);
                    // The loop and the master keep copies of the config as
                    // well (the loop reads its fault-lockout policy and the
                    // seat-pass axis kinds from its own; the master its drive
                    // list, loop rate, DC and watchdog settings). Re-apply
                    // them too, with the loop stopped (the guard above), or a
                    // save made while EtherCAT was up reached the motion
                    // controller alone and those keys kept their boot values
                    // until a restart, while the page said "applies on the
                    // next Initialize".
                    if (m_loop)   m_loop->setConfig(*m_config);
                    if (m_master) m_master->applyConfig(*m_config);
                }

                std::string nicName = m_config ? m_config->nicName : "";
                bool ok = m_master && m_master->initializeAndEnterOp(nicName);
                // The drives are re-initialized: an e-stop trip no longer
                // holds the rig (refused while the e-stop is still held).
                if (ok && m_motion && !(m_loop && m_loop->isRunning())) m_motion->clearEmergencyTrip(estopEvents);
                if (!ok)
                {
                    std::lock_guard<std::mutex> elk(m_initMutex);
                    m_initLastError = m_master ? m_master->getLastError() : "No master";
                }
            }
            m_initBusy.store(false);
        }
    });

    m_running.store(true);

    // Effect status sampler: a few Hz, below-normal priority, independent
    // of any browser. Loads the remembered file first.
    if (!m_configPath.empty()) { m_effectStatus.load(m_configPath); m_profiles.load(m_configPath); }
    // The car table: the shipped file (missing = an empty table, nothing
    // else changes) and the user's layer beside the config.
    if (!m_stockCarsPath.empty() && !m_cars.loadStock(m_stockCarsPath))
        LOG_WARNING(strf("Haptics: car table %s not found or unreadable; the strip will not follow the car.",
                         m_stockCarsPath.c_str()));
    if (!m_configPath.empty())
    {
        m_cars.loadUser(m_configPath);
        loadCarMemory();
        loadSenderState();
    }
    if (m_cars.stockCount() || m_cars.userCount())
        LOG_INFO(strf("Haptics: car table loaded, %d cars shipped, %d of yours.",
                      m_cars.stockCount(), m_cars.userCount()));
    // The starting points beside it (missing = none offered).
    if (!m_presetsPath.empty())
    {
        if (m_presets.load(m_presetsPath))
            LOG_INFO(strf("Haptics: %d starting points loaded.", m_presets.count()));
        else
            LOG_WARNING(strf("Haptics: starting points %s not found or empty; none offered.", m_presetsPath.c_str()));
    }
    m_statusThread = std::thread([this]()
    {
#ifdef _WIN32
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
        int ticks = 0;
        while (m_running.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            sampleEffectStatus();
            serviceDirectTelemetry(false);
            if (++ticks % 40 == 0 && !m_configPath.empty() && m_effectStatus.dirty())   // every 10 s
                m_effectStatus.save(m_configPath);
        }
    });

    // The command table before the server thread exists: a reader's press
    // (a HID box, the GPIO panel) may run a command the moment start()
    // returns, and the routes below are wrappers over the same entries.
    fillCommandTable();

    m_thread = std::thread([this]()
    {
        // The process runs at HIGH_PRIORITY_CLASS for the RT thread's benefit.
        // Explicitly drop this thread to below-normal so the web server's
        // accept/send loop cannot compete with the EtherCAT RT thread.
#ifdef _WIN32
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
        httplib::Server svr;
        m_svr.store(&svr);

        // NOTE: no pre-routing handler here - httplib supports exactly ONE
        // (set_pre_routing_handler replaces), and it is registered further
        // down with the Host-header defense + the optional web auth gate.

        // Serve any static asset straight from web/ (logo.svg, fonts/*.woff2, …).
        // Explicit Get() handlers below take precedence; this is the fallback.
        svr.set_mount_point("/", m_webRoot);

        // ---- Static files ----
        // no-store: browser must not cache these files between builds.
        svr.Get("/", [this](const httplib::Request&, httplib::Response& res)
        {
            std::string body = readWebFile("index.html");
            if (body.empty())
            {
                res.set_content("<h1>nullCAT</h1><p>web/index.html not found.</p>", "text/html");
                return;
            }
            res.set_header("Cache-Control", "no-store");
            res.set_content(body, "text/html");
        });

        svr.Get("/app.js", [this](const httplib::Request&, httplib::Response& res)
        {
            std::string body = readWebFile("app.js");
            if (body.empty()) { res.status = 404; return; }
            res.set_header("Cache-Control", "no-store");
            res.set_content(body, "application/javascript");
        });

        svr.Get("/app.css", [this](const httplib::Request&, httplib::Response& res)
        {
            std::string body = readWebFile("app.css");
            if (body.empty()) { res.status = 404; return; }
            res.set_header("Cache-Control", "no-store");
            res.set_content(body, "text/css");
        });

        // ---- REST: provisioning role check ----
        // Reads the drive-RESIDENT role-critical params (profile torqueOnly[],
        // C06.20 runaway protection first) from every configured slave and
        // compares each against what that axis's role expects: the torque
        // value on torque axes, the declared factory default on position
        // axes. Catches state that stayed with the metal through a physical
        // drive swap, replacement, or factory reset. Read-only, PreOp with
        // the loop stopped (same regime as the provision tool) - refused
        // otherwise, so it can never contend with the RT exchange.
        svr.Get("/api/provision/rolecheck", [this](const httplib::Request&, httplib::Response& res)
        {
            const auto fail = [&res](const std::string& msg)
            { res.set_content("{\"ok\":false,\"error\":" + jsonStr(msg) + "}", "application/json"); };

            if (!m_master || !m_config) { fail("controller not available"); return; }
            if (!m_master->isInitialized())
            { fail("Initialize EtherCAT first (loop stopped) - the check reads each drive over the bus."); return; }
            if (m_master->isOperational() || m_master->isRtLoopActive())
            { fail("Stop the control loop first - the check runs with the bus in PreOp only."); return; }

            prov::Profile prof;
            std::string perr;
            if (!prof.load("drive_profiles/nullcat_a6.json", perr))
            { fail("drive profile not found (drive_profiles/nullcat_a6.json): " + perr); return; }
            if (prof.torqueOnly.empty())
            { fail("this drive profile declares no role-critical params"); return; }

            prov::Provisioner pv(*m_master);
            std::string s = "{\"ok\":true,\"rows\":[";
            bool first = true;
            for (size_t i = 0; i < m_config->drives.size(); ++i)
            {
                const DriveConfig& d = m_config->drives[i];
                if (d.slaveIndex < 1) continue;
                const bool torqueAxis = (d.mode == "torque");
                prov::Result rr = pv.roleCheck(d.slaveIndex, prof, torqueAxis);
                const std::string head =
                    "{\"name\":" + jsonStr(d.name) +
                    ",\"slave\":" + std::to_string(d.slaveIndex) +
                    ",\"role\":\"" + (torqueAxis ? "torque" : "position") + "\"";
                if (rr.writes.empty())          // per-slave refusal (e.g. index out of range)
                {
                    if (!first) s += ","; first = false;
                    s += head + ",\"error\":" + jsonStr(rr.message) + "}";
                    continue;
                }
                for (const auto& w : rr.writes)
                {
                    if (!first) s += ","; first = false;
                    s += head +
                         ",\"param\":"    + jsonStr(w.panel) +
                         ",\"coe\":"      + jsonStr(w.coe) +
                         ",\"expected\":" + std::to_string(static_cast<long long>(w.wrote)) +
                         ",\"actual\":"   + std::to_string(static_cast<long long>(w.readback)) +
                         ",\"match\":"    + (w.verified ? "true" : "false") + "}";
                }
            }
            s += "]}";
            res.set_content(s, "application/json");
        });

        // ---- REST: recent log lines ----
        // Returns up to ?n=N lines (default 100, max 500) as a JSON array.
        // One-click support bundle: everything a remote report needs, as a
        // single text file DOWNLOADED to whatever machine runs the browser
        // (no SSH, no scp, no path knowledge). Serves the on-disk logs
        // directly - identical on Pi and PC, no journalctl involved.
        svr.Get("/api/logbundle", [this](const httplib::Request&, httplib::Response& res)
        {
            const auto tailFile = [](const std::string& path, size_t capBytes) -> std::string
            {
                std::ifstream f(path, std::ios::binary | std::ios::ate);
                if (!f) return "(not found: " + path + ")\n";
                const std::streamoff sz = f.tellg();
                const std::streamoff take = std::min<std::streamoff>(sz, (std::streamoff)capBytes);
                f.seekg(sz - take);
                std::string out((size_t)take, '\0');
                f.read(&out[0], take);
                if (take < sz) out.insert(0, "...(older lines truncated)...\n");
                return out;
            };
            const auto wholeFile = [](const std::string& path) -> std::string
            {
                std::ifstream f(path, std::ios::binary);
                if (!f) return "(not found)\n";
                std::stringstream ss; ss << f.rdbuf(); return ss.str();
            };

#ifndef NULLCAT_VERSION
#define NULLCAT_VERSION "dev"
#endif
            std::string s;
            s.reserve(1 << 20);
            {
                char ts[64] = "?";
                std::time_t t = std::time(nullptr);
                std::strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", std::localtime(&t));
                s += "==== nullCAT support bundle ====\nversion: " NULLCAT_VERSION "\nplatform: ";
#ifdef _WIN32
                s += "windows";
#else
                s += "linux";
#endif
                s += "\ncaptured: "; s += ts; s += "\n\n";
            }
            s += "==== recent log ring (last 500 lines) ====\n";
            for (const auto& l : Logger::instance().getRecentLogs(500)) { s += l; s += "\n"; }
            if (!m_configPath.empty() && m_config)
            {
                const std::string appLog = siblingFile(m_configPath, m_config->logFile.c_str());
                std::string soemLog = appLog;
                const auto dot = soemLog.find_last_of('.');
                if (dot != std::string::npos) soemLog.insert(dot, "_soem");
                s += "\n==== app.log tail ====\n";
                s += tailFile(appLog, 512 * 1024);
                s += "\n==== soem log tail ====\n";
                s += tailFile(soemLog, 256 * 1024);
                // The settings files with the web password blanked (the
                // bundle is made to be shared), or left out when it cannot
                // be blanked. Read back as JSON too: a key written with an
                // escape ("webAuthToken", a hand edit) is the same key
                // to the parser but not to the text match.
                const auto settingsFile = [&](const char* name) -> std::string
                {
                    std::string text = wholeFile(siblingFile(m_configPath, name));
                    bool ok = redactWebAuthToken(text);
                    if (ok)
                    {
                        const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(text));
                        const QJsonValue tok = doc.isObject() ? doc.object().value("webAuthToken") : QJsonValue(QJsonValue::Undefined);
                        if (tok.isString() && !tok.toString().isEmpty() && tok.toString() != QStringLiteral("<redacted>")) ok = false;
                        else if (!tok.isUndefined() && !tok.isString()) ok = false;
                    }
                    if (!ok) text = "(left out: its web password could not be blanked)\n";
                    return text;
                };
                s += "\n==== rig.json ====\n";
                s += settingsFile("rig.json");
                s += "\n==== host.json ====\n";
                s += settingsFile("host.json");
            }
            res.set_header("Content-Disposition",
                           "attachment; filename=\"nullcat-support-bundle.txt\"");
            res.set_header("Cache-Control", "no-store");
            res.set_content(s, "text/plain; charset=utf-8");
        });

        svr.Get("/api/logs", [](const httplib::Request& req, httplib::Response& res)
        {
            int n = 100;
            if (req.has_param("n"))
            {
                try { n = std::stoi(req.get_param_value("n")); } catch (...) {}
                n = std::max(1, std::min(n, 500));
            }

            auto lines = Logger::instance().getRecentLogs(n);
            std::string json = "[";
            for (size_t i = 0; i < lines.size(); ++i)
            {
                json += jsonStr(lines[i]);
                if (i + 1 < lines.size()) json += ",";
            }
            json += "]";

            res.set_content(json, "application/json");
        });

        // ---- REST: status snapshot ----
        svr.Get("/api/status", [this](const httplib::Request&, httplib::Response& res)
        {
            res.set_content(buildStatusJson(), "application/json");
        });

        // Serve one of the split config files (host.json / rig.json) verbatim.
        auto serveConfigFile = [this](const char* name, httplib::Response& res)
        {
            if (m_configPath.empty()) { res.status = 404; res.set_content("{\"ok\":false,\"error\":\"no config path\"}", "application/json"); return; }
            std::ifstream f(siblingFile(m_configPath, name), std::ios::binary);
            if (!f) { res.status = 404; res.set_content(std::string("{\"ok\":false,\"error\":\"") + name + " not found\"}", "application/json"); return; }
            std::stringstream ss; ss << f.rdbuf();
            res.set_content(ss.str(), "application/json");
        };

        // GET /api/meta - surface-ownership hint for the web UI. hostOwner =
        // "native" when a native config UI owns host.json, "web" when headless.
        // The web shows/edits the host section only when it owns it.
        svr.Get("/api/meta", [this](const httplib::Request&, httplib::Response& res)
        {
            const bool rigPend  = filePending("rig.json", m_rigNeedsInit.load(), m_rigKnownMtime.load());
            const bool hostPend = hostRestartPending();
#ifndef NULLCAT_VERSION
#define NULLCAT_VERSION "dev"
#endif
            res.set_content(std::string("{\"hostOwner\":\"") + hostOwner()
                            + "\",\"configVersion\":2"
                            + ",\"version\":\"" NULLCAT_VERSION "\""
#ifdef _WIN32
                            + ",\"platform\":\"windows\""
#else
                            + ",\"platform\":\"linux\""
#endif
                            + ",\"rigPendingRestart\":"  + (rigPend  ? "true" : "false")
                            + ",\"hostPendingRestart\":" + (hostPend ? "true" : "false")
                            + "}",
                            "application/json");
        });

        // GET /api/rig - the portable rig config (axes + global feel), with
        // the apply generation it belongs to in X-Nullcat-Gen: the file and
        // the generation are read as one (a car entry, the car defaults, a
        // starting point or a profile rewrites the file and bumps the
        // generation under the same lock), so a save can say which copy it
        // edited and be refused when that copy is stale.
        svr.Get("/api/rig",  [this, serveConfigFile](const httplib::Request&, httplib::Response& res)
        {
            std::lock_guard<std::mutex> io(m_profilesIo);
            serveConfigFile("rig.json", res);
            res.set_header("X-Nullcat-Gen", std::to_string(m_carGen.load()));
        });
        // GET /api/host - the per-machine host config (read-only display on PC).
        svr.Get("/api/host", [serveConfigFile](const httplib::Request&, httplib::Response& res) { serveConfigFile("host.json", res); });

        // ---- Button bindings ----
        // buttons.json is the THIRD namespace: per-machine (this host's box),
        // but WEB-OWNED ON BOTH PLATFORMS (unlike host.json, native-owned on
        // PC) - the wizard must save exactly where host.json is read-only.
        // Missing file = empty map, not an error.
        svr.Get("/api/buttons", [this](const httplib::Request&, httplib::Response& res)
        {
            std::ifstream f(m_configPath.empty() ? std::string()
                            : siblingFile(m_configPath, "buttons.json"), std::ios::binary);
            if (!f) { res.set_content("{\"configVersion\":1,\"bindings\":[]}", "application/json"); return; }
            std::stringstream ss; ss << f.rdbuf();
            res.set_content(ss.str(), "application/json");
        });

        // ---- REST: commands ----
        // No CORS headers anywhere: the UI is served same-origin and needs
        // none, and their absence is the first layer keeping arbitrary web
        // pages on the LAN from reading responses cross-origin.
        auto postCmd = [&](const std::string& path,
                           std::function<void(const httplib::Request&, httplib::Response&)> fn)
        {
            svr.Post(path, [fn](const httplib::Request& req, httplib::Response& res)
            {
                fn(req, res);
            });
        };

        // Helper: build ok/error JSON response
        auto okResp = [](httplib::Response& res)
        {
            res.set_content("{\"ok\":true}", "application/json");
        };
        auto errResp = [](httplib::Response& res, const std::string& msg)
        {
            res.set_content("{\"ok\":false,\"error\":" + jsonStr(msg) + "}",
                "application/json");
            res.status = 400;
        };

        // ---- The commands' routes: thin wrappers over the table ----
        // The table itself is filled before this thread exists
        // (fillCommandTable); each entry gets its route here, so a route and
        // a reader's press (a HID box, the GPIO panel) run the same code and
        // get the same reply. Three routes are their own below, because they
        // also take an axis from the body: home, device/engage, device/release.
        auto sendReply = [](httplib::Response& res, const CommandReply& r)
        {
            res.status = r.status;
            res.set_content(r.body, "application/json");
        };
        for (const auto& entry : m_commands)
        {
            const std::string name = entry.first;
            if (name == "home" || name == "device/engage" || name == "device/release") continue;
            postCmd("/api/" + name, [this, name, sendReply](const httplib::Request&, httplib::Response& res)
            { sendReply(res, runCommand(name)); });
        }

        // Shared: validate `body` for namespace `which` against the other
        // namespace on disk, then atomically replace <which>.json. Single
        // writer per file: rig = web (both platforms); host = web only on
        // headless builds (refused there when natively owned). A body that
        // is structurally identical to the file is NOT written (no mtime
        // bump, no pending pill): a bench session lost an afternoon to the
        // pill lighting on every save and every restart being a first init.
        // Returns -1 on failure (response already set), 0 unchanged, 1 written.
        auto writeConfigNamespace = [this, errResp](const char* which,
            const std::vector<std::string>& errs, const std::string& body,
            httplib::Response& res, std::string* oldBodyOut) -> int
        {
            if (!errs.empty())
            {
                std::string m; for (auto& e : errs) m += (m.empty() ? "" : "; ") + e;
                errResp(res, m);
                return -1;
            }
            const std::string path = siblingFile(m_configPath, which);
            std::string oldBody;
            const bool haveOld = readWholeFile(path, oldBody);
            if (oldBodyOut) *oldBodyOut = haveOld ? oldBody : std::string();
            if (haveOld && jsonEqual(oldBody, body))
            {
                LOG_INFO(std::string("WebServer: ") + which + " save received - no changes, not written.");
                return 0;
            }
            if (!writeFileAtomic(path, QByteArray::fromStdString(body)))
            { errResp(res, std::string("Save failed: ") + which + " could not be written (nothing changed)."); return -1; }
            return 1;
        };

        // POST /api/rig - the web owns rig.json on both platforms.
        postCmd("/api/rig", [this, errResp, writeConfigNamespace](const httplib::Request& req, httplib::Response& res)
        {
            if (m_configPath.empty()) { errResp(res, "No config path configured."); return; }
            // One writer of rig.json at a time: a car entry, the car
            // defaults, a starting point or a profile load writes it too.
            std::lock_guard<std::mutex> io(m_profilesIo);
            // The page sends the apply generation its copy was loaded at
            // (X-Nullcat-Gen, from GET /api/rig). If the controller rewrote
            // the haptics since (follow car, a pull, a starting point, a
            // profile), the page's copy is stale and saving it would write
            // that apply away: 409, nothing written, the page reloads and
            // says so. A request without the header (a script) is taken as is.
            if (req.has_header("X-Nullcat-Gen"))
            {
                const std::string g = req.get_header_value("X-Nullcat-Gen");
                char* end = nullptr;
                const long want = std::strtol(g.c_str(), &end, 10);
                if (end == g.c_str() || *end != '\0' || want != m_carGen.load())
                {
                    res.status = 409;
                    res.set_content("{\"ok\":false,\"error\":\"The haptics settings changed on the controller after this page "
                                    "loaded them (a car entry, the car defaults, a starting point or a profile was applied, "
                                    "or another page saved): nothing was saved.\",\"gen\":" + jsonInt(m_carGen.load()) + "}", "application/json");
                    return;
                }
            }
            // Whether the running config's axes are the file's before this
            // save: not when an earlier save (or a hand edit) is waiting for
            // an Initialize. A g shape is staged by axis index, so only then
            // does an index in the file name the same running axis.
            const bool rigPendingBefore = m_rigNeedsInit.load()
                || (!m_configPath.empty() && fileMtime(siblingFile(m_configPath, "rig.json"))
                       > (m_rigKnownMtime.load() ? m_rigKnownMtime.load() : static_cast<long long>(m_processStart)));
            std::string oldBody;
            const int wr = writeConfigNamespace("rig.json", Config::validateRigBody(m_configPath, req.body),
                                                req.body, res, &oldBody);
            if (wr < 0) return;
            if (wr == 0)
            {
                res.set_content(std::string("{\"ok\":true,\"changed\":false,\"needsInit\":")
                                + (m_rigNeedsInit.load() ? "true" : "false") + ",\"gen\":" + jsonInt(m_carGen.load()) + "}", "application/json");
                return;
            }
            // The file changed: the generation moves, so another page holding
            // the older copy cannot save it over this one (409); the saving
            // page takes the new value from this reply.
            const int gen = m_carGen.fetch_add(1) + 1;
            // What changed decides the pill: haptics + device feel apply live
            // below; anything else waits for the next Initialize.
            const bool liveOnly = rigDiffIsLiveOnly(oldBody, req.body);
            if (!liveOnly) m_rigNeedsInit.store(true);
            m_rigKnownMtime.store(fileMtime(siblingFile(m_configPath, "rig.json")));
            LOG_INFO(liveOnly
                ? "WebServer: rig.json updated via web - haptics/device tuning only, applied live (no re-initialize needed)."
                : "WebServer: rig.json updated via web - applies on the next Initialize.");
            // A save that moved a setting the car table owns: the tiles no
            // longer carry the car's entry (or the defaults), so the car
            // row stops saying they do.
            if (carOwnedKeysChanged(oldBody, req.body)) setCarFlags(false, false);
            // The file as just written, through the one parser: the haptics
            // and the shaker shaping below are applied from it.
            Config fresh;
            const bool freshOk = fresh.load(m_configPath);
            // Device live-apply: stage each device axis's fresh params with
            // the motion controller - they land the moment that device is
            // (or next becomes) limp. Feel tuning never needs a restart.
            if (m_motion)
            {
                std::vector<DriveConfig> axes;
                if (Config::parseRigBodyAxes(req.body, axes))
                    for (size_t i = 0; i < axes.size() && i < MAX_DRIVES; ++i)
                    {
                        if (axisCaps(axes[i].axisType, axes[i].mode).isDevice())
                            m_motion->stageDeviceParams((int)i, axes[i].device);
                        // A belt's g shape, when nothing else on the axes
                        // changed and the running axes are the file's (in
                        // the same order and kind): live from the next cycle.
                        if (liveOnly && !rigPendingBefore && axes[i].beltSource == "g"
                            && axisCaps(axes[i].axisType, axes[i].mode).beltType)
                            m_motion->stageBeltG((int)i, axes[i]);
                    }
                // A save that changes the axes: a shape staged by index
                // would land on whatever axis that index is after it.
                if (!liveOnly) m_motion->clearStagedBeltG();
                // Haptics live-apply: reload the just-written config from
                // disk and stage its haptics tuning - amp/frequency/routing
                // edits take effect immediately, no re-initialize. (A save
                // is rare; the disk round-trip keeps one parser as truth.)
                if (freshOk)
                    m_motion->stageHaptics(fresh.get());
            }
            // Shaker shaping, every save, mixed or not: the cards are not the
            // loop's, and the page has been playing the edit live while it
            // was made. The saved shaping replaces the preview, and a held
            // compare lets go.
            if (m_shakers && freshOk) m_shakers->setShapes(fresh.get().shakerShaping);
            res.set_content(std::string("{\"ok\":true,\"changed\":true,\"needsInit\":")
                            + (m_rigNeedsInit.load() ? "true" : "false") + ",\"gen\":" + jsonInt(gen) + "}", "application/json");
        });

        // POST /api/host - only honored on headless builds (hostOwner == "web").
        // When a native UI owns host.json, refuse so a browser cannot become a
        // second writer of host.json - single-writer enforced server-side, not
        // merely hidden in the UI.
        postCmd("/api/host", [this, errResp, writeConfigNamespace](const httplib::Request& req, httplib::Response& res)
        {
            if (std::string(hostOwner()) == "native")
            {
                res.status = 403;
                res.set_content("{\"ok\":false,\"error\":\"host config is managed by the native app on this machine\"}",
                                "application/json");
                return;
            }
            if (m_configPath.empty()) { errResp(res, "No config path configured."); return; }
            std::lock_guard<std::mutex> io(m_hostIo);
            // The page sends the fields it shows; host.json carries more (the
            // GPIO pins, the e-stop pin among them, the allowed host names,
            // the loop CPU, the DC phase lock, ...). The page's fields go over
            // the file, and everything else stays: a save used to replace the
            // file with the page's object, and those reverted to their
            // defaults at the next start.
            std::string body = req.body;
            {
                std::string oldText;
                const QJsonDocument posted = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
                if (posted.isObject() && readWholeFile(siblingFile(m_configPath, "host.json"), oldText))
                {
                    const QJsonDocument onDisk = QJsonDocument::fromJson(QByteArray::fromStdString(oldText));
                    if (onDisk.isObject())
                    {
                        QJsonObject merged = onDisk.object();
                        const QJsonObject page = posted.object();
                        for (auto it = page.begin(); it != page.end(); ++it) merged[it.key()] = it.value();
                        body = QJsonDocument(merged).toJson(QJsonDocument::Indented).toStdString();
                    }
                }
            }
            // An edit of the file this process has not taken (the pending
            // rule of /api/meta), read before this save moves the file's
            // time: it still waits for its restart after a save that needs
            // none itself.
            const std::string hostPath = siblingFile(m_configPath, "host.json");
            const bool editedOutside = filePending("host.json", false, m_hostKnownMtime.load());
            std::string oldBody;
            const int wr = writeConfigNamespace("host.json", Config::validateHostBody(m_configPath, body),
                                                body, res, &oldBody);
            if (wr < 0) return;
            if (wr == 1)
            {
                // The cards' levels are taken now, by the cards that are
                // playing; every other host setting is read at start.
                const bool restart = Config::hostChangeNeedsRestart(oldBody, body);
                if (restart || editedOutside) m_hostNeedsRestart.store(true);
                m_hostKnownMtime.store(fileMtime(hostPath));
                const int cards = applyCardLevels(Config::shakerCardsOfHostBody(body));
                LOG_INFO(restart ? std::string("WebServer: host.json updated via web - applies on the next service/app restart.")
                                 : strf("WebServer: host.json updated via web - sound card levels only, taken by %d open card(s).", cards));
            }
            res.set_content(std::string("{\"ok\":true,\"changed\":") + (wr == 1 ? "true" : "false")
                            + ",\"needsRestart\":" + (m_hostNeedsRestart.load() ? "true" : "false") + "}",
                            "application/json");
        });

        // start, stop and estop: table entries with their routes from the
        // loop above. The e-stop release stays a route alone (desktop-only
        // re-arm: it needs eyes on the rig, so no box binds it).
        postCmd("/api/estop/release", [this, okResp](const httplib::Request&, httplib::Response& res)
        {
            // Releases the input only: the trip holds until the drives are
            // re-initialized (Initialize clears it).
            if (m_motion) m_motion->setEmergencyStop(false, MotionController::EstopSource::Web);
            okResp(res);
        });

        // The route's optional {"axis": N} (1-based, chain order): -1 when
        // absent or 0, the index when in range, and a refusal (false) when
        // out of range.
        auto axisFromBody = [this, errResp](const httplib::Request& req, httplib::Response& res, int& axisIndex) -> bool
        {
            axisIndex = -1;
            if (req.body.empty()) return true;
            QJsonParseError pe;
            const QJsonDocument doc = QJsonDocument::fromJson(
                QByteArray(req.body.c_str(), (int)req.body.size()), &pe);
            if (pe.error != QJsonParseError::NoError || !doc.isObject()) return true;
            const int axis = doc.object().value("axis").toInt(0);
            if (axis == 0) return true;
            const int n = m_config ? (int)m_config->drives.size() : 0;
            if (axis < 1 || axis > n) { errResp(res, "axis out of range."); return false; }
            axisIndex = axis - 1;
            return true;
        };

        // Home: the command homes every axis; the route also homes one axis.
        // Hexapods need that: six coupled legs torque-searching at once can
        // trip each other's thresholds, so legs home one at a time.
        postCmd("/api/home", [this, errResp, axisFromBody, sendReply](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
            int axisIndex = -1;
            if (!axisFromBody(req, res, axisIndex)) return;
            sendReply(res, enqueueMotion(MotionCommand::Type::StartHoming, axisIndex));
        });

        // Device engage / release: the routes also take {"axis": N} for one
        // device; the commands (and the GPIO panel) take every device axis.
        const auto deviceRoute = [this, errResp, axisFromBody, sendReply](
            MotionCommand::Type type, const httplib::Request& req, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
            int axisIndex = -1;
            if (!axisFromBody(req, res, axisIndex)) return;
            sendReply(res, enqueueMotion(type, axisIndex));
        };
        postCmd("/api/device/engage", [deviceRoute](const httplib::Request& req, httplib::Response& res)
        { deviceRoute(MotionCommand::Type::EngageDevice, req, res); });
        postCmd("/api/device/release", [deviceRoute](const httplib::Request& req, httplib::Response& res)
        { deviceRoute(MotionCommand::Type::ReleaseDevice, req, res); });

        // Haptics Test button: fires the detent click (effect=detentClick) or
        // previews one continuous effect at full level for ~2 s. Enqueued so
        // the layer is only ever touched from the RT thread.
        postCmd("/api/haptics/test", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
            // Body: {"effect": "<registry key>"}.
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const std::string key = doc.isObject() ? doc.object().value("effect").toString().toStdString() : std::string();
            // Every press and every refusal is in the log, with the reason:
            // a refusal on the page used to leave nothing behind to read.
            const auto refuse = [&](const std::string& why)
            {
                LOG_INFO("Haptics: Test " + (key.empty() ? std::string("(no effect)") : key) + " refused: " + why);
                errResp(res, why);
            };
            const haptics::EffectInfo* info = haptics::findEffect(key.c_str());
            if (!info) { refuse("Unknown effect."); return; }

            // The effect as SAVED has to be able to produce something, and
            // one of the axes it routes to has to be live, or the button is
            // a mystery (a bench session read a full wave on an effect at
            // amp 0 / no route as "fires visually, nothing felt"). Disk is
            // truth: unsaved edits in the browser are not what would play.
            Config saved;
            {
                // Read whole (an apply in flight writes it under the same
                // lock); released before the command goes to the engine.
                std::lock_guard<std::mutex> io(m_profilesIo);
                if (!saved.load(m_configPath)) { refuse("Cannot read the saved config: " + saved.lastError()); return; }
            }
            const AppConfig& sc = saved.get();
            const haptics::EffectParams& ep = sc.hapticsFx[static_cast<size_t>(info->id)];
            if (ep.ampPct <= 0.0)
            { refuse("Effect amplitude is 0 in the saved config: set amp % and Save first."); return; }
            if (!haptics::Layer::hasRoute(ep))
            { refuse("Effect has no route in the saved config: open its route chip, set a gain, then Save."); return; }
            if (sc.hapticsMasterGain <= 0.0)
            { refuse("Master gain is 0: nothing can be felt."); return; }
            if (m_motion->hapticsTileMuted(static_cast<int>(info->id)))
            { refuse("This effect is muted: unmute it (its M) to test it."); return; }

            // Each destination with the state it is in, and what would make
            // it live: a seat axis plays while unparked (online), a belt
            // while tensioned, a device while engaged, a shaker while its
            // card is open. The old message told a parked seat axis to
            // "engage the device or tension the belt".
            const MotionStatus ms = m_motion->getMotionStatus();
            bool routedLive = false, needLoop = false, needUnpark = false, needTension = false, needEngage = false,
                 needCard = false, busy = false;
            std::string routed;
            for (const haptics::Route& r : ep.routes)
            {
                if (r.gain <= 0.0) continue;
                std::string name, state;
                // An open shaker channel is live with the loop stopped too
                // (the idle clock steps the layer).
                if (r.shaker >= 0)
                {
                    name = "shaker " + std::to_string(r.shaker + 1);
                    if (m_shakers && m_shakers->channelLive(r.shaker)) routedLive = true;
                    else { state = "sound card not open"; needCard = true; }
                }
                else
                {
                    if (r.axis < 0) continue;
                    const DriveConfig* d = (static_cast<size_t>(r.axis) < sc.drives.size()) ? &sc.drives[static_cast<size_t>(r.axis)] : nullptr;
                    name = (d && !d->name.empty()) ? d->name : "axis " + std::to_string(r.axis + 1);
                    const bool belt   = d && d->axisType == "belt";
                    const bool device = d && (d->axisType == "shifter" || d->axisType == "pedal");
                    // numDrives is 0 until the loop runs: nothing is live then.
                    if (r.axis >= ms.numDrives) { state = "loop not running"; needLoop = true; }
                    else switch (ms.axisState[r.axis])
                    {
                        case AxisMotionState::ONLINE:
                        case AxisMotionState::BLENDING:  routedLive = true; break;
                        case AxisMotionState::PARKED:
                            if (belt)        { state = "slack";    needTension = true; }
                            else if (device) { state = "released"; needEngage  = true; }
                            else             { state = "parked";   needUnpark  = true; }
                            break;
                        case AxisMotionState::HOMING:    state = "homing";    busy = true; break;
                        case AxisMotionState::UNPARKING: state = "unparking"; busy = true; break;
                        case AxisMotionState::PARKING:   state = "parking";   busy = true; break;
                        case AxisMotionState::ESTOPPING: state = "e-stop";    busy = true; break;
                        case AxisMotionState::TESTING:   state = "in a commissioning test"; busy = true; break;
                    }
                }
                routed += (routed.empty() ? "" : ", ") + name + (state.empty() ? "" : ": " + state);
            }
            if (!routedLive)
            {
                std::string todo;
                const auto add = [&todo](const char* s) { todo += (todo.empty() ? "" : ", ") + std::string(s); };
                if (needLoop)    add("start the loop");
                if (needUnpark)  add("unpark the seat axes");
                if (needTension) add("tension the belt");
                if (needEngage)  add("engage the device");
                if (needCard)    add("open the sound card (reopen on the shaker line)");
                if (todo.empty() && busy) add("wait until they finish (or end the commissioning test)");
                refuse("Nothing it routes to is live (" + routed + ")" + (todo.empty() ? std::string(".") : ": " + todo + "."));
                return;
            }

            MotionCommand cmd; cmd.type = MotionCommand::Type::HapticsTest; cmd.intVal = static_cast<int>(info->id);
            if (!m_motion->enqueueCommand(cmd)) { refuse("Command queue full."); return; }
            LOG_INFO("Haptics: Test " + key + " (" + routed + ").");
            okResp(res);
        });

        // GET /api/haptics/schema - the effect table (HapticsRegistry.h) as
        // JSON: key, label, kind, channels, the tunables to show with their
        // ranges, and the defaults. The browser builds its tiles from this,
        // so it carries no copy of the effect list.
        svr.Get("/api/haptics/schema", [this](const httplib::Request&, httplib::Response& res)
        {
            QJsonArray effects;
            const QJsonObject freshHaptics = Config::writeHapticsObject(AppConfig{});
            // The settings a type of car (a starting point) sets, per tile:
            // any shipped starting point's, so a tile shows what moves with
            // the type as it shows what moves with the car.
            std::map<std::string, std::set<std::string>> typeKeys;
            for (const HapticsPresets::Preset& p : m_presets.list())
                for (auto t = p.haptics.constBegin(); t != p.haptics.constEnd(); ++t)
                    if (t.value().isObject())
                    {
                        const QJsonObject tile = t.value().toObject();
                        for (auto k = tile.constBegin(); k != tile.constEnd(); ++k)
                            typeKeys[t.key().toStdString()].insert(k.key().toStdString());
                    }
            for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
            {
                const haptics::EffectInfo& info = haptics::effectInfo(i);
                QJsonObject e;
                e["key"]   = info.key;
                e["label"] = info.label;
                e["kind"]  = (info.kind == haptics::Kind::Transient) ? "transient"
                           : (info.kind == haptics::Kind::Engine)    ? "engine"
                           : (info.kind == haptics::Kind::Slip)      ? "slip"
                           : (info.kind == haptics::Kind::Road)      ? "road"
                           : (info.kind == haptics::Kind::Kerb)      ? "kerb"
                           : (info.kind == haptics::Kind::Abs)       ? "abs"
                           : (info.kind == haptics::Kind::Tc)        ? "tc"
                           : (info.kind == haptics::Kind::Surface)   ? "surface"
                           : (info.kind == haptics::Kind::Wheels)    ? "wheels"
                           : (info.kind == haptics::Kind::Impacts)   ? "impacts"
                           : (info.kind == haptics::Kind::Driveline) ? "driveline" : "continuous";
                if (info.kind != haptics::Kind::Transient) e["fxIdx"] = static_cast<int>(info.fx);
                e["id"] = i;   // registry order: the status hapMute[] index
                // Per-wheel effects: routes carry a part (route editor shows the selector).
                e["parts"] = haptics::kindHasParts(info.kind);
                // The settings a car's entry sets (follow car) and "save for
                // this car" stores; the tile marks them.
                QJsonArray carKeys;
                for (const std::string& k : CarTable::carKeys(info.key)) carKeys.append(QString::fromStdString(k));
                e["carKeys"] = carKeys;
                // ...and the settings a starting point (Road car, Cup car,
                // GT3, Open wheeler) sets: the type of car's.
                QJsonArray typeArr;
                if (const auto it = typeKeys.find(info.key); it != typeKeys.end())
                    for (const std::string& k : it->second) typeArr.append(QString::fromStdString(k));
                e["typeKeys"] = typeArr;
                QJsonArray ch;
                for (const char* c : info.channels) { if (!c) break; ch.append(c); }
                e["channels"] = ch;
                QJsonArray params;
                for (int k = 0; k < info.paramCount; ++k)
                {
                    const haptics::ParamSpec& ps = info.params[k];
                    QJsonObject p;
                    p["key"] = ps.key; p["label"] = ps.label;
                    p["min"] = ps.min; p["max"] = ps.max; p["step"] = ps.step;
                    if (const char* help = haptics::paramHelp(info.key, ps.key)) p["help"] = help;
                    if (ps.opts)
                    {
                        QJsonArray opts;
                        for (const QString& o : QString(ps.opts).split('|')) opts.append(o);
                        p["opts"] = opts;
                    }
                    params.append(p);
                }
                e["params"] = params;
                // The tile's defaults: what a fresh config saves for it (the
                // writer rig.json goes through), so the strip's defaults and a
                // fresh install agree on every key, peakPct included.
                QJsonObject d = freshHaptics.value(info.key).toObject();
                d.remove("routes");
                e["defaults"] = d;
                e["tip"] = info.tip;
                effects.append(e);
            }
            // The sim channel token registry (NcxTokens.h): the bindings
            // editor's list, the status ncxHave[] order, and what the chip
            // syntax ("slipAngle*", "a|b", "~optional") expands against.
            QJsonArray tokens;
            for (int t = 0; t < NcxTok::TokenCount; ++t) tokens.append(ncxTokenName(t));
            QJsonArray parts;
            for (int i = 0; i < haptics::PART_COUNT; ++i) parts.append(haptics::partKey(static_cast<haptics::Part>(i)));
            QJsonObject root;
            root["effects"] = effects; root["masterGainDefault"] = 1.0;
            root["tokens"] = tokens; root["maxSlots"] = MAX_NCX_CHANNELS; root["parts"] = parts;
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });

        // GET /api/haptics/status?game=<name> - the sticky per-sim record:
        // every game seen (most recent first), the one asked for (default
        // the current one) with per-effect delivered / produced / lastSeen.
        svr.Get("/api/haptics/status", [this](const httplib::Request& req, httplib::Response& res)
        {
            const std::string game = req.has_param("game") ? req.get_param_value("game") : m_effectStatus.currentGame();
            const EffectStatus::Records rec = m_effectStatus.records(game);
            QJsonArray games;
            for (const std::string& g : m_effectStatus.games()) games.append(QString::fromStdString(g));
            QJsonObject effects;
            for (int i = 0; i < haptics::EFFECT_COUNT; ++i)
            {
                const EffectRecord& r = rec[static_cast<size_t>(i)];
                QJsonObject e;
                e["delivered"] = r.delivered; e["produced"] = r.produced;
                e["lastSeen"]  = static_cast<double>(r.lastSeenMs);
                effects[haptics::effectInfo(i).key] = e;
            }
            QJsonObject root;
            root["games"] = games; root["game"] = QString::fromStdString(game);
            root["current"] = QString::fromStdString(m_effectStatus.currentGame());
            root["effects"] = effects;
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        // POST /api/haptics/status/clear - body {"game":"<name>"} forgets one
        // game's record; {"all":true} forgets everything.
        postCmd("/api/haptics/status/clear", [this, okResp](const httplib::Request& req, httplib::Response& res)
        {
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const QJsonObject o = doc.isObject() ? doc.object() : QJsonObject();
            if (o.value("all").toBool(false)) m_effectStatus.clearAll();
            else m_effectStatus.clear(o.value("game").toString().toStdString());
            if (!m_configPath.empty()) m_effectStatus.save(m_configPath);
            okResp(res);
        });

        // Haptics profiles. GET lists them with the active one, the bindings
        // and what the stream currently names. Save snapshots the SAVED set
        // under a name; load copies a profile over the live set (applied
        // live); delete forgets one; bind ties the current car (or a given
        // car/game) to a profile; unbind drops a key.
        svr.Get("/api/haptics/profiles", [this](const httplib::Request&, httplib::Response& res)
        {
            QJsonArray names;
            for (const std::string& n : m_profiles.names()) names.append(QString::fromStdString(n));
            QJsonObject binds;
            for (const auto& kv : m_profiles.bindings()) binds[QString::fromStdString(kv.first)] = QString::fromStdString(kv.second);
            QJsonObject root;
            root["profiles"] = names;
            root["active"]   = QString::fromStdString(m_profiles.active());
            root["bindings"] = binds;
            std::string car, game;
            if (m_telemetry) { const TelemetryData td = m_telemetry->getLatestData(/*wait=*/true); if (td.ncxFresh || td.ncxFrozen) { car = td.car; game = td.game; } }
            root["car"] = QString::fromStdString(car); root["game"] = QString::fromStdString(game);
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        const auto profileName = [](const httplib::Request& req) -> std::string
        {
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            std::string n = doc.isObject() ? doc.object().value("name").toString().trimmed().toStdString() : std::string();
            if (n.size() > 48) n.resize(48);
            return n;
        };
        postCmd("/api/haptics/profiles/save", [this, okResp, errResp, profileName](const httplib::Request& req, httplib::Response& res)
        {
            const std::string name = profileName(req);
            if (name.empty()) { errResp(res, "Give the profile a name."); return; }
            std::string err;
            if (!snapshotProfile(name, err)) { errResp(res, "Could not save the profile: " + err); return; }
            okResp(res);
        });
        postCmd("/api/haptics/profiles/load", [this, okResp, errResp, profileName](const httplib::Request& req, httplib::Response& res)
        {
            const std::string name = profileName(req);
            std::string err;
            if (!loadProfile(name, err)) { errResp(res, "Could not load the profile: " + err); return; }
            LOG_INFO(strf("Haptics: profile '%s' loaded from the web.", name.c_str()));
            okResp(res);
        });
        postCmd("/api/haptics/profiles/delete", [this, okResp, errResp, profileName](const httplib::Request& req, httplib::Response& res)
        {
            const std::string name = profileName(req);
            if (!m_profiles.remove(name)) { errResp(res, "Unknown profile."); return; }
            if (!m_configPath.empty()) m_profiles.save(m_configPath);
            okResp(res);
        });
        postCmd("/api/haptics/profiles/bind", [this, okResp, errResp, profileName](const httplib::Request& req, httplib::Response& res)
        {
            // Body: {"name": profile, "car": "<name>"} or {"name", "game": "<name>"};
            // with neither, the car the stream currently names (else its game).
            const std::string name = profileName(req);
            if (!m_profiles.has(name)) { errResp(res, "Unknown profile."); return; }
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const QJsonObject o = doc.isObject() ? doc.object() : QJsonObject();
            std::string key;
            if (o.contains("car") && !o.value("car").toString().isEmpty())       key = HapticsProfiles::carKey(o.value("car").toString().toStdString());
            else if (o.contains("game") && !o.value("game").toString().isEmpty()) key = HapticsProfiles::gameKey(o.value("game").toString().toStdString());
            else if (m_telemetry)
            {
                const TelemetryData td = m_telemetry->getLatestData(/*wait=*/true);
                if (td.car[0])       key = HapticsProfiles::carKey(td.car);
                else if (td.game[0]) key = HapticsProfiles::gameKey(td.game);
            }
            if (key.empty()) { errResp(res, "The sim has not named a car or game yet: nothing to bind to."); return; }
            m_profiles.bind(key, name);
            if (!m_configPath.empty()) m_profiles.save(m_configPath);
            res.set_content("{\"ok\":true,\"key\":" + jsonStr(key) + "}", "application/json");
        });
        postCmd("/api/haptics/profiles/unbind", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const std::string key = doc.isObject() ? doc.object().value("key").toString().toStdString() : std::string();
            if (key.empty()) { errResp(res, "Which binding?"); return; }
            m_profiles.unbind(key);
            if (!m_configPath.empty()) m_profiles.save(m_configPath);
            okResp(res);
        });

        // Starting points (presets.json beside the executable). GET lists
        // them in the file's order with their descriptions; apply merges
        // one over the live set (saved to rig.json and applied live, like a
        // car entry: its slip, road, kerb, wheels and impacts settings only)
        // and bumps the apply generation so every page refreshes its copy.
        svr.Get("/api/haptics/presets", [this](const httplib::Request&, httplib::Response& res)
        {
            QJsonArray arr;
            for (const HapticsPresets::Preset& p : m_presets.list())
            {
                QJsonObject o;
                o["name"]        = QString::fromStdString(p.name);
                o["description"] = QString::fromStdString(p.description);
                arr.append(o);
            }
            QJsonObject root; root["presets"] = arr;
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        postCmd("/api/haptics/presets/apply", [this, errResp](const httplib::Request& req, httplib::Response& res)
        {
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const std::string name = doc.isObject() ? doc.object().value("name").toString().trimmed().toStdString() : std::string();
            if (name.empty()) { errResp(res, "Pick a starting point."); return; }
            std::string err;
            if (!applyPreset(name, err)) { errResp(res, "Could not apply the starting point: " + err); return; }
            LOG_INFO(strf("Haptics: starting point '%s' applied from the web.", name.c_str()));
            setCarType(name, "you");   // the type in force, a car named or not
            // The new generation: the page that asked reloads by itself and
            // need not again when the status shows it.
            res.set_content("{\"ok\":true,\"gen\":" + jsonInt(m_carGen.load()) + "}", "application/json");
        });

        // ---- Car table: the current car's entry and the whole list; pull
        // (apply an entry: the current car's, or any by key, as a starting
        // point for a car the table lacks); save the strip's car-owned
        // values under the current car; forget that user entry.
        svr.Get("/api/cars", [this](const httplib::Request&, httplib::Response& res)
        {
            QJsonObject root;
            {
                std::lock_guard<std::mutex> lk(m_carMx);
                root["car"]     = QString::fromStdString(m_carState.car);
                root["carId"]   = QString::fromStdString(m_carState.carId);
                root["game"]    = QString::fromStdString(m_carState.game);
                root["key"]     = QString::fromStdString(m_carState.match.key);
                root["name"]    = QString::fromStdString(m_carState.match.name);
                root["source"]  = QString::fromStdString(m_carState.match.source);
                root["notes"]   = QString::fromStdString(m_carState.match.notes);
                root["near"]    = m_carState.match.nearMatch;
                root["applied"] = m_carState.applied;
                root["defaults"] = m_carState.defaults;
                root["described"] = m_carState.described;   // the sender's engine on top of the defaults
                root["typed"]     = m_carState.typed;       // ...and its type of car as the starting point
                root["type"]      = QString::fromStdString(m_carState.type);      // the starting point in force for the car...
                root["typeFrom"]  = QString::fromStdString(m_carState.typeFrom);  // ..."game" (the sender's type of car), "you" (applied from the page), "last car" (the game's, for the car before)
            }
            root["follow"] = followCarEnabled();
            root["stock"]  = m_cars.stockCount();
            root["user"]   = m_cars.userCount();
            root["gen"]    = m_carGen.load();
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        svr.Get("/api/cars/list", [this](const httplib::Request&, httplib::Response& res)
        {
            QJsonArray arr;
            for (const CarTable::Item& it : m_cars.list())
            {
                QJsonObject o;
                o["key"] = QString::fromStdString(it.key);  o["name"]   = QString::fromStdString(it.name);
                o["game"] = QString::fromStdString(it.game); o["source"] = QString::fromStdString(it.source);
                arr.append(o);
            }
            QJsonObject root; root["cars"] = arr;
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        postCmd("/api/cars/pull", [this, errResp](const httplib::Request& req, httplib::Response& res)
        {
            // Body: {"key": "<entry>"} applies that entry; {} applies the
            // current car's own entry.
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const std::string key = doc.isObject() ? doc.object().value("key").toString().toStdString() : std::string();
            CarTable::Match m;
            if (!key.empty())
            {
                m = m_cars.findKey(key);
                if (m.source.empty()) { errResp(res, "No such entry in the car table."); return; }
            }
            else
            {
                std::string car;
                { std::lock_guard<std::mutex> lk(m_carMx); m = m_carState.match; car = m_carState.car; }
                if (car.empty()) { errResp(res, "The sim has not named a car yet."); return; }
                if (m.source.empty()) { errResp(res, "No entry for " + car + " in the car table: pick one from the list as a starting point."); return; }
            }
            std::string err;
            if (!applyCarEntry(m, err)) { errResp(res, "Could not apply the car preset: " + err); return; }
            {
                // Applied by hand: the tiles carry this entry now, which is
                // the car's own only when it was the car's own.
                bool own = key.empty();
                if (!own) { std::lock_guard<std::mutex> lk(m_carMx); own = (m.key == m_carState.match.key); }
                setCarFlags(own, false);
            }
            LOG_INFO(strf("Haptics: car preset '%s' (%s) applied from the web.", m.key.c_str(), m.source.c_str()));
            res.set_content("{\"ok\":true,\"key\":" + jsonStr(m.key) + ",\"name\":" + jsonStr(m.name)
                            + ",\"source\":" + jsonStr(m.source) + "}", "application/json");
        });
        postCmd("/api/cars/save", [this, errResp](const httplib::Request& req, httplib::Response& res)
        {
            // The SAVED strip's car-owned values under the current car's
            // key, in the user layer. Name and notes: the body's, else the
            // existing entry's (user, then stock), else the car's name.
            if (m_configPath.empty()) { errResp(res, "No config path configured."); return; }
            std::string car, carId, game;
            CarTable::Match cur;
            { std::lock_guard<std::mutex> lk(m_carMx); car = m_carState.car; carId = m_carState.carId; game = m_carState.game; cur = m_carState.match; }
            if (car.empty()) { errResp(res, "The sim has not named a car yet: nothing to save under."); return; }
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const QJsonObject body = doc.isObject() ? doc.object() : QJsonObject();
            std::string name  = body.value("name").toString().trimmed().toStdString();
            std::string notes = body.contains("notes") ? body.value("notes").toString().toStdString() : cur.notes;
            // A near match's name is another car's (the base the sim's name
            // starts with): the new entry is this car's, under its own name,
            // or the base car would find it by name.
            if (name.empty()) name = (cur.name.empty() || cur.nearMatch) ? car : cur.name;
            if (name.size() > 64) name.resize(64);
            if (notes.size() > 4000) notes.resize(4000);
            Config cfg;
            {
                // The saved rig, read whole: an apply in flight writes it under the same lock.
                // As written (no clamp): the entry keeps the values the file holds.
                std::lock_guard<std::mutex> io(m_profilesIo);
                if (!cfg.load(m_configPath, /*forRun=*/false)) { errResp(res, "Cannot read the config: " + cfg.lastError()); return; }
            }
            const std::string key = carKeyFor(game, car, carId);
            if (const std::string ue = m_cars.userError(); !ue.empty()) { errResp(res, ue); return; }
            m_cars.putUser(key, CarTable::fromHapticsObject(Config::writeHapticsObject(cfg.get()), name, notes));
            if (!m_cars.saveUser(m_configPath)) { errResp(res, "Cannot write cars.local.json."); return; }
            { std::lock_guard<std::mutex> lk(m_carMx); m_carState.match = findCar(game, car, carId); }
            setCarFlags(true, false);
            LOG_INFO(strf("Haptics: car preset '%s' saved to your layer.", key.c_str()));
            res.set_content("{\"ok\":true,\"key\":" + jsonStr(key) + "}", "application/json");
        });
        postCmd("/api/cars/forget", [this, errResp, okResp](const httplib::Request& req, httplib::Response& res)
        {
            // Body: {"key": "<entry>"}, else the current car's user entry.
            if (m_configPath.empty()) { errResp(res, "No config path configured."); return; }
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            std::string key = doc.isObject() ? doc.object().value("key").toString().toStdString() : std::string();
            std::string car, carId, game;
            { std::lock_guard<std::mutex> lk(m_carMx); car = m_carState.car; carId = m_carState.carId; game = m_carState.game; }
            if (key.empty())
            {
                if (car.empty()) { errResp(res, "The sim has not named a car yet."); return; }
                // Yours for this car: filed under the id, or under the
                // name by an older plugin.
                key = carKeyFor(game, car, carId);
                if (!carId.empty() && m_cars.findKey(key).source != "user") key = m_cars.keyFor(game, car);
            }
            if (const std::string ue = m_cars.userError(); !ue.empty()) { errResp(res, ue); return; }
            if (!m_cars.removeUser(key)) { errResp(res, "No entry of yours for " + key + "."); return; }
            m_cars.saveUser(m_configPath);
            if (!car.empty())
            {
                // The tiles keep what they carried (yours): not the defaults.
                { std::lock_guard<std::mutex> lk(m_carMx); m_carState.match = findCar(game, car, carId); }
                setCarFlags(false, false);
            }
            okResp(res);
        });

        // Shakers: the playback devices the backend can see (for the host
        // settings picker) and a per-channel tone test (40 Hz for a second,
        // through the whole chain, with or without the control loop).
        svr.Get("/api/shakers/devices", [this](const httplib::Request&, httplib::Response& res)
        {
            QJsonArray devs;
            if (m_shakers)
                for (const haptics::ShakerDeviceInfo& d : m_shakers->listDevices())
                {
                    QJsonObject o; o["name"] = QString::fromStdString(d.name); o["default"] = d.isDefault;
                    devs.append(o);
                }
            QJsonObject root; root["devices"] = devs;
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        // The shaping editor's limits and the default shaping, so the page
        // holds no copy of either (ShakerShape.h is the one place).
        svr.Get("/api/shakers/schema", [](const httplib::Request&, httplib::Response& res)
        {
            using namespace haptics::shape_k;
            auto range = [](double lo, double hi) { QJsonArray a; a.append(lo); a.append(hi); return a; };
            QJsonObject lim;
            lim["hz"] = range(kHzMin, kHzMax);             lim["db"] = range(kDbMin, kDbMax);
            lim["q"] = range(kQMin, kQMax);                lim["thresholdDb"] = range(kThrMin, kThrMax);
            lim["ratio"] = range(kRatioMin, kRatioMax);    lim["kneeDb"] = range(kKneeMin, kKneeMax);
            lim["attackMs"] = range(kAttackMin, kAttackMax); lim["releaseMs"] = range(kReleaseMin, kReleaseMax);
            lim["makeupDb"] = range(kMakeupMin, kMakeupMax);
            QJsonArray types;
            for (int t = 0; t < haptics::BAND_TYPES; ++t) types.append(QString::fromLatin1(haptics::bandTypeName(static_cast<haptics::BandType>(t))));
            QJsonObject sweep; sweep["fromHz"] = kSweepFromHz; sweep["toHz"] = kSweepToHz; sweep["sec"] = kSweepSec;
            QJsonObject root;
            root["bands"] = haptics::SHAPE_BANDS; root["types"] = types; root["limits"] = lim;
            root["default"] = Config::shapeToJson(haptics::ShakerShape{});
            root["sweep"] = sweep; root["toneSec"] = kToneSec;
            res.set_content(QJsonDocument(root).toJson(QJsonDocument::Compact).toStdString(), "application/json");
        });
        // POST /api/shakers/shape - the shaping editor's live preview, never
        // saved: {"channel":n (0-based),"shape":{eq, comp},"bypass":bool}
        // plays that shaping on shaker n now (bypass: the compare key held,
        // EQ and compressor faded out). {"revert":true} puts every shaker
        // back on the saved shaping (the page left with an edit unsaved).
        // A save (POST /api/rig) applies the saved shaping too. Values out
        // of range are clamped here, as on load.
        postCmd("/api/shakers/shape", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_shakers || !(m_config && m_config->shakersEnabled))
            { errResp(res, "Shakers are off: enable them in the host settings and restart."); return; }
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            if (!doc.isObject()) { errResp(res, "Malformed body: expected a JSON object."); return; }
            const QJsonObject o = doc.object();
            if (o.value("revert").toBool(false))
            {
                // The rig.json writers' lock: a revert racing a save (the page
                // closed right after Save) applies either the file before the
                // save, then the save applies the new one, or the new one.
                std::lock_guard<std::mutex> io(m_profilesIo);
                Config fresh;
                if (m_configPath.empty() || !fresh.load(m_configPath)) { errResp(res, "The saved settings could not be read."); return; }
                m_shakers->setShapes(fresh.get().shakerShaping);
                okResp(res);
                return;
            }
            const int ch = o.value("channel").toInt(-1);
            if (ch < 0 || ch >= m_shakers->totalChannels()) { errResp(res, "Channel out of range."); return; }
            if (!o.value("shape").isObject()) { errResp(res, "Malformed body: no shape object."); return; }
            haptics::ShakerShape s;
            if (!Config::shapeFromJson(o.value("shape").toObject(), s)) { errResp(res, "Unknown band type."); return; }
            haptics::sanitize(s);
            m_shakers->setShape(ch, s, o.value("bypass").toBool(false));
            okResp(res);
        });
        // POST /api/shakers/test - {"channel":n} plays the 40 Hz test burst
        // through the haptics layer (the whole path from the control loop).
        // "kind":"sweep" (10 to 200 Hz, 10 s), "tone" with "hz" (3 s; asked
        // again while it plays, it moves there and plays on) and "stop" are
        // the shaping editor's, made at the card.
        postCmd("/api/shakers/test", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_shakers || !m_shakers->anyOpen())
            { errResp(res, "No shaker output is open: enable shakers in the host settings and restart."); return; }
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            if (!doc.isObject()) { errResp(res, "Malformed body: expected a JSON object."); return; }
            const QJsonObject o = doc.object();
            const int ch = o.value("channel").toInt(-1);
            if (ch < 0 || ch >= m_shakers->totalChannels()) { errResp(res, "Channel out of range."); return; }
            if (!m_shakers->channelLive(ch)) { errResp(res, "That channel's device is not open."); return; }
            const QString kind = o.value("kind").toString("burst");
            if (kind == "burst")
            {
                if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
                m_motion->requestShakerTone(ch);
            }
            else
            {
                const int k = (kind == "sweep") ? haptics::ShakerDsp::TestSweep
                            : (kind == "tone")  ? haptics::ShakerDsp::TestTone
                            : (kind == "stop")  ? haptics::ShakerDsp::TestStop : -1;
                if (k < 0) { errResp(res, "Unknown test kind: burst, sweep, tone or stop."); return; }
                const double hz = o.value("hz").toDouble(40.0);
                if (k == haptics::ShakerDsp::TestTone && !std::isfinite(hz)) { errResp(res, "A tone needs its hz."); return; }
                m_shakers->startTest(ch, k, hz);
            }
            okResp(res);
        });
        // Open every shaker card again with the same request: a card
        // unplugged and plugged back in, or the sound output moved. Shaker
        // numbering is unchanged, and the RT side never waits for it (each
        // card drops its gate first and raises it last).
        postCmd("/api/shakers/reopen", [this, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_shakers || !(m_config && m_config->shakersEnabled))
            { errResp(res, "Shakers are off: enable them in the host settings and restart."); return; }
            const bool all = m_shakers->reopen();
            res.set_content(std::string("{\"ok\":true,\"allOpen\":") + (all ? "true" : "false") + "}", "application/json");
        });

        // Haptics mutes (runtime only, not persisted). Body {"on":true|false}
        // (1/0 as well): the master, every tile muted or every tile unmuted.
        // With "effect":"<registry key>": that one tile (mute all, then
        // unmute one: a solo). A body without a boolean or numeric "on" is
        // refused and changes nothing: it used to fall back to a substring
        // search for "true", so a garbage body un-muted the rig.
        postCmd("/api/haptics/mute", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const QJsonObject o = doc.isObject() ? doc.object() : QJsonObject();
            const QJsonValue ov = o.value("on");
            if (!ov.isBool() && !ov.isDouble())
            { errResp(res, "Body needs \"on\": true or false (nothing changed)."); return; }
            const bool on = ov.isBool() ? ov.toBool() : (ov.toDouble() != 0.0);
            MotionCommand cmd;
            if (o.contains("effect"))
            {
                const haptics::EffectInfo* info = haptics::findEffect(o.value("effect").toString().toStdString().c_str());
                if (!info) { errResp(res, "Unknown effect."); return; }
                cmd.type = MotionCommand::Type::HapticsMuteFx;
                cmd.intVal = static_cast<int>(info->id) | (on ? 0x100 : 0);
            }
            else
            {
                cmd.type = MotionCommand::Type::HapticsMute;
                cmd.intVal = on ? 1 : 0;
            }
            if (!m_motion->enqueueCommand(cmd)) { errResp(res, "Could not apply the mute."); return; }
            okResp(res);
        });

        // Direct telemetry (protocol 1.9): the rig's choice for the channel
        // sender's direct source (a faster feed it may have for the game).
        // Remembered in senderstate.json; the sender is asked whenever it
        // reports otherwise.
        postCmd("/api/telemetry/direct", [this, errResp](const httplib::Request& req, httplib::Response& res)
        {
            const QJsonDocument doc = QJsonDocument::fromJson(QByteArray::fromStdString(req.body));
            const QJsonObject o = doc.isObject() ? doc.object() : QJsonObject();
            const QJsonValue ov = o.value("on");
            if (!ov.isBool() && !ov.isDouble())
            { errResp(res, "Body needs \"on\": true or false (nothing changed)."); return; }
            const bool on = ov.isBool() ? ov.toBool() : (ov.toDouble() != 0.0);
            m_directWant.store(on ? 1 : 0);
            const bool saved = saveSenderState();
            LOG_INFO(strf("Telemetry: direct telemetry %s (the sender is asked whenever it reports otherwise).",
                          on ? "on" : "off"));
            serviceDirectTelemetry(true);
            res.set_content(std::string("{\"ok\":true,\"direct\":\"") + (on ? "on" : "off") + "\""
                + (saved ? "" : ",\"warning\":\"not remembered across a restart: senderstate.json could not be written\"")
                + "}", "application/json");
        });

        // GPIO panel LED self-test (no-op if the panel/mode has no LEDs).
        postCmd("/api/gpio/ledtest", [this, okResp, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_onLedTest) { errResp(res, "GPIO panel not active."); return; }
            m_onLedTest();
            okResp(res);
        });


        // ---- Commissioning test mode ----
        // The browser sends a compact spec (mode + axis selections + params);
        // the plan is built HERE with the CommissioningMode builders so amp
        // percentages, mixing weights, and note parsing have one C++
        // implementation (unit-tested), not a JS twin. The RT thread applies
        // its own entry rails (homed/PARKED/telemetry-quiet) when it picks
        // the plan up -- a 200 here means "queued", not "running"; poll
        // /api/test/status for the verdict.
        postCmd("/api/test/start", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
            if (!(m_loop && m_loop->isRunning()))
            { errResp(res, "Control loop not running -- initialize and start first."); return; }

            QJsonParseError pe;
            const QJsonDocument doc = QJsonDocument::fromJson(
                QByteArray(req.body.c_str(), (int)req.body.size()), &pe);
            if (pe.error != QJsonParseError::NoError || !doc.isObject())
            { errResp(res, "Invalid JSON body."); return; }
            const QJsonObject o = doc.object();

            // Axis metadata: kind + stroke from config, selection + cycle
            // roles (front/rear, left/right) from the request.
            CommissioningAxisMeta meta[MAX_DRIVES] = {};
            const int n = m_config
                ? std::min((int)m_config->drives.size(), (int)MAX_DRIVES) : 0;
            for (int i = 0; i < n; ++i)
            {
                const DriveConfig& dc = m_config->drives[i];
                meta[i].kind = (uint8_t)axisCaps(dc.axisType, dc.mode).commissioningKind;
                meta[i].halfStrokeMm = dc.strokeMm / 2.0;
            }
            for (const QJsonValue& v : o.value("axes").toArray())
            {
                const QJsonObject a = v.toObject();
                const int i = a.value("i").toInt(-1);
                if (i < 0 || i >= n) continue;
                meta[i].selected  = a.value("sel").toBool(false);
                meta[i].frontRear = (int8_t)a.value("fr").toInt(0);
                meta[i].leftRight = (int8_t)a.value("lr").toInt(0);
            }

            const std::string mode = o.value("mode").toString().toStdString();
            CommissioningPlan plan;
            int built = -1;
            if (mode == "cycle")
            {
                CommissioningCycleParams p;
                p.enPitch  = o.value("enPitch").toBool(true);
                p.enRoll   = o.value("enRoll").toBool(true);
                p.enHeave  = o.value("enHeave").toBool(true);
                p.enHoriz  = o.value("enHoriz").toBool(true);
                p.pitchPct = o.value("pitchPct").toDouble(30.0);
                p.rollPct  = o.value("rollPct").toDouble(30.0);
                p.heavePct = o.value("heavePct").toDouble(40.0);
                p.horizPct = o.value("horizPct").toDouble(30.0);
                p.freqHz   = o.value("freqHz").toDouble(0.2);
                p.cycles   = o.value("cycles").toInt(2);
                built = CommissioningMode::buildCycle(p, meta, n, plan);
            }
            else if (mode == "tone")
            {
                built = CommissioningMode::buildTone(
                    o.value("freqHz").toDouble(25.0),
                    o.value("pct").toDouble(2.0),
                    o.value("durationSec").toDouble(5.0), meta, n, plan);
            }
            else if (mode == "sweep")
            {
                built = CommissioningMode::buildSweep(
                    o.value("f0").toDouble(5.0),
                    o.value("f1").toDouble(50.0),
                    o.value("stepHz").toDouble(2.5),
                    o.value("dwellSec").toDouble(2.0),
                    o.value("pct").toDouble(2.0), meta, n, plan);
            }
            else if (mode == "song")
            {
                built = CommissioningMode::buildSong(
                    o.value("notes").toString().toStdString().c_str(),
                    o.value("beatSec").toDouble(0.24),
                    o.value("pct").toDouble(2.0), meta, n, plan);
            }
            else if (mode == "step")
            {
                built = CommissioningMode::buildStep(
                    o.value("pct").toDouble(5.0),
                    o.value("holdSec").toDouble(3.0), meta, n, plan);
            }
            else { errResp(res, "Unknown test mode."); return; }

            if (built < 0) { errResp(res, "Invalid test parameters (check note names)."); return; }
            if (built == 0)
            { errResp(res, "No testable axes selected (belts are not testable; "
                           "cycle needs front/rear + left/right roles)."); return; }
            if (!m_motion->requestCommissioningStart(plan))
            { errResp(res, "A test is already running."); return; }
            okResp(res);
        });

        postCmd("/api/test/stop", [this, okResp, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Motion controller not ready."); return; }
            m_motion->requestCommissioningStop();
            okResp(res);
        });

        svr.Get("/api/test/status", [this](const httplib::Request&, httplib::Response& res)
        {
            if (!m_motion)
            { res.set_content("{\"active\":false}", "application/json"); return; }
            const CommissioningStatus st = m_motion->getCommissioningStatus();
            std::string s = "{\"active\":" + jsonBool(st.active)
                + ",\"done\":"    + jsonBool(st.done)
                + ",\"aborted\":" + jsonBool(st.aborted)
                + ",\"phase\":"   + jsonStr(st.phase)
                + ",\"reason\":"  + jsonStr(st.reason)
                + ",\"title\":"   + jsonStr(st.title)
                + ",\"segIdx\":"      + std::to_string(st.segIdx)
                + ",\"numSegments\":" + std::to_string(st.numSegments)
                + ",\"progressPct\":" + strf("%.1f", st.progressPct)
                + ",\"results\":[";
            for (int r = 0; r < st.resultCount; ++r)
            {
                const CommissioningSegResult& sr = st.results[r];
                if (r) s += ",";
                s += "{\"label\":" + jsonStr(sr.label)
                   + ",\"kind\":"   + std::to_string((int)sr.kind)
                   + ",\"freqHz\":" + strf("%.2f", sr.freqHz) + ",\"axes\":[";
                bool first = true;
                for (int i = 0; i < MAX_DRIVES; ++i)
                {
                    const CommissioningAxisResult& ar = sr.axis[i];
                    if (!ar.tested) continue;
                    if (!first) s += ",";
                    first = false;
                    const double ratio = (ar.cmdAmpMm > 1e-6)
                        ? ar.actAmpMm / ar.cmdAmpMm : 0.0;
                    s += "{\"i\":" + std::to_string(i)
                       + ",\"cmdAmp\":"   + strf("%.3f", ar.cmdAmpMm)
                       + ",\"actAmp\":"   + strf("%.3f", ar.actAmpMm)
                       + ",\"ratio\":"    + strf("%.3f", ratio)
                       + ",\"phaseDeg\":" + strf("%.1f", ar.phaseDeg)
                       + ",\"ferrRms\":"  + strf("%.3f", ar.ferrRmsMm)
                       + ",\"ferrPeak\":" + strf("%.3f", ar.ferrPeakMm)
                       + ",\"trqRms\":"   + strf("%.1f", ar.trqRmsPct)
                       + ",\"derated\":"  + jsonBool(ar.derated);
                    if (sr.kind == 1)
                    {
                        s += ",\"osPct\":"    + strf("%.1f", ar.overshootPct)
                           + ",\"riseMs\":"   + strf("%.0f", ar.riseMs)
                           + ",\"settleMs\":" + strf("%.0f", ar.settleMs);
                    }
                    else
                    {
                        s += ",\"trqAmp\":" + strf("%.2f", ar.trqAmpPct);
                        // Load/inertia indicator: torque amplitude per unit of
                        // measured acceleration amplitude (% rated per m/s^2).
                        // Flat across a sweep = mass-dominated; a peak marks a
                        // resonance worth a drive-side notch.
                        const double wf = 2.0 * 3.14159265358979 * sr.freqHz;
                        const double accel = ar.actAmpMm / 1000.0 * wf * wf;
                        if (accel > 1e-6)
                            s += ",\"trqPerAcc\":" + strf("%.3f", ar.trqAmpPct / accel);
                    }
                    s += "}";
                }
                s += "]}";
            }
            s += "]}";
            res.set_content(s, "application/json");
        });


        // ---- User device presets: hand-crafted feels saved by name ----
        // devicepresets.json beside the configs. Authored state like the
        // car cache: never merged into rig.json, ferried by the installer
        // and updater, survives everything. Applying one is a web-side
        // act (it fills the axis's device object; Save persists).
        svr.Get("/api/devpresets", [this](const httplib::Request&, httplib::Response& res)
        {
            const std::string path = siblingFile(m_configPath, "devicepresets.json");
            std::ifstream f(path, std::ios::binary);
            if (!f) { res.set_content("{\"presets\":{}}", "application/json"); return; }
            std::stringstream ss; ss << f.rdbuf();
            res.set_content(ss.str(), "application/json");
        });
        postCmd("/api/devpresets", [this, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (m_configPath.empty()) { errResp(res, "No config path configured."); return; }
            QJsonParseError pe;
            const QJsonDocument doc = QJsonDocument::fromJson(
                QByteArray(req.body.c_str(), (int)req.body.size()), &pe);
            if (pe.error != QJsonParseError::NoError || !doc.isObject())
            { errResp(res, "Invalid JSON."); return; }
            const QString name = doc.object().value("name").toString().trimmed();
            const QJsonValue dev = doc.object().value("device");
            const bool remove = doc.object().value("remove").toBool(false);
            if (name.isEmpty() || name.size() > 64)
            { errResp(res, "Preset name must be 1..64 characters."); return; }
            if (!remove && !dev.isObject())
            { errResp(res, "Missing device object."); return; }

            const std::string path = siblingFile(m_configPath, "devicepresets.json");
            QJsonObject root, presets;
            {
                // A file that is there but cannot be read (cut short, a hand
                // edit gone wrong) is refused, never taken as empty: the save
                // would write this one preset over all the others.
                std::string text;
                if (readWholeFile(path, text))
                {
                    QJsonParseError pe{};
                    const QJsonDocument d0 = QJsonDocument::fromJson(QByteArray::fromStdString(text), &pe);
                    if (!d0.isObject())
                    { errResp(res, "devicepresets.json cannot be read (" + pe.errorString().toStdString()
                                   + "): fix or move the file; nothing was written."); return; }
                    root = d0.object();
                }
            }
            presets = root.value("presets").toObject();
            if (remove) presets.remove(name); else presets[name] = dev.toObject();
            root["presets"] = presets;
            if (!writeFileAtomic(path, QJsonDocument(root).toJson(QJsonDocument::Indented)))
            { errResp(res, "Save failed: devicepresets.json could not be written (nothing changed)."); return; }
            res.set_content("{\"ok\":true}", "application/json");
        });

        // ---- Button bindings - save (hot-applies, no restart) and
        // the capture flow for the web wizard. The bindable-command set is
        // enforced server-side in Config::validateButtonsBody; a crafted POST
        // cannot bind restart/shutdown/estop-release.
        postCmd("/api/buttons", [this, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (m_configPath.empty()) { errResp(res, "No config path configured."); return; }
            auto errs = Config::validateButtonsBody(req.body);
            if (!errs.empty())
            {
                std::string m; for (auto& e : errs) m += (m.empty() ? "" : "; ") + e;
                errResp(res, m);
                return;
            }
            const std::string path = siblingFile(m_configPath, "buttons.json");
            if (!writeFileAtomic(path, QByteArray::fromStdString(req.body)))
            { errResp(res, "Save failed: buttons.json could not be written (nothing changed)."); return; }
            if (m_buttonHooks.bindingsChanged) m_buttonHooks.bindingsChanged();
            LOG_INFO("WebServer: buttons.json updated via web - hot-applied.");
            res.set_content("{\"ok\":true,\"hotApplied\":true}", "application/json");
        });

        postCmd("/api/buttons/listen", [this, okResp, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_buttonHooks.armCapture) { errResp(res, "No button-capture backend on this host."); return; }
            if (!m_buttonHooks.armCapture()) { errResp(res, "Capture backend refused (busy?)."); return; }
            okResp(res);
        });

        svr.Get("/api/buttons/capture", [this](const httplib::Request&, httplib::Response& res)
        {
            res.set_content(m_buttonHooks.pollCapture ? m_buttonHooks.pollCapture()
                                                      : "{\"captured\":false,\"backend\":\"none\"}",
                            "application/json");
        });

        // Soft stats reset: re-baseline the per-axis tuning metrics (peak commanded
        // accel, Amax clip rate, relative-braking binds, peak following-error) as a
        // matched set WITHOUT dropping drives out of OP. Used while tuning Amax live.
        postCmd("/api/resetstats", [this, okResp, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_loop) { errResp(res, "Components not ready."); return; }
            m_loop->requestStatsReset();
            // The haptic tile peaks go with the drive peaks; asked for
            // directly as well so the idle clock (loop stopped) honours it.
            if (m_motion) m_motion->requestHapticPeakReset();
            okResp(res);
        });

        // The Lateral tile's relearn: its straight-line baseline (slip-speed
        // path) starts over.
        postCmd("/api/haptics/relearn", [this, okResp, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Components not ready."); return; }
            m_motion->requestLatRelearn();
            okResp(res);
        });

        // The Wheels tile's fresh tyres: flat spots and hot discs gone
        // (a restart from the grid in the same car keeps them otherwise).
        postCmd("/api/haptics/fresh-tyres", [this, okResp, errResp](const httplib::Request&, httplib::Response& res)
        {
            if (!m_motion) { errResp(res, "Components not ready."); return; }
            m_motion->requestFreshTyres();
            okResp(res);
        });

        // Telemetry recording: body {"on": true|false}. Every datagram as it
        // arrives, to a file (TelemetryRecorder.h: the RT receive path only
        // hands it a copy). Linux: ~/nullcat-recordings (outside the
        // versioned install, so an update keeps them); else beside the config.
        postCmd("/api/record", [this, okResp, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!m_telemetry) { errResp(res, "Components not ready."); return; }
            const QJsonObject body = QJsonDocument::fromJson(QByteArray::fromStdString(req.body)).object();
            if (!body.value("on").toBool(false)) { m_telemetry->recorder().stop(); LOG_INFO("Recording stopped."); okResp(res); return; }
            std::string dir;
#ifndef _WIN32
            if (const char* home = std::getenv("HOME")) dir = std::string(home) + "/nullcat-recordings";
#endif
            if (dir.empty())
                dir = (std::filesystem::path(m_configPath.empty() ? std::string(".") : m_configPath).parent_path() / "recordings").string();
            std::string why;
            if (!m_telemetry->recorder().start(dir, why)) { errResp(res, "Recording not started: " + why); return; }
            LOG_INFO("Recording telemetry to " + dir + "/" + m_telemetry->recorder().status().file + ".");
            okResp(res);
        });

        // Graceful shutdown - watchdog will NOT relaunch (exit code 0)
        // Power OFF the machine (clean OS shutdown). On Linux the non-root service
        // calls `systemctl poweroff` via a NOPASSWD sudoers rule (see
        // pi/nullcat-poweroff.sudoers). Detached + delayed so the HTTP response
        // flushes first. On Windows this just exits the app (no poweroff).
        // Destructive endpoints carry one extra gate: the CLIENT address must
        // be private (loopback/LAN). Even a Host-allowlisted request from a
        // non-private source cannot power off or restart the controller.
        auto privateClientOnly = [](const httplib::Request& req, httplib::Response& res) -> bool
        {
            if (WebServer::isPrivateClientAddr(req.remote_addr)) return true;
            res.status = 403;
            res.set_content("{\"ok\":false,\"error\":\"local network clients only\"}",
                            "application/json");
            return false;
        };
        postCmd("/api/shutdown", [this, privateClientOnly](const httplib::Request& req, httplib::Response& res)
        {
            if (!privateClientOnly(req, res)) return;
            res.set_content("{\"ok\":true,\"status\":\"powering off\"}", "application/json");
#ifdef __linux__
            LOG_INFO("WebServer: shutdown requested via web UI - powering off.");
            std::thread([] {
                std::this_thread::sleep_for(std::chrono::milliseconds(600));
                if (std::system("sudo -n systemctl poweroff") != 0)
                    (void)std::system("sudo -n poweroff");
            }).detach();
#else
            if (m_onExitRequested) m_onExitRequested(0);
#endif
        });

        // Restart - watchdog WILL relaunch after 500ms (exit code 2)
        postCmd("/api/restart", [this, privateClientOnly](const httplib::Request& req, httplib::Response& res)
        {
            if (!privateClientOnly(req, res)) return;
            res.set_content("{\"ok\":true}", "application/json");
            if (m_onExitRequested) m_onExitRequested(2);
        });

        // Pi click-updater. Never bindable; private clients only; refused
        // outright while the bus or loop is up (park, stop, de-init first).
        // The BROWSER does the is-there-a-newer-release check itself
        // (GitHub's API is CORS-friendly); this endpoint only launches the
        // systemd unit that performs the update. Progress is observed the
        // blunt honest way: the service restarts under the updater and
        // /api/meta answers with the new version when it is done.
        postCmd("/api/update/start", [this, privateClientOnly, errResp](const httplib::Request& req, httplib::Response& res)
        {
            if (!privateClientOnly(req, res)) return;
            if (!m_onUpdateStart)
            { errResp(res, "Updates are not supported on this build (Windows updates ship as a release zip)."); return; }
            if (m_master && m_master->isOperational())
            { errResp(res, "Stop EtherCAT before updating."); return; }
            if (m_loop && m_loop->isRunning())
            { errResp(res, "Stop the control loop before updating."); return; }
            QJsonParseError pe;
            const QJsonDocument doc = QJsonDocument::fromJson(
                QByteArray(req.body.c_str(), (int)req.body.size()), &pe);
            const std::string version =
                (pe.error == QJsonParseError::NoError && doc.isObject())
                ? doc.object().value("version").toString().toStdString() : "";
            static const std::regex kVer("^[0-9]+\\.[0-9]+\\.[0-9]+$");
            if (!std::regex_match(version, kVer))
            { errResp(res, "Bad or missing version."); return; }
            const std::string err = m_onUpdateStart(version);
            if (!err.empty()) { errResp(res, err.c_str()); return; }
            res.set_content("{\"ok\":true}", "application/json");
        });

        // ---- WebSocket: 10Hz state push ----
        // The handler runs for the lifetime of each client connection.
        // We push JSON at 10Hz; client messages are not expected.
        svr.WebSocket("/ws",
            [this](const httplib::Request&, httplib::ws::WebSocket& ws)
            {
                while (ws.is_open() && m_running.load())
                {
                    ws.send(buildStatusJson());
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
            });

        // THE pre-routing handler. httplib's set_pre_routing_handler REPLACES
        // (last registration wins, no chaining), so every pre-route check
        // must live in this one lambda - a second registration elsewhere
        // silently disables the first (the auth gate shipped dead that way
        // once; TestHttpContract now pins both checks).
        //
        // 1. Host-header allowlist, fail-closed BEFORE any route (including
        //    the static mount): the DNS-rebinding defense. A rebinding page's
        //    request carries its own hostname in Host, which never matches
        //    this machine.
        // 2. Optional web auth (host.json webAuthToken; empty = off): every
        //    /api/* request must carry the token; the static page stays
        //    reachable so the password prompt can render. Constant-time
        //    compare; boot-time config like the other host settings.
        svr.set_pre_routing_handler(
            [this](const httplib::Request& req, httplib::Response& res) -> httplib::Server::HandlerResponse
            {
                if (!hostAllowed(req.get_header_value("Host")))
                {
                    res.status = 421;   // Misdirected Request
                    res.set_content("{\"ok\":false,\"error\":\"Host not allowed\"}",
                                    "application/json");
                    return httplib::Server::HandlerResponse::Handled;
                }

                if (m_config && !m_config->webAuthToken.empty()
                    && req.path.rfind("/api/", 0) == 0)
                {
                    const std::string& want = m_config->webAuthToken;
                    const std::string  got  = req.get_header_value("X-Nullcat-Auth");
                    unsigned char acc = (got.size() == want.size()) ? 0 : 1;
                    for (size_t i = 0; i < got.size() && i < want.size(); ++i)
                        acc |= static_cast<unsigned char>(got[i] ^ want[i]);
                    if (acc != 0)
                    {
                        res.status = 401;
                        res.set_content("{\"ok\":false,\"error\":\"auth required\"}",
                                        "application/json");
                        return httplib::Server::HandlerResponse::Handled;
                    }
                }

                return httplib::Server::HandlerResponse::Unhandled;
            });

        // Retry binding in case the port is still held from a previous crash.
        // Windows holds TCP ports in TIME_WAIT for ~30s after an unclean close.
        bool bound = false;
        for (int attempt = 0; attempt < 5 && m_running.load(); ++attempt)
        {
            if (attempt > 0)
            {
                LOG_WARNING(strf("WebServer: Port %d busy, retrying in 2s... (%d/5)",
                    m_port, attempt + 1));
                std::this_thread::sleep_for(std::chrono::seconds(2));
            }
            if (svr.bind_to_port(m_bindAddr.c_str(), m_port))
            {
                bound = true;
                break;
            }
        }

        if (!bound)
        {
            LOG_ERROR(strf("WebServer: Failed to bind to %s:%d after 5 attempts.",
                m_bindAddr.c_str(), m_port));
            m_svr.store(nullptr);
            m_running.store(false);
            return;
        }

        LOG_INFO(strf("WebServer: Listening on http://%s:%d", m_bindAddr.c_str(), m_port));

        svr.listen_after_bind();

        m_svr.store(nullptr);
        m_running.store(false);
        LOG_INFO("WebServer: Stopped.");
    });

    return true;
}

// One sample of the published status into the sticky per-sim record, and
// the profile auto-switch: when the stream names a car or game with a
// binding, that profile is loaded (once per identity change).
void WebServer::sampleEffectStatus()
{
    if (!m_motion) return;
    const MotionStatus ms = m_motion->getMotionStatus();
    bool live = false;
    std::string game, car, carId;
    TelemetryData td{};
    if (m_telemetry)
    {
        td    = m_telemetry->getLatestData(/*wait=*/true);
        live  = td.ncxFresh;
        game  = td.game;
        car   = td.car;
        carId = td.carId;
    }
    const int64_t nowMs = static_cast<int64_t>(std::time(nullptr)) * 1000;
    m_effectStatus.observe(game, ms.ncxHave, ms.hapticsFxLevel, ms.hapticsFiredBy, live, nowMs);

    if (live && (!car.empty() || !game.empty()))
    {
        const std::string ident = car + "|" + carId + "|" + game;
        if (ident != m_lastIdentity)
        {
            m_lastIdentity = ident;
            LOG_INFO(strf("Haptics: the sim names car '%s'%s%s%s in game '%s'.", car.c_str(),
                          carId.empty() ? "" : " (id '", carId.c_str(), carId.empty() ? "" : "')", game.c_str()));
            const std::string want = m_profiles.profileFor(car, game);
            if (!want.empty() && want != m_profiles.active())
            {
                std::string err;
                if (loadProfile(want, err))
                    LOG_INFO(strf("Haptics: profile '%s' loaded for %s%s%s.", want.c_str(),
                                  car.empty() ? "" : car.c_str(), (!car.empty() && !game.empty()) ? " / " : "",
                                  game.empty() ? "" : game.c_str()));
                else
                    LOG_WARNING(strf("Haptics: profile '%s' could not be loaded: %s", want.c_str(), err.c_str()));
            }
            // Then the car table: a profile bound to THIS CAR is the user's
            // word on it and wins; a game-bound profile set the rig up and
            // the car's entry goes on top of it.
            const bool carBound = !car.empty() && m_profiles.bindings().count(HapticsProfiles::carKey(car)) > 0;
            carIdentity(game, car, carId, !carBound && followCarEnabled());
        }
        // What the sender says about a car on the defaults (it can come a
        // line after the name): its engine and type of car, once.
        if (!(car.empty() && carId.empty())) senderCarFacts(td);
    }
    else if (!live)
        m_lastIdentity.clear();   // a returning stream looks its profile up again
}

// A car the table has no entry for, on the defaults (follow car put it
// there, nothing has replaced them since): what its sender says about it
// goes on top, once per car and remembered across a restart. The engine
// (cylinders, layout, litres, turbo, the limiter's cut rate: protocol
// 1.11 eng*) into the engine tile; the type of car (carType) as its
// starting point. An entry, the table's or yours, always wins: a car with
// one is never on the defaults. Status thread.
void WebServer::senderCarFacts(const TelemetryData& td)
{
    CarState st;
    { std::lock_guard<std::mutex> lk(m_carMx); st = m_carState; }
    if (!st.defaults || !st.match.source.empty() || (st.described && st.typed)) return;
    if (st.game != td.game || st.car != td.car || st.carId != td.carId) return;   // not the car on the defaults
    const std::string& who = st.car.empty() ? st.carId : st.car;
    bool described = st.described, typed = st.typed;
    std::string typeName;   // the starting point applied here, for the row
    if (!described)
    {
        const QJsonObject eng = CarTable::engineFromSender(td.ncyHave, td.ncy);
        if (!eng.isEmpty())
        {
            std::string err;
            bool changed = false;
            bool ok = false;
            {
                std::lock_guard<std::mutex> io(m_profilesIo);
                ok = applyHapticsObjectLocked(eng, err, &changed);
            }
            if (ok)
            {
                if (changed) m_carGen.fetch_add(1);
                described = true;
                const QJsonObject e = eng.value(haptics::effectInfo(haptics::Effect::Engine).key).toObject();
                static const char* const kLayout[] = { "inline", "V", "flat", "rotary", "two-stroke", "electric" };
                const int lay = e.contains("layout") ? e.value("layout").toInt() : -1;
                LOG_INFO(strf("Haptics: the sim describes the engine of %s: %s%s%s%s%s, on its engine tile.", who.c_str(),
                              e.contains("cylinders") ? (std::to_string(e.value("cylinders").toInt()) + " cylinders").c_str() : "",
                              (lay >= 0 && lay < 6) ? (std::string(" ") + kLayout[lay]).c_str() : "",
                              e.contains("litres") ? strf(" %.1f litres", e.value("litres").toDouble()).c_str() : "",
                              e.contains("turbo") ? (e.value("turbo").toDouble() > 0.5 ? " turbo" : " no turbo") : "",
                              e.contains("limHz") ? strf(", limiter %d hz", e.value("limHz").toInt()).c_str() : ""));
            }
            else
                LOG_WARNING(strf("Haptics: the sim's engine description of %s could not be applied: %s", who.c_str(), err.c_str()));
        }
    }
    if (!typed && td.ncyHave[NcxTok::CarType])
    {
        typed = true;   // said once: a type it cannot match is not asked about again
        const std::string name = CarTable::startingPointForCarType(td.ncy[NcxTok::CarType]);
        std::string err;
        if (name.empty())
            LOG_INFO(strf("Haptics: the sim's type of car for %s (%.0f) names no starting point.", who.c_str(), td.ncy[NcxTok::CarType]));
        else if (applyPreset(name, err))
        {
            typeName = name;
            LOG_INFO(strf("Haptics: starting point '%s' applied for %s (the sim's type of car).", name.c_str(), who.c_str()));
        }
        else
            LOG_WARNING(strf("Haptics: starting point '%s' for %s could not be applied: %s", name.c_str(), who.c_str(), err.c_str()));
    }
    if (described == st.described && typed == st.typed) return;
    CarMemory mem; bool remember = false;
    {
        std::lock_guard<std::mutex> lk(m_carMx);
        const std::string ident = m_carState.game + "|" + m_carState.car + "|" + m_carState.carId;
        if (ident != st.game + "|" + st.car + "|" + st.carId) return;   // another car meanwhile: its own facts
        m_carState.described = described;
        m_carState.typed     = typed;
        if (!typeName.empty()) { m_carState.type = typeName; m_carState.typeFrom = "game"; }
        if (m_carMem.ident == ident)
        {
            m_carMem.described = described; m_carMem.typed = typed;
            if (!typeName.empty()) { m_carMem.type = typeName; m_carMem.typeFrom = "game"; }
            remember = true;
        }
        mem = m_carMem;
    }
    if (remember) saveCarMemory(mem);
}

void WebServer::setCarType(const std::string& type, const std::string& from)
{
    CarMemory mem; bool remember = false;
    {
        std::lock_guard<std::mutex> lk(m_carMx);
        // The tiles' type, with a car named or not: the remembered car's
        // too (the car named, when one is: carIdentity remembers no other).
        m_carState.type = type; m_carState.typeFrom = from;
        if (!m_carMem.ident.empty() && (m_carMem.type != type || m_carMem.typeFrom != from))
        {
            m_carMem.type = type; m_carMem.typeFrom = from;
            remember = true;
        }
        mem = m_carMem;
    }
    if (remember) saveCarMemory(mem);
}

// The table entry for what the sim names: by the stable id when the
// plugin sends one, else by the shown name (an older plugin, or a game
// whose id is its name); yours before a shipped one (CarTable::findCar).
CarTable::Match WebServer::findCar(const std::string& game, const std::string& car, const std::string& carId) const
{
    return m_cars.findCar(game, car, carId);
}

// Where an entry saved for this car is filed: under the id when there is
// one, so it matches the shipped keys and survives a display-name change.
std::string WebServer::carKeyFor(const std::string& game, const std::string& car, const std::string& carId) const
{
    return m_cars.keyFor(game, carId.empty() ? car : carId);
}

// A new car (or game) from the stream: look its entry up for the strip to
// show, and when the strip follows the car, apply it; a car with no entry
// gets the defaults for those tiles instead of keeping the last car's.
void WebServer::carIdentity(const std::string& game, const std::string& car, const std::string& carId, bool mayApply)
{
    CarTable::Match m = findCar(game, car, carId);
    const std::string ident = game + "|" + car + "|" + carId;
    bool applied = false, defaults = false, described = false, typed = false;
    std::string type, typeFrom;         // the starting point in force (under the lock below)
    const int gen0 = m_carGen.load();   // a pull or load from the page meanwhile has the last word (below)
    int bumps = 0;                      // ...this call's own rewrites of the set
    CarMemory mem;
    { std::lock_guard<std::mutex> lk(m_carMx); mem = m_carMem; }
    std::string acted;                  // the identity the table acted on (or remembers), "" = none
    if (ident == mem.ident)
    {
        // The same car, back after a dropout or a restart: the tiles
        // already carry what they carried (the entry or the defaults, the
        // sender's engine and type on top, or the user's edits since), and
        // the row reads as it did.
        applied   = mem.applied;
        defaults  = mem.defaults;
        described = mem.described;
        typed     = mem.typed;
        acted     = ident;
    }
    else if (mayApply && !m.source.empty())
    {
        std::string err;
        bool moved = false;
        applied = applyCarEntry(m, err, &moved);
        if (applied)
        {
            if (moved) ++bumps;   // only a write bumps the generation: count what this call bumped
            acted = ident;
            LOG_INFO(strf("Haptics: car preset '%s' (%s%s) applied for %s.", m.key.c_str(), m.source.c_str(),
                          m.nearMatch ? ", near match" : "", car.c_str()));
        }
        else
            LOG_WARNING(strf("Haptics: car preset '%s' could not be applied: %s", m.key.c_str(), err.c_str()));
    }
    else if (mayApply && !(car.empty() && carId.empty()) && m_cars.anyEntries())
    {
        // A car the table has no entry for, in any game (one it covers or
        // one it has nothing for, as BeamNG): the engine, limiter,
        // driveline, ABS and TC go back to their defaults, so this car
        // never plays the last one's engine, gearbox or ABS (an Assetto
        // Corsa car without ABS left a BeamNG car's ABS off). The strip
        // tints them to say so. A missing table keeps the user's own
        // settings.
        std::string err;
        const std::string& who = car.empty() ? carId : car;
        bool moved = false;
        defaults = applyCarDefaults(err, &moved);
        if (defaults)
        {
            if (moved) ++bumps;   // tiles already on the defaults (the last car on them too): no write, no bump
            acted = ident;
            LOG_INFO(strf("Haptics: no car table entry for %s: its car settings are on the defaults.", who.c_str()));
        }
        else
            LOG_WARNING(strf("Haptics: the car defaults could not be applied for %s: %s", who.c_str(), err.c_str()));
    }
    // else: a car the table did not act on (follow car off, no table):
    // nothing to remember.
    bool remember = false;
    {
        std::lock_guard<std::mutex> lk(m_carMx);
        m_carState.match    = m;
        m_carState.car      = car;
        m_carState.carId    = carId;
        m_carState.game     = game;
        // A pull, a starting point or a profile load from the page that landed
        // while this applied set its own flags: they stand.
        if (m_carGen.load() == gen0 + bumps)
        {
            m_carState.applied  = applied;
            m_carState.defaults = defaults;
        }
        m_carState.described = described;
        m_carState.typed     = typed;
        // The starting point in force stays on the tiles through a car
        // change (an entry and the defaults set the car's own settings,
        // never its), read here so one applied or cleared from the page
        // meanwhile stands; after a restart, the remembered car's. One the
        // game gave is the last car's now; the new car's sender may give
        // its own (senderCarFacts).
        type = m_carState.type; typeFrom = m_carState.typeFrom;
        if (type.empty() && !m_carMem.ident.empty()) { type = m_carMem.type; typeFrom = m_carMem.typeFrom; }
        if (ident != mem.ident && !(car.empty() && carId.empty()) && typeFrom == "game") typeFrom = "last car";
        m_carState.type      = type;
        m_carState.typeFrom  = typeFrom;
        // A line that names the game but no car yet (the first line after
        // a start can) is no car to remember or forget: the memory stands,
        // so the real car's line that follows still reads as the same car
        // and its hand tuning is not overwritten by its entry again.
        if (!(car.empty() && carId.empty()))
        {
            mem.ident     = acted;
            mem.applied   = acted.empty() ? false : m_carState.applied;
            mem.defaults  = acted.empty() ? false : m_carState.defaults;
            mem.described = acted.empty() ? false : described;
            mem.typed     = acted.empty() ? false : typed;
            mem.type      = acted.empty() ? std::string() : type;
            mem.typeFrom  = acted.empty() ? std::string() : typeFrom;
            remember = (mem.ident != m_carMem.ident || mem.applied != m_carMem.applied || mem.defaults != m_carMem.defaults
                        || mem.described != m_carMem.described || mem.typed != m_carMem.typed
                        || mem.type != m_carMem.type || mem.typeFrom != m_carMem.typeFrom);
            m_carMem = mem;
        }
    }
    if (remember) saveCarMemory(mem);
}

void WebServer::setCarFlags(bool applied, bool defaults)
{
    CarMemory mem; bool remember = false;
    {
        std::lock_guard<std::mutex> lk(m_carMx);
        m_carState.applied  = applied;
        m_carState.defaults = defaults;
        const std::string ident = m_carState.game + "|" + m_carState.car + "|" + m_carState.carId;
        if (!m_carMem.ident.empty() && ident == m_carMem.ident
            && (m_carMem.applied != applied || m_carMem.defaults != defaults))
        {
            m_carMem.applied  = applied;
            m_carMem.defaults = defaults;
            remember = true;
        }
        mem = m_carMem;
    }
    if (remember) saveCarMemory(mem);
}

// carstate.json beside the rig config: {"ident","applied","defaults"}.
// An older build kept only the defaults' car in cardefaults.txt (one
// line): read as the memory of a car on the defaults when there is no
// carstate.json yet, and replaced by it on the first write.
void WebServer::loadCarMemory()
{
    CarMemory mem;
    std::string text;
    if (readWholeFile(siblingFile(m_configPath, "carstate.json"), text))
    {
        const QJsonObject o = QJsonDocument::fromJson(QByteArray::fromStdString(text)).object();
        mem.ident    = o.value("ident").toString().toStdString();
        mem.applied  = o.value("applied").toBool(false);
        mem.defaults  = o.value("defaults").toBool(false);
        mem.described = o.value("described").toBool(false);
        mem.typed     = o.value("typed").toBool(false);
        mem.type      = o.value("type").toString().toStdString();
        mem.typeFrom  = o.value("typeFrom").toString().toStdString();
    }
    else
    {
        std::ifstream f(siblingFile(m_configPath, "cardefaults.txt"));
        if (f) std::getline(f, mem.ident);
        mem.defaults = !mem.ident.empty();
    }
    if (mem.ident.empty()) { mem.applied = false; mem.defaults = false; mem.described = false; mem.typed = false; }
    std::lock_guard<std::mutex> lk(m_carMx);
    m_carMem = mem;
}

// senderstate.json beside the rig config: {"direct": "on" | "off"}.
// Absent = left to the sender.
void WebServer::loadSenderState()
{
    std::string text;
    if (!readWholeFile(siblingFile(m_configPath, "senderstate.json"), text)) return;
    const QJsonObject o = QJsonDocument::fromJson(QByteArray::fromStdString(text)).object();
    const QString d = o.value("direct").toString();
    if (!d.isEmpty() && d != "on" && d != "off")
        LOG_WARNING("Telemetry: senderstate.json has a direct value that is neither on nor off; left to the sender.");
    m_directWant.store(d == "on" ? 1 : d == "off" ? 0 : -1);
}

bool WebServer::saveSenderState()
{
    if (m_configPath.empty()) return false;
    static std::mutex saveMx;   // request threads: one writer at a time
    std::lock_guard<std::mutex> sl(saveMx);
    const int want = m_directWant.load();
    QJsonObject o;
    if (want >= 0) o["direct"] = want == 1 ? "on" : "off";
    o["_help"] = "nullCAT: whether the rig asks the sim's sender for its direct telemetry (a faster feed it may have "
                 "for the game), set from the Haptics strip. Machine state, not configuration: safe to delete (the "
                 "sender then decides), never edited by hand.";
    if (writeFileAtomic(siblingFile(m_configPath, "senderstate.json"), QJsonDocument(o).toJson(QJsonDocument::Indented)))
        return true;
    LOG_WARNING("Telemetry: could not remember the direct telemetry choice (senderstate.json).");
    return false;
}

// Ask the channel sender for what the rig wants, when it reports otherwise:
// at most once a second (now: at once, a fresh choice). Only a sender that
// says what it does is asked (an older one never hears a line it does not
// know), and one with no direct source for the game is left alone.
void WebServer::serviceDirectTelemetry(bool now)
{
    const int want = m_directWant.load();
    if (want < 0 || !m_telemetry || !m_telemetry->hasRecentNcx()) return;
    const char said = m_telemetry->channelSenderDirect();
    if (said != 'y' && said != 'n') return;
    if ((said == 'y') == (want == 1)) return;
    const int64_t t = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!now && t - m_directAskedMs.load() < 1000) return;
    m_directAskedMs.store(t);
    m_telemetry->sendToChannelSender(want == 1 ? "NULLCATC,direct=on\n" : "NULLCATC,direct=off\n");
}

void WebServer::saveCarMemory(const CarMemory&)
{
    if (m_configPath.empty()) return;
    // Called from the status thread (a new car) and from request threads
    // (the row's flags), outside m_carMx: one writer at a time, and each
    // writes the memory as it is at that moment, so an older snapshot can
    // never land after a newer one.
    static std::mutex saveMx;
    std::lock_guard<std::mutex> sl(saveMx);
    CarMemory mem;
    { std::lock_guard<std::mutex> lk(m_carMx); mem = m_carMem; }
    QJsonObject o;
    o["ident"]    = QString::fromStdString(mem.ident);
    o["applied"]  = mem.applied;
    o["defaults"] = mem.defaults;
    o["described"] = mem.described;
    o["typed"]     = mem.typed;
    o["type"]      = QString::fromStdString(mem.type);
    o["typeFrom"]  = QString::fromStdString(mem.typeFrom);
    o["_help"]    = "nullCAT: the car the car table last acted on by itself (game|car|id), and whether its tiles carry "
                    "its entry or the defaults, so the same car after a restart keeps its tiles as they are. Machine "
                    "state, not configuration: safe to delete, never edited by hand.";
    const std::string path = siblingFile(m_configPath, "carstate.json");
    if (!writeFileAtomic(path, QJsonDocument(o).toJson(QJsonDocument::Indented)))
    { LOG_WARNING("Haptics: could not remember the car the table acted on (carstate.json)."); return; }
    std::error_code ec3;
    std::filesystem::remove(siblingFile(m_configPath, "cardefaults.txt"), ec3);   // the older memory, superseded
}

// The follow switch lives in rig.json's haptics object (saved from the
// strip, applied live like the rest of it); read it from the file so a
// save from the web is honoured on the next car without a restart.
bool WebServer::followCarEnabled() const
{
    if (m_configPath.empty()) return false;
    Config cfg;
    std::lock_guard<std::mutex> lk(m_profilesIo);   // not under m_carMx: the callers hold neither
    if (!cfg.load(m_configPath)) return false;
    return cfg.get().hapticsFollowCar;
}

bool WebServer::applyCarEntry(const CarTable::Match& m, std::string& err, bool* changedOut)
{
    if (changedOut) *changedOut = false;
    if (m.source.empty()) { err = "no entry"; return false; }
    std::lock_guard<std::mutex> lk(m_profilesIo);
    bool changed = false;
    if (!applyHapticsObjectLocked(CarTable::toHapticsObject(m.entry), err, &changed)) return false;
    if (changed) m_carGen.fetch_add(1);
    if (changedOut) *changedOut = changed;
    return true;
}

// The car-owned settings back to a generic car's (a fresh install's, each
// tile at the table's typical strength), applied and saved the way an
// entry is (only those keys move).
bool WebServer::applyCarDefaults(std::string& err, bool* changedOut)
{
    if (changedOut) *changedOut = false;
    std::lock_guard<std::mutex> lk(m_profilesIo);
    bool changed = false;
    if (!applyHapticsObjectLocked(CarTable::defaultHapticsObject(), err, &changed)) return false;
    if (changed) m_carGen.fetch_add(1);
    if (changedOut) *changedOut = changed;
    return true;
}

// A starting point over the live set, applied and saved the way a car
// entry is. It names only its own settings (HapticsPresets drops routes,
// the rig's keys and the car's), so everything else stays as it was.
bool WebServer::applyPreset(const std::string& name, std::string& err)
{
    const HapticsPresets::Preset p = m_presets.get(name);
    if (p.name.empty()) { err = "no starting point called '" + name + "'"; return false; }
    std::lock_guard<std::mutex> lk(m_profilesIo);
    bool changed = false;
    if (!applyHapticsObjectLocked(p.haptics, err, &changed)) return false;
    if (changed) m_carGen.fetch_add(1);
    return true;
}

// Merge a haptics object (a whole profile, or a car entry's five tiles)
// over the live set: into rig.json (the working copy), then staged live.
// Serialised with saves from the web by m_profilesIo, held by the caller.
// changed (optional): whether the set moved. One that changes nothing is
// not written or staged, and its caller leaves the apply generation where
// it is: a re-apply of the same car or starting point used to move it and
// refuse another page's save (409) for nothing.
bool WebServer::applyHapticsObjectLocked(const QJsonObject& h, std::string& err, bool* changed)
{
    if (changed) *changed = false;
    if (m_configPath.empty()) { err = "no config path"; return false; }
    // The set as written (no clamp): it is saved back, and a clamped value
    // must never reach the file. What runs is a clamped copy.
    Config cfg;
    if (!cfg.load(m_configPath, /*forRun=*/false)) { err = "cannot read the config: " + cfg.lastError(); return false; }
    const QJsonObject before = Config::writeHapticsObject(cfg.get());
    Config::readHapticsObject(h, cfg.get());
    if (Config::writeHapticsObject(cfg.get()) == before) return true;
    if (changed) *changed = true;
    AppConfig run = cfg.get();
    std::vector<std::string> clamped;
    Config::clampHaptics(run, clamped);
    const auto errs = run.validate();
    if (!errs.empty()) { err = "fails validation: " + errs.front(); return false; }
    if (!cfg.saveRig(m_configPath)) { err = "cannot write rig.json"; return false; }
    m_rigKnownMtime.store(fileMtime(siblingFile(m_configPath, "rig.json")));
    if (m_motion) m_motion->stageHaptics(run);
    return true;
}

// Copy a profile over the live haptics set. The follow-car switch is the
// rig's, not the profile's: a profile never flips it.
bool WebServer::loadProfile(const std::string& name, std::string& err)
{
    if (m_configPath.empty()) { err = "no config path"; return false; }
    if (!m_profiles.has(name)) { err = "unknown profile"; return false; }
    std::lock_guard<std::mutex> lk(m_profilesIo);
    QJsonObject h = m_profiles.get(name);
    h.remove("followCar");
    bool changed = false;
    if (!applyHapticsObjectLocked(h, err, &changed)) { err = "profile " + err; return false; }
    // A rewrite of the live set like the others: the generation moves, so
    // a page with a stale copy cannot save it over the profile.
    if (changed) m_carGen.fetch_add(1);
    m_profiles.setActive(name);
    m_profiles.save(m_configPath);
    // The profile's whole set replaces the tiles, the car-owned ones
    // included: they carry neither the car's entry nor the defaults now,
    // nor a starting point.
    setCarFlags(false, false);
    setCarType("", "");
    return true;
}

// Snapshot the SAVED haptics set under a name.
bool WebServer::snapshotProfile(const std::string& name, std::string& err)
{
    if (m_configPath.empty()) { err = "no config path"; return false; }
    std::lock_guard<std::mutex> lk(m_profilesIo);
    Config cfg;   // as written (no clamp): the profile keeps the values the file holds
    if (!cfg.load(m_configPath, /*forRun=*/false)) { err = "cannot read the config: " + cfg.lastError(); return false; }
    QJsonObject h = Config::writeHapticsObject(cfg.get());
    h.remove("followCar");
    m_profiles.put(name, h);
    m_profiles.setActive(name);
    if (!m_profiles.save(m_configPath))
    {
        const std::string why = m_profiles.lastError();
        err = why.empty() ? "cannot write profiles.json"
            : "profiles.json could not be read at startup (" + why + "), so it is not written over: the profile went to "
              "profiles.json.rejected. Fix or move profiles.json and restart.";
        return false;
    }
    return true;
}

void WebServer::stop()
{
    m_running.store(false);
    if (m_statusThread.joinable()) m_statusThread.join();
    if (!m_configPath.empty() && m_effectStatus.dirty()) m_effectStatus.save(m_configPath);
    // Signal svr.listen() to return - without this the server thread
    // blocks forever and join() hangs, causing a crash on app close.
    if (auto* svr = m_svr.load())
        svr->stop();
    if (m_thread.joinable()) m_thread.join();

    // Shut down the pre-created init worker thread
    {
        std::lock_guard<std::mutex> lk(m_initMutex);
        m_initThreadStop = true;
    }
    m_initCv.notify_one();
    if (m_initThread.joinable()) m_initThread.join();
}
