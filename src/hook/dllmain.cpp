// swhook.dll — hooks ISteamNetworkingMessages in server64.exe.
// Hooks SendMessageToUser (vtable[0]) and ReceiveMessagesOnChannel (vtable[1]). Every frame is
// captured raw to a per-session container (.swcap); events go to a human-readable .log; type=8 gameplay
// messages are walked with rec.h and, when relay is ON, rewritten/extended by relay.h before the
// original send. All runtime control (relay on/off, capture, config, stats) goes through the
// control-plane in ipc.h: a localhost TCP port speaking JSON lines. No hotkeys since 0.2.
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <cstdio>
#include <cstdint>
#include <cstdarg>
#include <cstring>
#include <string>

#include <vector>
#include <mutex>
#include "../common/version.h"
#include "../common/json.h"
#include "../common/u8path.h"
#include "steam_min.h"
#include "rec.h"
#include "relay.h"
#include "addon.h"
#include "stats.h"
#include "freeze.h"
#include "tiles.h"
#include "t18dbg.h"
#include "relay18.h"
#include "ipc.h"
#include "steamcfg.h"

// Base directory = the folder swhook.dll lives in (resolved at load from the DLL's own path), so the
// build is portable: drop swhook.dll + inject.exe next to server64.exe and captures/, logs and
// swhook.ini all land there. g_base always ends with a backslash. Set once in DllMain.
// All paths here are UTF-8 (u8path.h): they go out over IPC as-is and are widened for file APIs.
static HMODULE g_hmod = nullptr;
constexpr size_t kPathMax = 2048;       // UTF-8 bytes; a MAX_PATH-char wide path fits
static char    g_base[kPathMax] = {0};
static const char* BaseDir() {
    if (g_base[0]) return g_base;
    if (g_hmod) strncpy_s(g_base, u8path::module_dir(g_hmod).c_str(), _TRUNCATE);
    if (!g_base[0]) strcpy_s(g_base, ".\\");   // last-resort: current dir
    return g_base;
}
// Build "<basedir><suffix>" into caller buffer. suffix uses '\' separators.
static const char* BasePath(char* buf, size_t n, const char* suffix) {
    _snprintf_s(buf, n, _TRUNCATE, "%s%s", BaseDir(), suffix);
    return buf;
}

static FILE* g_log  = nullptr;
static FILE* g_cap  = nullptr;           // binary container
static char  g_capPath[kPathMax] = {0};  // current .swcap path ("" when none)
static char  g_logPath[kPathMax] = {0};
static CRITICAL_SECTION g_cs;            // guards g_log + g_cap + counters + relay/stats state
static uint64_t g_seq = 0;               // global, ordered across send+recv
static uint64_t g_capBytes = 0;
static uint64_t g_markCount = 0;         // marker ordinal
static uint64_t g_startMs = 0;           // GetTickCount64 at Worker start
static volatile bool g_capturing = true; // gate: capture.start / capture.stop
static volatile bool g_hooked = false;   // vtable slots swapped
static std::string g_hookError;          // why hooking failed (empty = ok / pending)
constexpr uint64_t kCapCap = 4ull * 1024 * 1024 * 1024;   // 4 GB safety cap

// ---- stage B: record-walker self-test + mutation demo ----
// The self-test is PASSIVE: it walks every outgoing type=8 message with the C++ port of the record
// rules and tallies whether it fully closes (understanding gate), plus simulates appending a 0x81
// into a scratch buffer to prove the inject arithmetic re-walks cleanly. Nothing sent is changed.
// The mutation demo (mutate.set, default OFF) copies the send buffer, adds a fixed offset to every
// 0x81 body0 position, and sends the copy — a solo, visible confirmation that our 0x81 edits reach
// the client. It only ever fires on a message the self-test fully decoded.
static volatile bool g_mutate = false;                 // debug gate for the visible edit demo
static volatile bool g_relay  = false;                 // gate for stage-C relay injection
// Host process, decided once at startup: the dedicated server (server64.exe) or the game client
// (stormworks64.exe) hosting a listen server. The client has no GameServer API, so only the way the
// interface is found differs; relay and the rest behave the same. When the client is itself joined to
// another server its sends are client streams (msgType 3), never type 8, so nothing is edited.
static bool        g_client   = false;
static const char* g_hostKind = "server64";            // "server64" or "client" (status/log)
constexpr double kDemoOffset = 50.0;                    // units added to 0x81 body0 X in the demo
static uint64_t g_stFull = 0, g_stPartial = 0, g_stType8 = 0, g_stAppendOk = 0, g_stAppendBad = 0;
static uint8_t g_scratch[70000];                        // append-sim buffer; used only under g_cs

// Bulk thinning: frames larger than this store only their first kBulkKeepHead bytes (transport
// header + msg header + any filename prefix), enough to identify them, dropping the payload.
// Gameplay msgType=8 tops out ~15 KB so it is never thinned; tiles (523272 B) and big mod files
// are. The container still records each frame's TRUE size, so nothing about sizing is lost.
constexpr uint32_t kBulkThreshold = 65536;
constexpr uint32_t kBulkKeepHead  = 256;

static SendMessageToUser_t        g_origSend = nullptr;
static ReceiveMessagesOnChannel_t g_origRecv = nullptr;
static void** g_vtable = nullptr;
static volatile long g_inflight = 0;     // game threads currently inside a hook (unload waits for 0)
static HANDLE g_instMutex = nullptr;     // double-injection guard; released on unload so re-inject works
static HANDLE g_workerThread = nullptr;  // Worker's handle: unload waits for it (it may still be in the Steam wait)
static volatile bool g_stopping = false; // tells Worker's wait loops to give up
// RAII bump of g_inflight for the two hook bodies.
struct InFlight { InFlight() { InterlockedIncrement(&g_inflight); } ~InFlight() { InterlockedDecrement(&g_inflight); } };

// ---- .swcap container (v2) ----
// file header: "SWCAP" 0x02  (6 bytes)
// per event:  u8 dir(0=send,1=recv) | u64 seq | u64 tickMs | u64 steamID
//             i32 channel | i32 flags | u32 origCub | u32 storedCub | bytes[storedCub]
// origCub = the frame's true size; storedCub = bytes actually kept (< origCub when thinned).
static void cap_event(uint8_t dir, uint64_t seq, uint64_t steamid,
                      int32_t ch, int32_t flags, const void* data, uint32_t cub) {
    uint32_t stored = (cub > kBulkThreshold) ? kBulkKeepHead : cub;
    if (stored > cub) stored = cub;
    if (!g_capturing || !g_cap || g_capBytes + stored + 45 > kCapCap) return;
    uint64_t t = GetTickCount64();
    fwrite(&dir, 1, 1, g_cap);
    fwrite(&seq, 8, 1, g_cap);
    fwrite(&t, 8, 1, g_cap);
    fwrite(&steamid, 8, 1, g_cap);
    fwrite(&ch, 4, 1, g_cap);
    fwrite(&flags, 4, 1, g_cap);
    fwrite(&cub, 4, 1, g_cap);       // true size
    fwrite(&stored, 4, 1, g_cap);    // bytes stored
    if (stored && data) fwrite(data, 1, stored, g_cap);
    g_capBytes += stored + 45;
    if ((seq & 0xFF) == 0) { fflush(g_cap); if (g_log) fflush(g_log); }  // survive a kill
}

// Session .log: event lines only (startup, config, relay stats, hook status, walk-fail notes).
// Gated by cfg.log; the file is opened lazily on the first line written while enabled, so log=0 in
// the ini means no file at all, and flipping it on later just starts the file then.
static char g_stamp[32] = {0};
static void logf(const char* fmt, ...) {
    if (!relay::g_cfg.log) return;
    if (!g_log) {
        char suffix[MAX_PATH];
        _snprintf_s(suffix, _TRUNCATE, "captures\\session_%s.log", g_stamp);
        g_log = u8path::fopen(BasePath(g_logPath, kPathMax, suffix), "a");
        if (!g_log) { g_logPath[0] = 0; return; }
        fprintf(g_log, "swhook %s session %s (pid %lu)\n", SWHOOK_VERSION, g_stamp, GetCurrentProcessId());
    }
    va_list ap; va_start(ap, fmt); vfprintf(g_log, fmt, ap); va_end(ap);
}
static void logflush() { if (g_log) fflush(g_log); }

static uint64_t peer_id(const SteamNetworkingIdentity* id) {
    return (id && id->m_eType == kIdentityType_SteamID) ? id->m_steamID64 : 0;
}

// ---- player names (peers[].name). Caller holds g_cs. ----
// Two sources: the join request (RECV msgType=1, authoritative) and chat. A player's own chat line
// (client 0x02 text) comes back as a SEND 0x01 broadcast with the same text and the sender name,
// which for a player is always their in-game name (addons may announce under any name, but only a
// player line is waiting in g_chatPending). The echo rides the world tick after the one current when
// the line arrived: +1..+2 in every capture, so only that window pairs — players often type the same
// thing, and a wider window would let someone else's identical line pair instead. `?` lines are addon
// commands that never reach the chat, so they are not kept. Chat fills only a missing name: it covers
// players who joined before the DLL was injected. protocol/ui-chat.md.
static std::string clean_name(const uint8_t* s, int n) {
    std::string nm;
    for (int k = 0; k < n; k++) if (s[k] >= 0x20 && s[k] != 0x7F) nm += (char)s[k];
    return nm;
}
static void learn_name(uint64_t sid, stats::Peer& ps, const std::string& nm, const char* src) {
    if (nm.empty() || nm == ps.name) return;
    logf("name: peer %llu \"%s\" (%s)\n", (unsigned long long)sid, nm.c_str(), src);
    ps.name = nm;
}
static uint32_t g_worldTick = 0;                     // highest type=8 world tick sent to anyone
struct ChatLine { std::string text; uint32_t tick; };  // tick = g_worldTick when the line arrived
static std::map<uint64_t, ChatLine> g_chatPending;   // sid -> its last chat line, awaiting the 0x01 echo
static const uint32_t kChatEchoTicks = 2;
static void on_chat_line(uint64_t sid, const uint8_t* text, int n) {
    if (n > 0 && text[0] == '?') return;             // addon command: consumed by the addon, never echoed
    g_chatPending[sid] = { std::string((const char*)text, n), g_worldTick };
}
static void on_chat_echo(const std::string& text, const std::string& name, uint32_t tick) {
    uint64_t hit = 0; int n = 0;
    for (auto it = g_chatPending.begin(); it != g_chatPending.end();) {
        if (tick > it->second.tick + kChatEchoTicks) { it = g_chatPending.erase(it); continue; }
        if (it->second.text == text) { hit = it->first; n++; }
        ++it;
    }
    if (n != 1) return;                              // none, or two players said the same thing at once
    g_chatPending.erase(hit);
    auto pit = stats::g_peers.find(hit);
    if (pit != stats::g_peers.end() && pit->second.name.empty()) learn_name(hit, pit->second, name, "chat");
}

// Passive self-test on one type=8 message body (const1 at body[0]). Caller holds g_cs. Walks with
// the C++ rules; on a fully-decoded message that contains a 0x81, also simulates appending a copy of
// that 0x81 (recordCount++) into g_scratch and re-walks to prove the inject arithmetic closes. This
// is the safety gate for stage C: mutation is only ever allowed on messages that pass here.
static rec::Walk selftest(const uint8_t* body, int blen) {
    g_stType8++;
    rec::Walk w = rec::walk(body, blen);
    if (w.full) g_stFull++; else g_stPartial++;

    if (w.full && w.first81 >= 0) {
        int rl = rec::decode_len(body, blen, w.first81);
        if (rl > 0 && blen + rl <= (int)sizeof(g_scratch)) {
            memcpy(g_scratch, body, blen);                       // copy body
            memcpy(g_scratch + blen, body + w.first81, rl);      // append a duplicate 0x81
            uint32_t nc = rec::U32(g_scratch, blen + rl, 16) + 1; // recordCount++
            memcpy(g_scratch + 16, &nc, 4);
            rec::Walk w2 = rec::walk(g_scratch, blen + rl);
            if (w2.full && w2.walked == (int)nc) g_stAppendOk++; else g_stAppendBad++;
        }
    }
    if ((g_stType8 & 0xFF) == 0) {
        logf("== selftest: type8=%llu full=%llu partial=%llu (%.1f%%)  append ok=%llu bad=%llu ==\n",
             (unsigned long long)g_stType8, (unsigned long long)g_stFull,
             (unsigned long long)g_stPartial, 100.0 * g_stFull / (double)g_stType8,
             (unsigned long long)g_stAppendOk, (unsigned long long)g_stAppendBad);
        logflush();
    }
    return w;
}

// Walk-fail dump (cfg.dumpWalkFail): append the WHOLE frame (transport header + body) of a type=8
// message the walker could not close to ONE per-session container, captures/walkfail_<stamp>.swcap —
// same format as the main capture, so `swcap hex/rec/stats` read it directly and each event keeps
// its seq/peer/size/time for cross-referencing. Opened lazily on the first failure (no file when
// nothing fails). Capped by dumpWalkFailMax frames per session. Caller holds g_cs.
static FILE* g_wf = nullptr;
static char  g_wfPath[kPathMax] = {0};
static void dump_walkfail(uint8_t dir, uint64_t seq, uint64_t sid, int32_t ch, int32_t flags, const rec::Walk& w, const void* data, uint32_t cub) {
    if (!relay::g_cfg.dumpWalkFail) return;
    if (stats::g_walkFailDumped >= (uint64_t)relay::g_cfg.dumpWalkFailMax) return;
    if (!g_wf) {
        char suffix[MAX_PATH];
        _snprintf_s(suffix, _TRUNCATE, "captures\\walkfail_%s.swcap", g_stamp);
        g_wf = u8path::fopen(BasePath(g_wfPath, kPathMax, suffix), "wb");
        if (!g_wf) return;
        fwrite("SWCAP\x02", 1, 6, g_wf);
        logf("== walkfail file: %s ==\n", g_wfPath);
    }
    uint64_t t = GetTickCount64(); uint32_t stored = cub;
    fwrite(&dir, 1, 1, g_wf); fwrite(&seq, 8, 1, g_wf); fwrite(&t, 8, 1, g_wf); fwrite(&sid, 8, 1, g_wf);
    fwrite(&ch, 4, 1, g_wf); fwrite(&flags, 4, 1, g_wf); fwrite(&cub, 4, 1, g_wf); fwrite(&stored, 4, 1, g_wf);
    fwrite(data, 1, cub, g_wf); fflush(g_wf);
    stats::g_walkFailDumped++;
    const uint8_t* body = static_cast<const uint8_t*>(data) + 8;
    logf("== walkfail #%llu (%s): seq=%llu peer=%llu recs=%d walked=%d stop@%d tag=0x%X ==\n",
         (unsigned long long)stats::g_walkFailDumped, dir ? "recv" : "send", (unsigned long long)seq, (unsigned long long)sid,
         w.recordCount, w.walked, w.consumed, rec::U32(body, (int)cub - 8, w.consumed));
    logflush();
}

// Mutation demo: add a fixed offset to every 0x81 body0 (type1) X position in a message body,
// in place. Same length (no recordCount/total change) → lowest-risk visible edit. `body` points into
// a private scratch copy, never the caller's buffer. Only called on a self-test-full message.
static void edit81_offset(uint8_t* body, int blen) {
    int count = (int)rec::U32(body, blen, 16), off = 20;
    for (int i = 0; i < count; i++) {
        if (off >= blen) break;
        uint32_t tag = rec::U32(body, blen, off);
        int L = rec::decode_len(body, blen, off);
        if (L <= 0) break;
        if (tag == 0x81 && off + 14 < blen && body[off + 14] == 1) {  // body0 type1
            int px = off + 15 + 16;                                    // skip type + float[4] rot
            if (px + 8 <= blen) {
                double x; memcpy(&x, body + px, 8); x += kDemoOffset; memcpy(body + px, &x, 8);
            }
        }
        off += L;
    }
}

static uint64_t write_marker();   // capture marker (defined with the capture control below)

// Freeze detector verdict changes → log line + capture marker, so a live occurrence is stamped on the
// same clock the analyzer uses (`swcap marks` / `swcap freeze`). Caller holds g_cs.
static void freeze_report(uint64_t sid, int verdict, uint64_t now) {
    const freeze::Peer& f = freeze::at(sid);
    if (verdict > 0) {
        std::string pend;
        for (auto& kv : f.pending) { char b[24]; _snprintf_s(b, _TRUNCATE, "%s%u", pend.empty() ? "" : ",", (unsigned)kv.first); pend += b; }
        uint64_t m = write_marker();
        logf("== FREEZE? peer=%llu reason=%s pose=(%.1f,%.1f,%.1f) veh=%u static=%llums pendingDefs=[%s] mark=%llu ==\n",
             (unsigned long long)sid, f.reason, f.sx, f.sy, f.sz, (unsigned)f.poseVeh,
             (unsigned long long)(f.poseMs ? now - f.staticSinceMs : 0), pend.c_str(), (unsigned long long)m);
    } else if (verdict < 0) {
        logf("== FREEZE over: peer=%llu pose=(%.1f,%.1f,%.1f) ==\n", (unsigned long long)sid, f.sx, f.sy, f.sz);
    }
    logflush();
}

// ---- debug experiments for the freeze investigation (IPC debug.hold / debug.nudge) ----
// debug.hold: every send to ONE peer is DROPPED (the game is told it was sent) until `ms` elapse or
// debug.release. Nothing is queued or replayed: the peer simply misses everything the server said in
// that window. Earlier version queued and flushed in order, which only showed the client waiting
// for ticks and fast-forwarding (session_20260922_150005_474); dropping instead tests what the
// client does when its own tick stream has a real hole — does it resync, stall like the freeze, or
// request anything. The window ends lazily on the next send after the deadline (no thread).
// debug.nudge: append records (a teleport 0x5E to the player's own position, a tile-load 0x45 for its
// current tile, or raw hex) to the peer's NEXT fully-decoded type=8 message — one-shot probes of
// "does X un-freeze a frozen client", tried while the freeze detector says frozen.
struct Hold { uint64_t untilMs = 0, startMs = 0, bytes = 0, msgs = 0; };
static std::map<uint64_t, Hold> g_hold;                       // under g_cs
struct Nudge {
    std::vector<uint8_t> recs; int count = 0; std::string kind;
    uint64_t notBeforeMs = 0;                                 // deliver on the first type=8 send at/after this
    std::vector<uint8_t> follow; int followCount = 0;         // queued kReloadGapMs after delivery ("reload": the 0x45 half)
};
static std::map<uint64_t, Nudge> g_nudge;                     // under g_cs; consumed by the next type=8 send
static void put_u32(std::vector<uint8_t>& v, uint32_t x) { v.insert(v.end(), reinterpret_cast<uint8_t*>(&x), reinterpret_cast<uint8_t*>(&x) + 4); }

static std::map<uint64_t, T18Dbg> g_t18dbg;                   // under g_cs
static std::map<uint64_t, T18Dense> g_t18dense;               // under g_cs; dense samples of the armed vehicle, per peer
static std::map<uint64_t, std::vector<std::string>> g_say;     // under g_cs; IPC `say`: chat lines waiting for an empty heartbeat
static relay18::State g_r18;                                  // under g_cs; msgType 18 relay (config relay18)
// relay18 parameters from the live config (under g_cs). Switched with `relay` (the 0x81 relay does nothing on game
// v1.15.28+, so one switch serves both). Off still observes the streams (cheap, no bytes change).
static relay18::Params r18_params() {
    relay18::Params p;
    p.enabled = g_relay;
    p.lag = relay::g_cfg.lag; p.lagAuto = relay::g_cfg.relay18LagAuto != 0; p.relayMinGap = relay::g_cfg.relayMinGap; p.srcRatio = relay::g_cfg.srcRatio;
    p.maxPerSend = relay::g_cfg.maxPerSend; p.budgetWindow = relay::g_cfg.budgetWindow; p.capKbpsPerPeer = relay::g_cfg.capKbpsPerPeer;
    return p;
}
constexpr uint64_t kReloadGapMs = 500;                        // 0x46 → 0x45 spacing for the reload probe (a few ticks apart)
static int32_t tile_of(double c) { return (int32_t)floor((c + 500.0) / 1000.0); }   // 1 km grid, see protocol/reference.md
// Trailing u8 (= purchased) of the last 0x45 the server itself sent for each tile. The tile stream is
// broadcast identically to every peer, so one map serves all; ?unstuck re-sends it (1 if never seen).
static std::map<std::pair<int32_t, int32_t>, uint8_t> g_tileFlag;
static void put_tile_load(std::vector<uint8_t>& v, int32_t tx, int32_t tz) {   // SEND 0x45 with the tile's own flag
    auto tf = g_tileFlag.find({ tx, tz });
    put_u32(v, 0x45); put_u32(v, (uint32_t)tx); put_u32(v, (uint32_t)tz); v.push_back(tf != g_tileFlag.end() ? tf->second : 1);
}
static void put_tile_unload(std::vector<uint8_t>& v, int32_t tx, int32_t tz) { put_u32(v, 0x46); put_u32(v, (uint32_t)tx); put_u32(v, (uint32_t)tz); }

static void put_chat(std::vector<uint8_t>& v, const std::string& text, const std::string& from) {   // SEND 0x01
    put_u32(v, 0x01);
    uint16_t n = (uint16_t)text.size(); v.push_back((uint8_t)n); v.push_back((uint8_t)(n >> 8)); v.insert(v.end(), text.begin(), text.end());
    uint16_t m = (uint16_t)from.size(); v.push_back((uint8_t)m); v.push_back((uint8_t)(m >> 8)); v.insert(v.end(), from.begin(), from.end());
}

// ---- in-game chat commands (`?` lines go to addons and never reach the chat, so only the DLL sees them) ----
#include "unstuck.h"
// Queue a chat line to that player alone (rides along with a pending nudge instead of dropping it).
static void tell_player(uint64_t sid, const char* msg, const char* kind) {
    std::vector<uint8_t> v;
    put_chat(v, msg, "[SW_MultiSync]");
    auto it = g_nudge.find(sid);
    if (it != g_nudge.end()) { it->second.recs.insert(it->second.recs.end(), v.begin(), v.end()); ++it->second.count; }
    else { Nudge nd; nd.kind = kind; nd.recs = std::move(v); nd.count = 1; g_nudge[sid] = std::move(nd); }
}
static const char* bs_state(uint64_t sid) {
    if (!relay::g_bodyPeers.count(sid)) return "OFF";
    return relay::g_cfg.bodySync ? "ON" : "ON (server-wide bodySync is OFF)";
}
// `?multisync`: tell that player alone the DLL version, whether relay is on and their own gun sync (?bs).
static void on_multisync(uint64_t sid) {
    char msg[128]; _snprintf_s(msg, _TRUNCATE, "SW_MultiSync v%s  relay: %s  bs(you): %s", SWHOOK_VERSION, g_relay ? "ON" : "OFF", bs_state(sid));
    tell_player(sid, msg, "multisync");
    logf("== multisync: peer=%llu relay=%d ==\n", (unsigned long long)sid, (int)g_relay);
}
// `?bs` shows, `?bs on` / `?bs off` sets the turret / gun rewrite for that player alone (2026-11-21; default off).
// The reply goes to that player alone. Live only (not saved): a re-inject turns everyone off again.
// Shared by the chat command and IPC `bodysync.peer` (control plane: every runtime switch is reachable over IPC).
static void set_body_peer(uint64_t sid, int set) {
    if (set == 1) relay::g_bodyPeers.insert(sid);
    else if (set == 0) relay::g_bodyPeers.erase(sid);
}
static void on_bs(uint64_t sid, int set) {   // set: -1 = show, 0 = off, 1 = on
    set_body_peer(sid, set);
    char msg[96]; _snprintf_s(msg, _TRUNCATE, "bs (turret / gun sync for you): %s", bs_state(sid));
    tell_player(sid, msg, "bs");
    logf("== bs: peer=%llu %s -> %d (players on %zu) ==\n", (unsigned long long)sid, set < 0 ? "show" : "set",
         (int)relay::g_bodyPeers.count(sid), relay::g_bodyPeers.size());
}
static void on_chat_cmd(uint64_t sid, const stats::Peer& ps, const uint8_t* s, int n, uint64_t now) {   // exact match
    if (n == 10 && !memcmp(s, "?multisync", 10)) on_multisync(sid);
    else if (n == 3 && !memcmp(s, "?bs", 3)) on_bs(sid, -1);
    else if (n == 6 && !memcmp(s, "?bs on", 6)) on_bs(sid, 1);
    else if (n == 7 && !memcmp(s, "?bs off", 7)) on_bs(sid, 0);
    else if (int mode = unstuck_cmd(s, n)) on_unstuck(sid, ps, mode, now);
}

// Ends a hold (called under g_cs) and logs what was dropped.
static void hold_end(std::map<uint64_t, Hold>::iterator it, const char* why) {
    Hold& h = it->second;
    logf("== debug.hold %s: peer=%llu held %llums, %llu msgs / %llu B dropped ==\n", why, (unsigned long long)it->first,
         (unsigned long long)(GetTickCount64() - h.startMs), (unsigned long long)h.msgs, (unsigned long long)h.bytes);
    logflush();
    g_hold.erase(it);
}
// Final delivery of one send: drop it (held peer) or pass it to the original.
static int32_t deliver(void* self, const SteamNetworkingIdentity* id, uint64_t sid,
                       const void* data, uint32_t cub, int32_t flags, int32_t ch) {
    EnterCriticalSection(&g_cs);
    auto it = g_hold.find(sid);
    if (id && it != g_hold.end()) {
        if (GetTickCount64() >= it->second.untilMs || !g_hooked) hold_end(it, "released");
        else {
            it->second.msgs++; it->second.bytes += cub;
            LeaveCriticalSection(&g_cs);
            return 1;                                         // k_EResultOK: the game believes it was sent
        }
    }
    LeaveCriticalSection(&g_cs);
    return g_origSend(self, id, data, cub, flags, ch);
}
// Append `n` records (already laid out back to back in `recs`) to a type=8 message: patch the
// transport total (+4) and recordCount (body+16). Returns a malloc'd buffer the caller frees.
static uint8_t* append_records(const uint8_t* src, uint32_t cub, const std::vector<uint8_t>& recs, int n, uint32_t& outCub) {
    outCub = cub + (uint32_t)recs.size();
    uint8_t* out = static_cast<uint8_t*>(malloc(outCub));
    if (!out) return nullptr;
    memcpy(out, src, cub); memcpy(out + cub, recs.data(), recs.size());
    uint32_t total = rec::U32(out, (int)outCub, 4) + (uint32_t)recs.size(); memcpy(out + 4, &total, 4);
    uint32_t cnt = rec::U32(out + 8, (int)outCub - 8, 16) + (uint32_t)n; memcpy(out + 8 + 16, &cnt, 4);
    return out;
}

// ---- hooks ----
// Steam P2P route of one peer (direct or relayed). Called from the game's own send call (its thread),
// at most every stats::kRouteMs per peer; SEH-guarded so a bad vtable slot cannot take the server down.
static int32_t query_route(void* self, const SteamNetworkingIdentity* id, int32_t& outFlags) {
    alignas(8) uint8_t info[1024];
    alignas(8) uint8_t quick[1024];
    memset(info, 0, sizeof info); memset(quick, 0, sizeof quick);
    int32_t state = -1;
    __try {
        auto fn = reinterpret_cast<GetSessionConnectionInfo_t>((*reinterpret_cast<void***>(self))[kVT_GetSessionConnectionInfo]);
        state = fn(self, id, info, quick);
        memcpy(&outFlags, info + kConnInfoFlagsOff, 4);
    } __except (EXCEPTION_EXECUTE_HANDLER) { state = -1; }
    return state;
}
static void poll_route(void* self, const SteamNetworkingIdentity* id, uint64_t sid) {
    uint64_t now = GetTickCount64();
    EnterCriticalSection(&g_cs);
    auto it = stats::g_peers.find(sid);
    bool due = it != stats::g_peers.end() && now - it->second.routeMs >= stats::kRouteMs;
    if (due) it->second.routeMs = now;
    LeaveCriticalSection(&g_cs);
    if (!due) return;
    int32_t fl = 0;
    int32_t st = query_route(self, id, fl);
    EnterCriticalSection(&g_cs);
    auto jt = stats::g_peers.find(sid);
    if (jt != stats::g_peers.end()) {
        jt->second.connState = st;
        jt->second.relayed = st == kConnState_Connected ? ((fl & kConnFlag_Relayed) ? 1 : 0) : -1;
    }
    LeaveCriticalSection(&g_cs);
}

static int32_t Hooked_Send(void* self, const SteamNetworkingIdentity* id,
                           const void* data, uint32_t cub, int32_t flags, int32_t ch) {
    InFlight guard;
    if (id && id->m_eType == 16) poll_route(self, id, peer_id(id));
    const uint8_t* b = static_cast<const uint8_t*>(data);
    bool head = cub >= 28 && *reinterpret_cast<const uint32_t*>(b) == 0;   // frag==0 (single-frame head)
    const uint8_t* body = b + 8; int blen = (int)cub - 8;
    bool type8 = head && blen >= 20 && *reinterpret_cast<const uint32_t*>(body + 4) == 8;
    bool t18 = head && ch == 2 && blen >= 24 && *reinterpret_cast<const uint32_t*>(body + 4) == 18;

    uint32_t tick = type8 ? *reinterpret_cast<const uint32_t*>(body + 8) : 0;
    EnterCriticalSection(&g_cs);
    uint64_t n = ++g_seq, sid = peer_id(id);
    cap_event(0, n, sid, ch, flags, data, cub);
    stats::Peer& ps = stats::touch(sid, GetTickCount64());
    ps.sendCount++; ps.sendBytes += cub;
    // ch15 1-byte control: 0x01 session open, 0x02 close. Close marks the peer disconnected; any later
    // traffic re-marks it (stats::touch), so a rejoin shows up naturally.
    if (ch == 15 && cub == 1 && b[0] == 0x02) { ps.connected = false; tiles::reset(sid, GetTickCount64()); relay18::reset_peer(g_r18, sid); }
    // ch1 type=12 = a vehicle definition pushed to this peer (answer to its 0x1B request); the
    // freeze detector waits for the matching 0x29 "loaded" ack from the client.
    if (ch == 1 && head && blen >= 12 && *reinterpret_cast<const uint32_t*>(body + 4) == 12)
        freeze::on_defpush(sid, *reinterpret_cast<const uint32_t*>(body + 8), GetTickCount64());
    bool full = false;
    int newcub = 0; uint8_t* inj = nullptr;
    if (type8) {
        ps.type8++;
        if (tick > ps.lastTick) ps.lastTick = tick;
        if (tick > g_worldTick) g_worldTick = tick;
        rec::Walk w = selftest(body, blen);
        full = w.full;
        if (full) ps.walkFull++; else { ps.walkPartial++; tiles::on_gap(sid, GetTickCount64()); dump_walkfail(0, n, sid, ch, flags, w, data, cub); }
        if (full) {
            relay::observe(sid, body, blen, tick);                   // passive: keep caches warm
            for (int i = 0, off = 20, cnt = (int)rec::U32(body, blen, 16); i < cnt && off < blen; i++) {   // 0x2C = vehicle gone for this peer
                int L = rec::decode_len(body, blen, off); if (L <= 0) break;
                if (rec::U32(body, blen, off) == 0x2C) freeze::on_remove(sid, rec::U32(body, blen, off + 4));
                else if (rec::U32(body, blen, off) == 0x45) {   // tile load: i32 x · i32 z · u8 purchased
                    int32_t x = (int32_t)rec::U32(body, blen, off + 4), z = (int32_t)rec::U32(body, blen, off + 8);
                    g_tileFlag[{ x, z }] = body[off + 12];
                    tiles::on_load(sid, x, z, body[off + 12], tick, GetTickCount64());
                }
                else if (rec::U32(body, blen, off) == 0x46)     // tile unload: i32 x · i32 z
                    tiles::on_unload(sid, (int32_t)rec::U32(body, blen, off + 4), (int32_t)rec::U32(body, blen, off + 8), tick, GetTickCount64());
                else if (rec::U32(body, blen, off) == 0x01 && !g_chatPending.empty()) {   // chat: u16 n · text · u16 m · sender
                    int tn = (int)rec::U16(body, blen, off + 4), nn = (int)rec::U16(body, blen, off + 6 + tn);
                    if (nn > 0 && nn <= 64)
                        on_chat_echo(std::string((const char*)body + off + 6, tn), clean_name(body + off + 8 + tn, nn), tick);
                }
                off += L;
            }
            addon::expire_fakes(tick);                               // fake orders lapse when the addon feed stopped
            if (g_relay || !relay::g_alias.empty() || !relay::g_releaseSnap.empty() || !relay::g_standby.empty()) {   // build the injected copy (alias works with relay off)
                int cap = (int)cub + relay::kMaxPerSend * relay::kMaxRecLen;
                inj = static_cast<uint8_t*>(malloc(cap));
                if (inj) {
                    uint64_t recBefore = relay::g_injRecords + relay::g_rewrites;
                    newcub = relay::build_inject(sid, static_cast<const uint8_t*>(data), (int)cub, inj, cap, tick, g_relay);
                    if (newcub > 0) {
                        ps.injSends++; ps.injBytes += (uint64_t)(newcub - (int)cub);
                        ps.injRecords += (relay::g_injRecords + relay::g_rewrites) - recBefore;
                    }
                    if ((relay::g_injSends & 0x7F) == 0 && newcub > 0)
                        logf("== relay: sends=%llu appended=%llu rewritten=%llu bytes=%llu ==\n",
                             (unsigned long long)relay::g_injSends, (unsigned long long)relay::g_injRecords,
                             (unsigned long long)relay::g_rewrites, (unsigned long long)relay::g_injBytes);
                }
            }
        }
    }
    // debug.nudge (one-shot): take the pending records for this peer while still under the lock.
    Nudge nudge;
    if (type8 && full) {
        auto nit = g_nudge.find(sid);
        if (nit != g_nudge.end() && GetTickCount64() >= nit->second.notBeforeMs) { nudge = std::move(nit->second); g_nudge.erase(nit); }
    }
    // IPC `say`: one chat line rides on the type-8 frame as a SECOND msgType 8 message (messageCount + 1) holding only
    // the 0x01 record, so the game's own message is not walked (the type-8 walker cannot read today's version).
    std::string sayLine;
    if (type8 && rec::U32(b, (int)cub, 4) == cub - 8 && rec::U32(body, blen, 0) >= 1 && rec::U32(body, blen, 0) <= 15) {
        auto sit = g_say.find(sid);
        if (sit != g_say.end() && !sit->second.empty()) { sayLine = sit->second.front(); sit->second.erase(sit->second.begin()); }
    }
    // debug.t18 dense8: a predicted entry for the armed vehicle rides on this type-8 frame as a 2nd message.
    std::vector<uint8_t> t18msg; bool t18msgHit = false;
    if (type8) {
        auto it = g_t18dbg.find(sid);
        if (it != g_t18dbg.end() && it->second.kind == "dense8") {
            T18Dbg& a = it->second;
            if (GetTickCount64() > a.untilMs || a.remaining <= 0) {
                logf("== debug.t18 dense done: peer=%llu veh=%u appended=%d rewritten=%d skipped=%d ==\n",
                     (unsigned long long)sid, a.vid, a.appended, a.rewritten, a.skipped); logflush();
                g_t18dbg.erase(it); g_t18dense.erase(sid);
            } else {
                T18Dense& ds = g_t18dense[sid]; std::vector<uint8_t> ent;
                if (t18_dense_due(ds, tick, (uint16_t)(a.pace > 0 ? a.pace : a.value))) {
                    if (t18_dense_build(ds, tick, (uint16_t)a.value, ent)) {
                        if (a.snap > 0 && ent.size() > 7) {
                            ent[7] = 1; a.snap--;
                            logf("== debug.t18 dense8 snap: peer=%llu veh=%u tick=%u X=%u (flag=1) ==\n",
                                 (unsigned long long)sid, a.vid, tick, (unsigned)a.value); logflush();
                        }
                        t18_build_msg(tick, ent, t18msg); t18msgHit = true;
                        a.remaining--; ds.lastOut = tick; ds.hasOut = true;
                    } else a.skipped++;
                }
            }
        }
    }
    // relay18: every ch2 msgType 18 frame that walks fully is observed (history, natX); the X of active pairs'
    // entries is rewritten on a COPY (r18ch2). Skipped for the rewrite while a debug.t18 dense run is armed for the peer.
    uint8_t* r18ch2 = nullptr; uint32_t r18ch2cub = 0;
    if (t18) {
        static rec::Entry18 r18es[relay18::kMaxFrameEnt];             // under g_cs
        rec::Walk18 rw = rec::walk18(body, blen, r18es, relay18::kMaxFrameEnt);
        if (rw.full && rw.entries <= relay18::kMaxFrameEnt) {
            bool dense = false;
            for (auto& [dsid, da] : g_t18dbg) if (dsid == sid && (da.kind == "dense" || da.kind == "dense8")) dense = true;
            r18ch2 = relay18::on_ch2(g_r18, r18_params(), sid, b, cub, r18es, rw.entries, r18ch2cub, !dense);
        }
    }
    // relay18 type-8: decided here, applied after the buffer is picked (below). Not while a dense debug run is armed.
    bool r18type8 = false;
    if (type8) {
        bool dense = false;
        for (auto& [dsid, da] : g_t18dbg) if (dsid == sid && (da.kind == "dense" || da.kind == "dense8")) dense = true;
        r18type8 = !dense && (g_relay || relay18::peer_active(g_r18, sid));   // off: still stop the active pairs
    }
    // debug.t18: pick the armed edit if this frame carries the vehicle's entry (copy under the lock).
    T18Dbg t18d; rec::Entry18 t18e{}; bool t18hit = false;
    std::vector<uint8_t> t18add; bool t18addHit = false;            // dense: predicted entry to append
    if (t18) {   // dense `src`: frames to the source peer teach the armed vehicle to the target peers' samples
        rec::Entry18 se[64]; rec::Walk18 sw{ false, 0, 0 }; bool walked = false;
        for (auto& [rsid, ra] : g_t18dbg) {
            if (ra.src != sid || rsid == sid || (ra.kind != "dense" && ra.kind != "dense8")) continue;
            if (!walked) { sw = rec::walk18(body, blen, se, 64); walked = true; }
            if (!sw.full) break;
            for (int i = 0; i < sw.entries && i < 64; i++)
                if (se[i].vehicleId == ra.vid) { t18_dense_observe(g_t18dense[rsid], body, se[i], rec::U32(body, blen, 8), false); break; }
        }
    }
    if (t18) {
        auto it = g_t18dbg.find(sid);
        if (it != g_t18dbg.end()) {
            T18Dbg& a = it->second;
            if (GetTickCount64() > a.untilMs || a.remaining <= 0) {
                if (a.kind == "dense" || a.kind == "dense8")
                    logf("== debug.t18 dense done: peer=%llu veh=%u appended=%d rewritten=%d skipped=%d ==\n",
                         (unsigned long long)sid, a.vid, a.appended, a.rewritten, a.skipped), logflush();
                g_t18dbg.erase(it); g_t18dense.erase(sid);
            } else {
                rec::Entry18 es[64]; rec::Walk18 w18 = rec::walk18(body, blen, es, 64);
                int at = -1;
                if (w18.full) for (int i = 0; i < w18.entries && i < 64; i++) if (es[i].vehicleId == a.vid) { at = i; break; }
                bool dense = a.kind == "dense" || a.kind == "dense8";
                if (!dense) {
                    if (at >= 0) {
                        t18d = a; t18e = es[at]; t18hit = true;
                        if (--a.remaining <= 0) g_t18dbg.erase(it);
                    }
                } else if (w18.full && w18.entries < 64) {
                    uint32_t ftick = rec::U32(body, blen, 8);
                    T18Dense& ds = g_t18dense[sid];
                    if (at >= 0) {                                       // native entry: learn it (unless src), set its X
                        if (a.src) { ds.lastOut = ftick; ds.hasOut = true; }
                        else t18_dense_observe(ds, body, es[at], ftick);
                        t18d = a; t18d.kind = "gap"; t18e = es[at]; t18hit = true;
                        a.rewritten++; a.remaining--;
                    } else if (a.kind == "dense8") {
                        // dense8 adds its entries on the type-8 frame, not here
                    } else if (!t18_dense_due(ds, ftick, (uint16_t)(a.pace > 0 ? a.pace : a.value))) {
                        // paced: the last entry is younger than X
                    } else if (t18_dense_build(ds, ftick, (uint16_t)a.value, t18add)) {
                        t18addHit = true; a.remaining--; ds.lastOut = ftick; ds.hasOut = true;   // counted as appended once it walked (below)
                    } else a.skipped++;
                }
            }
        }
    }
    LeaveCriticalSection(&g_cs);

    // Pick the buffer to deliver: the relay's enlarged COPY, the stage-B demo COPY, or the original.
    // Never the caller's buffer when edited; only ever edited when the message fully decoded.
    const uint8_t* outp = b; uint32_t outcub = cub; uint8_t* owned = nullptr;
    if (r18ch2) { owned = r18ch2; outp = r18ch2; outcub = r18ch2cub; }   // relay18: rewritten copy of a ch2 frame (never with inj)
    if (inj) {
        if (newcub > 0) { owned = inj; outp = inj; outcub = (uint32_t)newcub; }
        else free(inj);
    }
    if (!owned && g_mutate && type8 && full) {
        uint8_t* s = static_cast<uint8_t*>(malloc(cub));
        if (s) { memcpy(s, data, cub); edit81_offset(s + 8, blen); owned = s; outp = s; }
    }
    if (nudge.count > 0) {
        uint32_t nc = 0;
        uint8_t* s = append_records(outp, outcub, nudge.recs, nudge.count, nc);
        if (s) {
            if (owned) free(owned);
            owned = s; outp = s; outcub = nc;
            EnterCriticalSection(&g_cs);
            logf("== nudge %s delivered: peer=%llu tick=%u +%d records (%u B) ==\n", nudge.kind.c_str(), (unsigned long long)sid, tick, nudge.count, (unsigned)nudge.recs.size());
            logflush();
            if (nudge.followCount) {                          // second half of "reload": the 0x45s a few ticks later
                Nudge f; f.kind = "reload/0x45"; f.notBeforeMs = GetTickCount64() + kReloadGapMs;
                f.recs = std::move(nudge.follow); f.count = nudge.followCount;
                g_nudge[sid] = std::move(f);
            }
            LeaveCriticalSection(&g_cs);
        }
    }
    if (!sayLine.empty()) {                                        // IPC say: extra msgType 8 message with the 0x01 record
        std::vector<uint8_t> v; put_u32(v, 8); put_u32(v, tick); put_u32(v, 0x10); put_u32(v, 1);   // msgType 8 | tick | subType | 1 record
        put_chat(v, sayLine, "[SW_MultiSync]");
        uint32_t nc = 0; uint8_t* s6 = nullptr;
        if (outcub >= 12 && rec::U32(outp, (int)outcub, 4) == outcub - 8) {
            s6 = static_cast<uint8_t*>(malloc(outcub + v.size()));
            if (s6) {
                memcpy(s6, outp, outcub); memcpy(s6 + outcub, v.data(), v.size());
                uint32_t bl = (uint32_t)(outcub - 8 + v.size()), mc = rec::U32(outp, (int)outcub, 8) + 1;
                memcpy(s6 + 4, &bl, 4); memcpy(s6 + 8, &mc, 4); nc = (uint32_t)(outcub + v.size());
            }
        }
        if (s6) { if (owned) free(owned); owned = s6; outp = s6; outcub = nc; }
        EnterCriticalSection(&g_cs);
        logf("== say %s: peer=%llu tick=%u \"%s\" ==\n", s6 ? "delivered" : "FAILED", (unsigned long long)sid, tick, sayLine.c_str()); logflush();
        LeaveCriticalSection(&g_cs);
    }
    if (t18msgHit) {                                              // dense8: append the msgType 18 message
        uint32_t nc = 0;
        uint8_t* s4 = t18_append_msg(outp, outcub, t18msg, nc);
        EnterCriticalSection(&g_cs);
        auto it = g_t18dbg.find(sid);
        if (s4) {
            if (owned) free(owned);
            owned = s4; outp = s4; outcub = nc;
            if (it != g_t18dbg.end() && (it->second.appended++ % 50) == 0) {   // thinned: one line per 50
                logf("== debug.t18 dense8 appended #%d: peer=%llu veh=%u tick=%u X=%g rewritten=%d skipped=%d (%u -> %u B) ==\n",
                     it->second.appended, (unsigned long long)sid, it->second.vid, tick, it->second.value,
                     it->second.rewritten, it->second.skipped, cub, nc);
                logflush();
            }
        } else {
            if (it != g_t18dbg.end()) it->second.skipped++;
            logf("== debug.t18 dense8 REFUSED (frame not appendable): peer=%llu, original sent ==\n", (unsigned long long)sid); logflush();
        }
        LeaveCriticalSection(&g_cs);
    }
    bool r18sent = false;
    if (r18type8) {                                                // relay18: one msgType 18 message on this type-8 frame
        uint32_t nc = 0;
        EnterCriticalSection(&g_cs);
        uint64_t r18ent0 = g_r18.cnt.entriesAdded;
        uint8_t* s5 = relay18::apply_type8(g_r18, r18_params(), sid, tick, outp, outcub, nc);
        if (s5) {
            r18sent = true;
            uint64_t add = nc > outcub ? nc - outcub : 0;          // same telemetry as the 0x81 relay (GUI / watch read these)
            auto pit = stats::g_peers.find(sid);
            if (pit != stats::g_peers.end()) { pit->second.injSends++; pit->second.injBytes += add; pit->second.injRecords += g_r18.cnt.entriesAdded - r18ent0; }
            relay::g_injSends++; relay::g_injBytes += add; relay::g_injRecords += g_r18.cnt.entriesAdded - r18ent0;
            if (owned) free(owned);
            owned = s5; outp = s5; outcub = nc;
            if (g_r18.cnt.msgs % 500 == 1)
                logf("== relay18: msgs=%llu entries=%llu bytes=%llu started=%llu stopped=%llu active=%d refused=%llu (peer %llu, tick %u) ==\n",
                     (unsigned long long)g_r18.cnt.msgs, (unsigned long long)g_r18.cnt.entriesAdded, (unsigned long long)g_r18.cnt.bytesAdded,
                     (unsigned long long)g_r18.cnt.pairsStarted, (unsigned long long)g_r18.cnt.pairsStopped, relay18::active_pairs(g_r18),
                     (unsigned long long)g_r18.cnt.refusedAppends, (unsigned long long)sid, tick);
        }
        LeaveCriticalSection(&g_cs);
    }
    if (t18hit) {
        uint32_t nc = 0;
        uint8_t* s2 = apply_t18(t18d, t18e, outp, outcub, nc);
        EnterCriticalSection(&g_cs);
        if (s2) {
            if (owned) free(owned);
            owned = s2; outp = s2; outcub = nc;
            logf("== debug.t18 %s applied: peer=%llu veh=%u tick=%u X=%u flag=%u bodies=%d value=%g (%u -> %u B) ==\n", t18d.kind.c_str(),
                 (unsigned long long)sid, t18d.vid, *reinterpret_cast<const uint32_t*>(body + 8), t18e.gap, t18e.flag, t18e.bodyCount, t18d.value, cub, nc);
        } else logf("== debug.t18 %s REFUSED (edited copy no longer walks): peer=%llu veh=%u, original sent ==\n", t18d.kind.c_str(), (unsigned long long)sid, t18d.vid);
        logflush();
        LeaveCriticalSection(&g_cs);
    }
    if (t18addHit) {                                               // dense: append the predicted entry
        uint32_t nc = 0;
        uint8_t* s3 = t18_append_entry(outp, outcub, t18add.data(), (int)t18add.size(), nc);
        EnterCriticalSection(&g_cs);
        auto it = g_t18dbg.find(sid);
        if (s3) {
            if (owned) free(owned);
            owned = s3; outp = s3; outcub = nc;
            if (it != g_t18dbg.end() && (it->second.appended++ % 50) == 0) {   // thinned: one line per 50
                double y = 0; rec::Entry18 e0{ 0, 0, 0, (uint16_t)rec::U16(t18add.data(), (int)t18add.size(), 8), (uint16_t)rec::U16(t18add.data(), (int)t18add.size(), 10), 0, (int)t18add.size() };
                int o = rec::t18_body_off(e0, e0.heavy); double p[3]; memcpy(p, t18add.data() + o + 16, 24); y = p[1];
                logf("== debug.t18 dense appended #%d: peer=%llu veh=%u tick=%u X=%g pos=(%.2f %.2f %.2f) rewritten=%d skipped=%d (%u -> %u B) ==\n",
                     it->second.appended, (unsigned long long)sid, it->second.vid, *reinterpret_cast<const uint32_t*>(body + 8), it->second.value,
                     p[0], y, p[2], it->second.rewritten, it->second.skipped, cub, nc);
                logflush();
            }
        } else {
            if (it != g_t18dbg.end()) it->second.skipped++;
            logf("== debug.t18 dense REFUSED (appended copy no longer walks): peer=%llu, original sent ==\n", (unsigned long long)sid); logflush();
        }
        LeaveCriticalSection(&g_cs);
    }
    int32_t rc = deliver(self, id, sid, outp, outcub, flags, ch);
    if (owned) free(owned);
    EnterCriticalSection(&g_cs);                                   // what Steam made of it (EResult, 1 = OK)
    stats::RcCount& rcc = stats::g_sendRc[rc]; rcc.calls++; rcc.bytes += cub;
    if (r18sent && rc != 1) relay18::rollback(g_r18, sid, tick);   // not sent: the start snap / stop must go out again
    if (rc != 1) {
        auto pit = stats::g_peers.find(sid);
        if (pit != stats::g_peers.end()) { pit->second.sendFail++; pit->second.sendFailBytes += cub; pit->second.lastFailRc = rc; }
    }
    LeaveCriticalSection(&g_cs);
    return rc;
}

static int32_t Hooked_Recv(void* self, int32_t ch, SteamNetworkingMessage_t** ppOut, int32_t nMax) {
    InFlight guard;
    int32_t got = g_origRecv(self, ch, ppOut, nMax);   // fills ppOut with already-decrypted msgs
    if (got > 0 && ppOut) {
        EnterCriticalSection(&g_cs);
        uint64_t now = GetTickCount64();
        for (int32_t i = 0; i < got; ++i) {
            SteamNetworkingMessage_t* m = ppOut[i];
            if (!m) continue;
            uint64_t n = ++g_seq, sid = peer_id(&m->m_identityPeer);
            cap_event(1, n, sid, m->m_nChannel, m->m_nFlags, m->m_pData, (uint32_t)m->m_cbSize);
            stats::Peer& ps = stats::touch(sid, now);
            ps.recvCount++; ps.recvBytes += (uint64_t)m->m_cbSize;
            // Client stream (ch0 msgType=3, single-frame): walk it for the understanding KPI and pick
            // the player's world position out of 0x2F. Passive — nothing on the recv path is modified.
            const uint8_t* b = static_cast<const uint8_t*>(m->m_pData); uint32_t cub = (uint32_t)m->m_cbSize;
            if (m->m_nChannel == 0 && cub >= 22 && *reinterpret_cast<const uint32_t*>(b) == 0) {
                const uint8_t* body = b + 8; int blen = (int)cub - 8;
                // Join request (msgType=1, protocol/transport.md): u16 n · name[n] first. Sent on every join
                // attempt (again after a password prompt), so a rejoin under a new name overwrites.
                if (rec::U32(body, blen, 0) == 1 && rec::U32(body, blen, 4) == 1) {
                    int n = body[8] | (body[9] << 8);
                    if (n > 0 && n <= 64 && 10 + n <= blen) learn_name(sid, ps, clean_name(body + 10, n), "join");
                    tiles::reset(sid, now);                  // new client session: its tile set starts empty
                    relay18::reset_peer(g_r18, sid);         // ... and it has seen no relay18 start snap (timeouts send no ch15 close)
                }
                if (rec::U32(body, blen, 0) == 1 && rec::U32(body, blen, 4) == 3) {
                    ps.type3++;
                    rec::Walk w = rec::walk_client(body, blen);
                    if (w.full) ps.rwalkFull++; else { ps.rwalkPartial++; dump_walkfail(1, n, sid, m->m_nChannel, m->m_nFlags, w, b, cub); }
                    if (w.first81 >= 0 && w.first81 + 56 <= blen) {
                        memcpy(&ps.px, body + w.first81 + 28, 8); memcpy(&ps.py, body + w.first81 + 36, 8); memcpy(&ps.pz, body + w.first81 + 44, 8);
                        ps.posMs = now;
                        relay::observe_pose(sid, ps.px, ps.py, ps.pz);   // distance LOD input (relay.h nat_gap_of)
                        freeze::on_pose(sid, ps.px, ps.py, ps.pz, rec::U32(body, blen, w.first81 + 52), now);
                    }
                    // vehicle definition handshake: 0x1B request / 0x29 loaded (both tag+3 · u32 vehId)
                    for (int i = 0, off = 14; i < w.walked && off < blen; i++) {
                        int L = rec::decode_client_len(body, blen, off); if (L <= 0) break;
                        if (body[off] == 0x1B) freeze::on_defreq(sid, rec::U32(body, blen, off + 4), now);
                        else if (body[off] == 0x29) freeze::on_defack(sid, rec::U32(body, blen, off + 4), now);
                        else if (body[off] == 0x28)     // tile ack: i32 x · i32 z
                            tiles::on_ack(sid, (int32_t)rec::U32(body, blen, off + 4), (int32_t)rec::U32(body, blen, off + 8), now);
                        else if (body[off] == 0x02) {   // chat line: u16 n · text (L = 6 + n, walk-checked)
                            int tn = (int)rec::U16(body, blen, off + 4);
                            on_chat_line(sid, body + off + 6, tn);
                            on_chat_cmd(sid, ps, body + off + 6, tn, now);
                        }
                        else if (body[off] == 0x34) {   // heartbeat: u32 clientTick · u32 0 · u32 clientTps · u32 framesBehind
                            ps.cliTick = rec::U32(body, blen, off + 4); ps.cliTps = rec::U32(body, blen, off + 12);
                            ps.cliBehind = rec::U32(body, blen, off + 16); ps.hbMs = now;
                            ps.tickLag = ps.lastTick > ps.cliTick ? ps.lastTick - ps.cliTick : 0;
                        }
                        off += L;
                    }
                    int verdict = freeze::check(sid, now, relay::g_cfg.freezePoseMs, relay::g_cfg.freezeDefMs);
                    if (verdict) freeze_report(sid, verdict, now);
                }
            }
        }
        LeaveCriticalSection(&g_cs);
    }
    return got;
}

// ---- capture control (capture.start / capture.stop / capture.mark) ----
// Roll a fresh .swcap file. Caller must hold g_cs. Filename carries ms so rapid restarts differ.
static void open_cap() {
    if (g_cap) { fflush(g_cap); fclose(g_cap); g_cap = nullptr; }
    SYSTEMTIME st; GetLocalTime(&st);
    char suffix[MAX_PATH];
    _snprintf_s(suffix, _TRUNCATE, "captures\\session_%04d%02d%02d_%02d%02d%02d_%03d.swcap",
                st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond, st.wMilliseconds);
    BasePath(g_capPath, kPathMax, suffix);
    g_cap = u8path::fopen(g_capPath, "wb");
    g_capBytes = 0;
    if (g_cap) fwrite("SWCAP\x02", 1, 6, g_cap); else g_capPath[0] = 0;
    logf("== capture file: %s ==\n", g_capPath); logflush();
}
static void close_cap() {                 // caller must hold g_cs
    if (g_cap) { fflush(g_cap); fclose(g_cap); g_cap = nullptr; }
    g_capPath[0] = 0;
}

// Marker event: same container layout, dir=2. steamId field carries the marker ordinal; no payload.
// Lets you annotate "I did action X now" while playing; `swcap marks` lists them on the t+ms clock.
// Returns the marker ordinal or 0 when not capturing. Caller must hold g_cs.
static uint64_t write_marker() {
    if (!(g_capturing && g_cap)) return 0;
    uint8_t dir = 2; uint64_t seq = ++g_seq, t = GetTickCount64(), mid = ++g_markCount;
    int32_t ch = 0, flags = 0; uint32_t cub = 0, stored = 0;
    fwrite(&dir, 1, 1, g_cap); fwrite(&seq, 8, 1, g_cap); fwrite(&t, 8, 1, g_cap);
    fwrite(&mid, 8, 1, g_cap); fwrite(&ch, 4, 1, g_cap); fwrite(&flags, 4, 1, g_cap);
    fwrite(&cub, 4, 1, g_cap); fwrite(&stored, 4, 1, g_cap);
    fflush(g_cap);
    logf("== MARK #%llu (seq %llu) ==\n", (unsigned long long)mid, (unsigned long long)seq);
    logflush();
    return mid;
}

// Load swhook.ini from the DLL dir. Missing file = keep defaults. Logs the effective values so a
// live capture records the config used. Caller must hold g_cs.
static int load_relay_config() {
    char ini[kPathMax];
    int n = relay::load_config_file(BasePath(ini, kPathMax, "swhook.ini"));
    if (n < 0) logf("== config: no swhook.ini, using defaults ==\n");
    else       logf("== config: swhook.ini loaded (%d keys) ==\n", n);
    logf("  ");
    for (const relay::CfgField& f : relay::kCfgFields) {
        char v[64]; relay::fmt_cfg(f, v, sizeof v);
        logf(" %s=%s", f.name, v);
    }
    logf("\n");
    logflush();
    return n;
}

// ---- IPC command handlers ----
// Every handler runs on an IPC client thread; anything touching hook state takes g_cs.
static void write_config(json::JsonW& w) {
    w.key("config").obj();
    for (const relay::CfgField& f : relay::kCfgFields) w.kv(f.name, relay::get_cfg(f));
    w.end();
}
// Steam's values for the status reply: read without g_cs (Steam takes its own lock inside)
static thread_local steamcfg::Values t_steamNow;
static thread_local bool t_steamNowOk = false;
static void write_status(json::JsonW& w) {
    uint64_t now = GetTickCount64();
    w.kv("version", SWHOOK_VERSION).kv("protocol", SWHOOK_IPC_PROTOCOL);
    w.kv("pid", (unsigned)GetCurrentProcessId()).kv("uptimeMs", now - g_startMs).kv("nowMs", now);
    w.kvb("hooked", g_hooked).kv("hookError", g_hookError);
    w.kv("host", g_hostKind);
    {   // Steam's live global send buffer / rate (steamcfg.h), read by ipc_handle before it took g_cs
        const steamcfg::Values& v = t_steamNow;
        w.key("steamNet").obj().kvb("ready", steamcfg::g_ready);
        if (t_steamNowOk) w.kv("sendBufferSize", v.buffer).kv("sendRateMin", v.rateMin).kv("sendRateMax", v.rateMax);
        if (steamcfg::g_defKnown) w.kv("defaultSendBufferSize", steamcfg::g_def.buffer).kv("defaultSendRate", steamcfg::g_def.rateMax);
        if (steamcfg::g_err[0]) w.kv("error", steamcfg::g_err);
        w.end();
    }
    w.key("sendResults").obj();                                    // EResult → {calls, bytes}
    for (auto& r : stats::g_sendRc)
        w.key(std::to_string(r.first).c_str()).obj().kv("calls", r.second.calls).kv("bytes", r.second.bytes).end();
    w.end();
    w.kvb("relay", g_relay).kvb("capturing", g_capturing && g_cap != nullptr).kvb("mutate", g_mutate);
    w.kv("captureFile", g_capPath).kv("captureBytes", g_capBytes).kv("logFile", g_logPath).kv("walkFailFile", g_wfPath);
    w.kv("ipcPort", ipc::g_port).kv("ipcClients", (int)ipc::g_clients).kv("ipcRequests", (int)ipc::g_requests);
    w.kv("peerCount", (int)stats::g_peers.size()).kv("vehicleCount", (int)relay::g_veh.size());
    w.key("walk").obj()
        .kv("type8", g_stType8).kv("full", g_stFull).kv("partial", g_stPartial)
        .kv("appendOk", g_stAppendOk).kv("appendBad", g_stAppendBad)
        .kv("dumped", stats::g_walkFailDumped).end();
    w.key("inject").obj()
        .kv("sends", relay::g_injSends).kv("appended", relay::g_injRecords)
        .kv("rewritten", relay::g_rewrites).kv("bytes", relay::g_injBytes).end();
    w.key("relay18").obj().kvb("on", g_relay).kv("activePairs", relay18::active_pairs(g_r18))
        .kv("pairsStarted", g_r18.cnt.pairsStarted).kv("pairsStopped", g_r18.cnt.pairsStopped)
        .kv("snapsStart", g_r18.cnt.snapsStart).kv("snapsStop", g_r18.cnt.snapsStop)
        .kv("entriesAdded", g_r18.cnt.entriesAdded).kv("bytesAdded", g_r18.cnt.bytesAdded).kv("msgs", g_r18.cnt.msgs)
        .kv("ch2Rewrites", g_r18.cnt.ch2Rewrites).kv("ch2Frames", g_r18.cnt.ch2Frames)
        .kv("refusedAppends", g_r18.cnt.refusedAppends).kv("budgetSkips", g_r18.cnt.budgetSkips)
        .kv("paused", g_r18.cnt.paused).kv("stopNoTemplate", g_r18.cnt.stopNoTemplate).kv("stopUnsent", g_r18.cnt.stopUnsent).kv("rollbacks", g_r18.cnt.rollbacks).kv("idleResets", g_r18.cnt.idleResets).kv("deferredSameTick", g_r18.cnt.deferredSameTick)
        .kv("sameTickNative", g_r18.cnt.sameTickNative).kv("nativeEntries", g_r18.cnt.nativeEntries)
        .kv("stopOff", g_r18.cnt.stopWhy[1]).kv("stopNatX", g_r18.cnt.stopWhy[2])
        .kv("stopStale", g_r18.cnt.stopWhy[3]).kv("stopIsrc", g_r18.cnt.stopWhy[4]).end();
    w.kv("seq", g_seq).kv("marks", g_markCount).kv("freezeEvents", freeze::g_events);
    w.key("addon").obj()
        .kvb("offsetKnown", addon::g_kKnown).kv("offset", addon::g_k).kv("source", addon::source_name())
        .kvb("matchedKnown", addon::g_kMatchKnown).kv("matchedOffset", addon::g_kMatch)
        .kvb("arrivalKnown", addon::g_kArrKnown).kv("arrivalOffset", addon::g_kArr).kv("disagree", addon::g_disagree)
        .kv("lastTc", (unsigned)addon::g_lastTc)
        .kv("batches", addon::g_batches).kv("samples", addon::g_samples).kv("fed", addon::g_fed)
        .kv("bad", addon::g_bad).kv("votes", addon::g_voteCount).kv("resets", addon::g_resets)
        .kv("staleBatches", addon::g_staleBatches).kv("epChanges", addon::g_epChanges).kv("fakeExpired", addon::g_fakeExpired)
        .kv("aliasRecords", relay::g_aliasRecords)
        .kv("aliasSnaps", relay::g_aliasSnaps)
        .kv("aliasCacheStarts", relay::g_aliasCacheStarts)
        .kv("parked", (uint64_t)relay::g_park.size())
        .kv("parkRecords", relay::g_parkRecords)
        .kvb("kindsKnown", relay::g_kindsKnown).kv("kindUpdates", relay::g_kindUpdates)
        .kv("kindSkipped", relay::g_kindSkipped).kv("kindDropped", relay::g_kindDropped)
        .kv("kindVehicles", (unsigned)relay::g_kindOf.size())
        .kv("standby", (unsigned)relay::g_standby.size())
        .kv("standbyRecords", relay::g_standbyRecords);
    w.key("alias").arr();
    for (auto& a : relay::g_alias) w.arr().num((unsigned)a.first).num((unsigned)a.second).end();
    w.end();
    // turret / gun prototype (relay.h body_*): errors = addon prediction vs native 0x81, before each re-measure
    w.key("bodies").obj()
        .kv("sync", relay::g_cfg.bodySync).kv("tracks", (unsigned)relay::g_bodies.size())
        .kv("samples", relay::g_bodySamples).kv("measured", relay::g_bodyMeasured)
        .kv("writes", relay::g_bodyWrites).kv("built", relay::g_bodyBuilt).kv("checks", relay::g_bodyErrN)
        .kv("pending", (unsigned)relay::g_bodyPending.size()).kv("pendingDropped", relay::g_bodyPendingDropped).kv("rejected", relay::g_bodyRejected).kv("resets", relay::g_bodyResets)
        .kv("errPosAvg", relay::g_bodyErrN ? relay::g_bodyErrPosSum / relay::g_bodyErrN : 0.0)
        .kv("errAngAvg", relay::g_bodyErrN ? relay::g_bodyErrAngSum / relay::g_bodyErrN : 0.0)
        .kv("errPosMax", relay::g_bodyErrPosMax).kv("errAngMax", relay::g_bodyErrAngMax);
    w.key("list").arr();
    {
        int k = 0;
        for (auto& kv : relay::g_bodies) {
            if (k++ >= 64) break;
            const relay::BodyTrack& b = kv.second;
            w.obj().kv("veh", (unsigned)kv.first.first).kv("body", kv.first.second).kvb("offKnown", b.offKnown)
                .kv("offX", b.off[0]).kv("offY", b.off[1]).kv("offZ", b.off[2]).kv("measured", b.measured)
                .kv("errPos", b.errPos).kv("errAng", b.errAng).kv("okRun", b.okRun).kv("missRun", b.missRun).kv("rejected", b.rejected).kv("resets", b.resets)
                .kv("lastT", (unsigned)(b.n ? relay::body_latest(b).t : 0)).end();
        }
    }
    w.end();
    // what each client is shown vs the true body angle (server's own type-2, before rewrites); degrees
    w.key("view").arr();
    {
        int k = 0;
        for (auto& kv : relay::g_bodyView) {
            if (k++ >= 64) break;
            const relay::BodyView& v = kv.second;
            w.obj().kv("veh", (unsigned)std::get<0>(kv.first)).kv("body", std::get<1>(kv.first)).kv("peer", std::get<2>(kv.first))
                .kv("nat2", v.nat2).kv("nat0", v.nat0).kv("n", v.n).kv("last", v.last).kv("avg", v.n ? v.sum / v.n : 0.0).kv("max", v.max)
                .kv("stillN", v.stillN).kv("stillLast", v.stillLast).kv("stillAvg", v.stillN ? v.stillSum / v.stillN : 0.0).kv("stillMax", v.stillMax).end();
        }
    }
    w.end();
    // what each client was actually sent (native type 2 or our near-client write) vs the true body angle
    w.kv("near", relay::g_bodyNear);
    // players who turned the gun rewrite on (`?bs on`); everyone else gets the server's bodies as they are
    w.key("players").arr();
    for (uint64_t sid : relay::g_bodyPeers) {
        auto pit = stats::g_peers.find(sid);
        w.obj().kv("peer", sid).kv("name", pit != stats::g_peers.end() ? pit->second.name : std::string()).end();
    }
    w.end();
    w.key("shown").arr();
    {
        int k = 0;
        for (auto& kv : relay::g_bodyShown) {
            if (k++ >= 64) break;
            const relay::BodyShown& v = kv.second;
            w.obj().kv("veh", (unsigned)std::get<0>(kv.first)).kv("body", std::get<1>(kv.first)).kv("peer", std::get<2>(kv.first))
                .kv("n", v.n).kv("last", v.last).kv("avg", v.n ? v.sum / v.n : 0.0).kv("max", v.max)
                .kv("stillN", v.stillN).kv("stillAvg", v.stillN ? v.stillSum / v.stillN : 0.0).kv("stillMax", v.stillMax).end();
        }
    }
    w.end();
    w.end();
    {
        int64_t am; int as;
        bool have = addon::arrival_mode(am, as);
        w.key("arrival").obj().kv("samples", addon::g_arrSamples).kv("skipped", addon::g_arrSkipped)
         .kv("window", addon::g_nArr).kv("support", as);
        if (have) w.kv("offset", am);
        w.key("hist").obj();
        std::map<int64_t, int> h; for (int i = 0; i < addon::g_nArr; i++) h[addon::g_arr[i]]++;
        for (auto& kv : h) { char k[24]; snprintf(k, sizeof k, "%lld", (long long)kv.first); w.kv(k, kv.second); }
        w.end().end();
    }
    w.end();
}
static void write_peers(json::JsonW& w) {
    uint64_t now = GetTickCount64();
    stats::expire(now);
    w.key("peers").arr();
    for (auto& kv : stats::g_peers) {
        const stats::Peer& p = kv.second;
        int vehs = 0; for (auto& g : relay::g_natGap) if (g.first.first == kv.first) vehs++;
        bool connected = p.connected && now - p.lastSeenMs <= stats::kSilentMs;
        w.obj().kv("steamId", kv.first).kv("name", p.name).kvb("connected", connected)
         .kv("firstSeenMs", p.firstSeenMs).kv("lastSeenMs", p.lastSeenMs).kv("lastTick", p.lastTick)
         .kv("sendCount", p.sendCount).kv("sendBytes", p.sendBytes)
         .kv("sendFail", p.sendFail).kv("sendFailBytes", p.sendFailBytes).kv("lastFailRc", p.lastFailRc)
         .kv("recvCount", p.recvCount).kv("recvBytes", p.recvBytes)
         .kv("injSends", p.injSends).kv("injBytes", p.injBytes).kv("injRecords", p.injRecords)
         .kv("type8", p.type8).kv("walkFull", p.walkFull).kv("walkPartial", p.walkPartial)
         .kv("vehicles", vehs)
         .kv("type3", p.type3).kv("rwalkFull", p.rwalkFull).kv("rwalkPartial", p.rwalkPartial)
         .kv("route", p.relayed == 1 ? "relay" : p.relayed == 0 ? "direct" : "unknown").kv("connState", p.connState);
        if (p.hbMs) w.key("sync").obj().kv("clientTick", p.cliTick).kv("clientTps", p.cliTps)
                       .kv("framesBehind", p.cliBehind).kv("tickLag", p.tickLag).kv("hbMs", p.hbMs).end();
        if (p.posMs) w.key("pos").arr().num(p.px).num(p.py).num(p.pz).end().kv("posMs", p.posMs);
        auto fit = freeze::g_peers.find(kv.first);
        if (fit != freeze::g_peers.end()) {
            const freeze::Peer& f = fit->second;
            w.key("freeze").obj()
             .kv("frozenSinceMs", f.frozenSinceMs).kv("reason", f.reason).kv("events", f.events)
             .kv("poseVeh", (unsigned)f.poseVeh).kv("poseStaticMs", f.poseMs ? now - f.staticSinceMs : 0)
             .kv("defReqs", f.defReqs).kv("defAcks", f.defAcks).kv("unackedMs", freeze::oldest_unacked_ms(f, now));
            w.key("pendingDefs").arr(); for (auto& d : f.pending) w.num((double)d.first); w.end();
            w.end();
        }
        w.end();
    }
    w.end();
}
static void write_vehicles(json::JsonW& w) {
    w.key("vehicles").arr();
    for (auto& kv : relay::g_veh) {
        const relay::Veh& v = kv.second;
        if (!v.has) continue;
        w.obj().kv("id", (unsigned)kv.first).kv("tick", (unsigned)v.curT)
         .key("pos").arr().num(v.cx).num(v.cy).num(v.cz).end()
         .key("rot").arr().num((double)v.cq[0]).num((double)v.cq[1]).num((double)v.cq[2]).num((double)v.cq[3]).end()
         .kv("srcGap", v.srcGap);   // I_src: EMA of ticks between fresh samples (0 = unknown)
        if (v.addonT) w.kv("addonTick", (unsigned)v.addonT);   // last addon.poses sample (world tick)
        // where the held pose came from: "addon" (WebMap addon.poses) or "native" (server 0x81);
        // template = a native record exists, so the vehicle can be appended to clients
        w.kv("src", (v.addonT != 0 && v.curT == v.addonT) ? "addon" : "native").kv("template", v.len > 0);
        // fake_missile role: alias (on a missile), park (under a ship), standby (500 m below its pose)
        uint32_t fid = kv.first;
        if (relay::is_aliased(fid)) {
            uint32_t tid = 0; for (auto& x : relay::g_alias) if (x.first == fid) tid = x.second;
            w.kv("fake", relay::g_park.count(fid) ? "park" : "alias").kv("fakeTarget", (unsigned)tid);
        } else if (relay::g_standby.count(fid)) w.kv("fake", "standby");
        auto grp = relay::g_group.find(kv.first);
        if (grp != relay::g_group.end()) w.kv("group", (unsigned)grp->second);   // absent: spawned before we hooked
        // which recipients see this vehicle, and how coarsely (native gap in ticks = distance proxy)
        w.key("feeds").arr();
        for (auto& g : relay::g_natGap) if (g.first.second == kv.first)
            w.obj().kv("steamId", g.first.first).kv("gap", (unsigned)g.second)
             .kv("mode", relay::feed_mode(g.first.first, kv.first, g_relay))
             .kv("every", (unsigned)(g_relay ? relay::feed_every(g.first.first, kv.first) : g.second)).end();
        w.end();
        w.end();
    }
    w.end();
}

static void* swap_slot(int index, void* repl);   // defined with the install code below

// ---- unload (development aid) ----
// Restores the vtable, waits for in-flight hook calls to drain, tears down IPC and files, then
// unmaps the DLL from a thread of its own so the next `swctl inject` loads fresh code without a
// server restart. Ordering matters: nothing that could still be running (game threads inside the
// hooks, IPC threads) may exist when FreeLibraryAndExitThread runs. The residual risk — a game
// thread that read the old slot value and got descheduled for longer than the grace period — is
// accepted for a development tool; players are not disconnected by this.
static DWORD WINAPI UnloadThread(LPVOID) {
    Sleep(50);                                              // let the "ok" reply leave the socket
    if (g_hooked && g_vtable) {
        swap_slot(kVT_SendMessageToUser, (void*)g_origSend);
        swap_slot(kVT_ReceiveMessagesOnChannel, (void*)g_origRecv);
        g_hooked = false;
    }
    {   // put Steam's own send buffer / rate back: the values outlive the DLL otherwise
        std::string what = steamcfg::restore();
        if (!what.empty()) { EnterCriticalSection(&g_cs); logf("== steam net (unload): %s ==\n", what.c_str()); LeaveCriticalSection(&g_cs); }
    }
    ULONGLONG t0 = GetTickCount64();
    while (g_inflight > 0 && GetTickCount64() - t0 < 5000) Sleep(5);
    Sleep(500);                                             // grace for a thread already past the slot read
    g_stopping = true;
    bool ipcClean = ipc::stop(3000);
    bool workerDone = !g_workerThread || WaitForSingleObject(g_workerThread, 3000) == WAIT_OBJECT_0;
    if (g_workerThread) { CloseHandle(g_workerThread); g_workerThread = nullptr; }
    EnterCriticalSection(&g_cs);
    logf("== unload: hooks restored, inflight=%ld, ipc %s, worker %s ==\n", g_inflight,
         ipcClean ? "stopped" : "TIMEOUT (leaking DLL)", workerDone ? "exited" : "STUCK (leaking DLL)");
    logflush();
    if (g_cap) { fclose(g_cap); g_cap = nullptr; }
    if (g_wf)  { fclose(g_wf);  g_wf  = nullptr; }
    if (g_log) { fclose(g_log); g_log = nullptr; }
    LeaveCriticalSection(&g_cs);
    if (g_instMutex) { CloseHandle(g_instMutex); g_instMutex = nullptr; }
    if (!ipcClean || !workerDone || g_inflight > 0) return 0;   // a thread may still run our code: stay mapped
    DeleteCriticalSection(&g_cs);
    FreeLibraryAndExitThread(g_hmod, 0);
}

// Push steamSendBuffer / steamSendRate to Steam (no-op until steamcfg::init ran, refused after unload's
// restore). Called without g_cs: Steam takes its own lock inside, and our send hook may hold g_cs while
// calling into Steam. Applies are serialized by g_steamApplyMu and each one reads the config only after
// taking it, so concurrent config.set / reload / startup always end with Steam holding the latest values.
static std::mutex g_steamApplyMu;
static std::string steam_apply(const char* why) {
    std::lock_guard<std::mutex> lk(g_steamApplyMu);
    EnterCriticalSection(&g_cs);
    int buffer = relay::g_cfg.steamSendBuffer, rate = relay::g_cfg.steamSendRate;
    LeaveCriticalSection(&g_cs);
    std::string what = steamcfg::apply(buffer, rate);
    if (what.empty()) return what;
    EnterCriticalSection(&g_cs);
    logf("== steam net (%s): %s ==\n", why, what.c_str()); logflush();
    LeaveCriticalSection(&g_cs);
    return what;
}

static std::string ipc_handle(const std::string& line) {
    std::string cmd;
    json::JsonW w; w.obj();
    if (!json::get_str(line.c_str(), "cmd", cmd)) {
        w.kvb("ok", false).kv("error", "missing cmd").end(); return w.out;
    }
    std::string id; if (json::get_str(line.c_str(), "id", id)) w.kv("id", id);   // echoed for clients that pipeline

    t_steamNowOk = cmd == "status" && steamcfg::current(t_steamNow);
    bool steamApply = false;   // config changed: push steamSendBuffer / steamSendRate to Steam after g_cs is released
    EnterCriticalSection(&g_cs);
    if (cmd == "ping" || cmd == "version") {
        w.kvb("ok", true).kv("version", SWHOOK_VERSION).kv("protocol", SWHOOK_IPC_PROTOCOL)
         .kv("pid", (unsigned)GetCurrentProcessId()).kvb("hooked", g_hooked);
    } else if (cmd == "status") {
        w.kvb("ok", true); write_status(w); write_config(w);
    } else if (cmd == "stats.get") {
        w.kvb("ok", true); write_status(w); write_peers(w);
    } else if (cmd == "peers.get") {
        w.kvb("ok", true).kv("nowMs", GetTickCount64()); write_peers(w);
    } else if (cmd == "vehicles.get") {
        w.kvb("ok", true).kv("nowMs", GetTickCount64()); write_vehicles(w);
    } else if (cmd == "addon.poses") {
        int fed = 0, n = addon::on_batch(line.c_str(), g_worldTick, fed);
        if (n < 0) w.kvb("ok", false).kv("error", "need tc and data[[id,x,y,z,qx,qy,qz,qw],...]");
        else w.kvb("ok", true).kv("records", n).kv("fed", fed).kvb("offsetKnown", addon::g_kKnown).kv("offset", addon::g_k);
    } else if (cmd == "bodysync.peer") {
        // per-player turret / gun sync (same as that player's ?bs on / ?bs off); without "enabled" it only reports
        std::string ps; double pd = 0; uint64_t sid = 0;
        if (json::get_str(line.c_str(), "peer", ps)) sid = _strtoui64(ps.c_str(), nullptr, 10);
        else if (json::get_num(line.c_str(), "peer", pd) && pd > 0) sid = (uint64_t)pd;
        bool en;
        if (!sid) w.kvb("ok", false).kv("error", "need peer (SteamID64)");
        else {
            if (json::get_bool(line.c_str(), "enabled", en)) {
                set_body_peer(sid, en ? 1 : 0);
                logf("== bs: peer=%llu set -> %d (ipc) ==\n", (unsigned long long)sid, en ? 1 : 0);
            }
            w.kvb("ok", true).kv("peer", std::to_string(sid)).kvb("enabled", relay::g_bodyPeers.count(sid) > 0)
             .kvb("bodySync", relay::g_cfg.bodySync != 0);
        }
    } else if (cmd == "addon.kinds") {
        int n = addon::on_kinds(line.c_str());
        w.kvb("ok", true).kv("vehicles", n);
    } else if (cmd == "relay.set" || cmd == "mutate.set") {
        bool en;
        if (!json::get_bool(line.c_str(), "enabled", en)) { w.kvb("ok", false).kv("error", "missing enabled"); }
        else {
            if (cmd == "relay.set") { g_relay = en; logf("== RELAY inject %s (ipc) ==\n", en ? "ON" : "OFF"); }
            else                    { g_mutate = en; logf("== MUTATE demo %s (ipc) ==\n", en ? "ON" : "OFF"); }
            logflush();
            w.kvb("ok", true).kvb("relay", g_relay).kvb("mutate", g_mutate);
        }
    } else if (cmd == "capture.start") {
        open_cap(); g_capturing = g_cap != nullptr;
        w.kvb("ok", g_capturing).kv("captureFile", g_capPath);
    } else if (cmd == "capture.stop") {
        g_capturing = false; close_cap();
        w.kvb("ok", true);
    } else if (cmd == "capture.mark") {
        uint64_t m = write_marker();
        w.kvb("ok", m != 0).kv("mark", m);
        if (!m) w.kv("error", "not capturing");
    } else if (cmd == "config.get") {
        w.kvb("ok", true); write_config(w);
        w.key("fields").arr();
        for (const relay::CfgField& f : relay::kCfgFields)
            w.obj().kv("name", f.name).kv("type", f.isInt ? "int" : "double").kvb("startupOnly", f.startupOnly).kv("help", f.help).end();
        w.end();
    } else if (cmd == "config.set") {
        std::string key; double val;
        if (!json::get_str(line.c_str(), "key", key) || !json::get_num(line.c_str(), "value", val))
            w.kvb("ok", false).kv("error", "need key and value");
        else if (!relay::set_cfg(key.c_str(), val))
            w.kvb("ok", false).kv("error", "unknown key");
        else {
            const relay::CfgField* f = relay::find_field(key.c_str());
            double eff = f ? relay::get_cfg(*f) : val;
            relay::kind_sweep(false);                     // addonPoses / a kind turned off: drop addon-fed poses now
            logf("== config.set %s=%g (ipc) ==\n", key.c_str(), eff); logflush();
            steamApply = !strncmp(key.c_str(), "steamSend", 9);   // only the Steam keys answer with steamNet
            w.kvb("ok", true).kv("key", key).kv("value", eff).kvb("startupOnly", f ? f->startupOnly : false);
        }
    } else if (cmd == "config.reload") {
        int n = load_relay_config();
        relay::kind_sweep(false);
        steamApply = true;   // reload re-applies silently below (no steamNet field in the reply)
        w.kvb("ok", n >= 0).kv("keys", n); write_config(w);
        if (n < 0) w.kv("error", "swhook.ini not found");
    } else if (cmd == "debug.hold" || cmd == "debug.release") {
        uint64_t sid = 0; double ms = 5000;
        if (!json::get_u64(line.c_str(), "peer", sid) || !sid) { w.kvb("ok", false).kv("error", "missing peer"); }
        else if (cmd == "debug.release") {
            auto it = g_hold.find(sid);
            if (it == g_hold.end()) w.kvb("ok", false).kv("error", "no hold on that peer");
            else { w.kvb("ok", true).kv("peer", sid).kv("dropped", it->second.msgs); hold_end(it, "released early"); }
        } else {
            json::get_num(line.c_str(), "ms", ms);
            if (ms < 0) ms = 0; if (ms > 60000) ms = 60000;
            uint64_t now = GetTickCount64();
            bool fresh = !g_hold.count(sid);
            Hold& h = g_hold[sid];
            h.untilMs = now + (uint64_t)ms;
            if (fresh) h.startMs = now;
            logf("== debug.hold: peer=%llu for %.0f ms (%s, sends are dropped) ==\n", (unsigned long long)sid, ms, fresh ? "new" : "extended"); logflush();
            w.kvb("ok", true).kv("peer", sid).kv("ms", ms).kvb("extended", !fresh);
        }
    } else if (cmd == "say") {   // chat line to one peer (`peer`) or every connected peer (no `peer`), from "[SW_MultiSync]"
        std::string text; uint64_t peer = 0;
        json::get_str(line.c_str(), "text", text); json::get_u64(line.c_str(), "peer", peer);
        if (text.empty() || text.size() > 200) w.kvb("ok", false).kv("error", "text must be 1..200 bytes");
        else {
            int n = 0;
            EnterCriticalSection(&g_cs);
            for (auto& [psid, pp] : stats::g_peers)
                if ((peer == 0 && pp.connected) || psid == peer) { auto& q = g_say[psid]; if (q.size() < 8) { q.push_back(text); n++; } }
            logf("== say queued (ipc): peers=%d \"%s\" ==\n", n, text.c_str()); logflush();
            LeaveCriticalSection(&g_cs);
            w.kvb("ok", n > 0).kv("queued", n);
        }
    } else if (cmd == "debug.nudge") {
        // kind: "tp" (0x5E fast-travel to x,y,z — default: the player's last pose — + bare 0x09),
        //       "tile" (0x45 load handshake for the tile at x,z — default: the player's own tile),
        //       "unload" (0x46 tile unload for the same tile; the server does NOT know, so nothing reloads it),
        //       "reload" (0x46 now, then 0x45 for the same tile kReloadGapMs later — the forced tile reload probe),
        //       "raw" (hex = records back to back, count = how many recordCount must grow by)
        uint64_t sid = 0; std::string kind = "tp", hex; double x = 0, y = 0, z = 0, cnt = 1;
        json::get_str(line.c_str(), "kind", kind);
        if (!json::get_u64(line.c_str(), "peer", sid) || !sid) { w.kvb("ok", false).kv("error", "missing peer"); }
        else {
            auto sp = stats::g_peers.find(sid);
            bool havePose = sp != stats::g_peers.end() && sp->second.posMs;
            if (havePose) { x = sp->second.px; y = sp->second.py; z = sp->second.pz; }
            bool hx = json::get_num(line.c_str(), "x", x), hy = json::get_num(line.c_str(), "y", y), hz = json::get_num(line.c_str(), "z", z);
            Nudge nd; nd.kind = kind; std::string err;
            auto put32 = [&](uint32_t v) { nd.recs.insert(nd.recs.end(), reinterpret_cast<uint8_t*>(&v), reinterpret_cast<uint8_t*>(&v) + 4); };
            auto putf64 = [&](double v) { nd.recs.insert(nd.recs.end(), reinterpret_cast<uint8_t*>(&v), reinterpret_cast<uint8_t*>(&v) + 8); };
            if (kind == "tp") {
                if (!havePose && !(hx && hy && hz)) err = "no pose known for peer; pass x,y,z";
                else { put32(0x5E); putf64(x); putf64(y); putf64(z); nd.recs.push_back(1); put32(0x09); nd.count = 2; }
            } else if (kind == "tile" || kind == "unload" || kind == "reload") {
                if (!havePose && !(hx && hz)) err = "no pose known for peer; pass x,z";
                else {
                    int32_t tx = tile_of(x), tz = tile_of(z);
                    if (json::get_num(line.c_str(), "tileX", x)) tx = (int32_t)x;
                    if (json::get_num(line.c_str(), "tileZ", z)) tz = (int32_t)z;
                    if (kind == "tile") put_tile_load(nd.recs, tx, tz);
                    else                put_tile_unload(nd.recs, tx, tz);
                    if (kind == "reload") { put_tile_load(nd.follow, tx, tz); nd.followCount = 1; }
                    if (kind != "unload") tiles::on_inject(sid, tx, tz, GetTickCount64());
                    nd.count = 1;
                }
            } else if (kind == "raw") {
                json::get_num(line.c_str(), "count", cnt);
                if (!json::get_str(line.c_str(), "hex", hex) || hex.size() < 8 || hex.size() % 2) err = "need hex (even length, >= 4 bytes) and count";
                else {
                    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
                        unsigned v = 0; if (sscanf_s(hex.c_str() + i, "%2x", &v) != 1) { err = "bad hex"; break; }
                        nd.recs.push_back((uint8_t)v);
                    }
                    nd.count = (int)cnt;
                    // gate: the appended bytes must walk as `count` records with the server-side rules
                    if (err.empty()) {
                        int off = 0, n = 0;
                        while (off < (int)nd.recs.size()) { int L = rec::decode_len(nd.recs.data(), (int)nd.recs.size(), off); if (L <= 0) break; off += L; n++; }
                        if (off != (int)nd.recs.size()) err = "hex does not walk with the record rules";
                        else if (n != nd.count) err = "count mismatch: walked " + std::to_string(n) + " records";
                    }
                }
            } else err = "unknown kind (tp|tile|unload|reload|raw)";
            if (!err.empty()) w.kvb("ok", false).kv("error", err);
            else {
                g_nudge[sid] = nd;
                logf("== debug.nudge queued: peer=%llu kind=%s pos=(%.1f,%.1f,%.1f) %d records ==\n", (unsigned long long)sid, kind.c_str(), x, y, z, nd.count); logflush();
                w.kvb("ok", true).kv("peer", sid).kv("kind", kind).kv("records", nd.count).kv("bytes", (unsigned)nd.recs.size());
                if (kind == "tp") w.key("pos").arr().num(x).num(y).num(z).end();
            }
        }
    } else if (cmd == "debug.t18" || cmd == "debug.t18.clear") {
        uint64_t sid = 0; double veh = 0, val = 0, cnt = 1, ms = 30000; std::string kind;
        if (!json::get_u64(line.c_str(), "peer", sid) || !sid) { w.kvb("ok", false).kv("error", "missing peer"); }
        else if (cmd == "debug.t18.clear") { g_t18dense.erase(sid); w.kvb("ok", true).kvb("armed", g_t18dbg.erase(sid) > 0); }
        else {
            json::get_str(line.c_str(), "kind", kind); json::get_num(line.c_str(), "vehicle", veh);
            json::get_num(line.c_str(), "value", val); json::get_num(line.c_str(), "count", cnt); json::get_num(line.c_str(), "ms", ms);
            double pace = 0; json::get_num(line.c_str(), "pace", pace);
            uint64_t srcPeer = 0; json::get_u64(line.c_str(), "src", srcPeer);
            double snap = 0; json::get_num(line.c_str(), "snap", snap);
            std::string err;
            if (kind != "dup" && kind != "pos" && kind != "gap" && kind != "flag" && kind != "dense" && kind != "dense8") err = "kind must be dup|pos|gap|flag|dense|dense8";
            else if (veh < 1) err = "missing vehicle id";
            else if (kind == "gap" && (val < 1 || val > 65535)) err = "gap value must be 1..65535";
            else if ((kind == "dense" || kind == "dense8") && (pace < 0 || pace > 720)) err = "pace (ticks between added entries) must be 0..720";
            else if ((kind == "dense" || kind == "dense8") && (val < 1 || val > 720)) err = "dense value (X of the added entries) must be 1..720";
            else if (kind == "flag" && val != 0 && val != 1) err = "flag value must be 0 or 1";
            else if (kind == "pos" && (val < -100 || val > 100)) err = "pos value (metres) must be within +-100";
            if (!err.empty()) w.kvb("ok", false).kv("error", err);
            else {
                int cmax = (kind == "dense" || kind == "dense8") ? 3000 : 30;               // dense counts frames touched (~12/s at 5 ticks)
                if (cnt < 1) cnt = 1; if (cnt > cmax) cnt = cmax; if (ms < 1000) ms = 1000; if (ms > 120000) ms = 120000;
                T18Dbg d; d.vid = (uint32_t)veh; d.kind = kind; d.value = val; d.remaining = (int)cnt; d.untilMs = GetTickCount64() + (uint64_t)ms;
                d.pace = (int)pace; d.src = srcPeer; d.snap = (kind == "dense8" && snap > 0) ? (snap > 3 ? 3 : (int)snap) : 0;
                // Re-arming the same dense run (same vehicle, dense kind) keeps the learned samples, so a change of X
                // (e.g. ramping X back up before stopping) does not interrupt the added entries.
                auto prev = g_t18dbg.find(sid);
                bool keep = prev != g_t18dbg.end() && prev->second.vid == d.vid && prev->second.kind == kind && prev->second.src == d.src && (kind == "dense" || kind == "dense8");
                if (keep) { d.appended = prev->second.appended; d.rewritten = prev->second.rewritten; d.skipped = prev->second.skipped; }
                g_t18dbg[sid] = d; if (!keep) g_t18dense.erase(sid);
                logf("== debug.t18 armed: peer=%llu veh=%u kind=%s value=%g pace=%d src=%llu count=%d for %.0f ms%s (edits the msgType 18 stream to that peer) ==\n",
                     (unsigned long long)sid, d.vid, kind.c_str(), val, d.pace, (unsigned long long)d.src, d.remaining, ms, keep ? " (samples kept)" : ""); logflush();
                w.kvb("ok", true).kv("peer", sid).kv("vehicle", d.vid).kv("kind", kind).kv("value", val).kv("count", d.remaining).kv("ms", ms);
            }
        }
    } else if (cmd == "unload") {
        HANDLE t = CreateThread(nullptr, 0, UnloadThread, nullptr, 0, nullptr);
        if (t) { CloseHandle(t); w.kvb("ok", true).kvb("hooked", g_hooked); logf("== unload requested (ipc) ==\n"); logflush(); }
        else w.kvb("ok", false).kv("error", "CreateThread failed");
    } else if (cmd == "config.save") {
        char ini[kPathMax];
        bool ok = relay::save_config_file(BasePath(ini, kPathMax, "swhook.ini"));
        logf("== config.save -> %s: %s ==\n", ini, ok ? "ok" : "FAILED"); logflush();
        w.kvb("ok", ok).kv("path", ini);
        if (!ok) w.kv("error", "write failed");
    } else {
        w.kvb("ok", false).kv("error", "unknown cmd: " + cmd);
    }
    LeaveCriticalSection(&g_cs);
    if (steamApply) {
        // tell the caller whether Steam took it ("" = already at that value); config itself is stored either way
        std::string what = steam_apply("ipc");
        if (cmd == "config.set") w.kv("steamNet", what.empty() ? "unchanged" : what);
    }
    w.end();
    return w.out;
}

static void* swap_slot(int index, void* repl) {
    void** slot = &g_vtable[index];
    void* orig = *slot;
    DWORD old;
    if (!VirtualProtect(slot, sizeof(void*), PAGE_READWRITE, &old)) return nullptr;
    *slot = repl;
    VirtualProtect(slot, sizeof(void*), old, &old);
    return orig;
}

static void fail(const char* why) {
    EnterCriticalSection(&g_cs);
    g_hookError = why;
    logf("%s\n", why); logflush();
    LeaveCriticalSection(&g_cs);
}

static DWORD WINAPI Worker(LPVOID) {
    // Double-injection guard: a per-process named mutex. Re-injecting the SAME dll is already a
    // LoadLibrary no-op (DllMain not re-run), but injecting a differently-named/pathed COPY would
    // run DllMain again and re-hook — the 2nd swap_slot would set g_origSend = &Hooked_Send, causing
    // infinite recursion. If the mutex already exists in this process, another instance hooked first
    // — bail out before touching anything (no CS, no files, no vtable swap).
    char mname[64];
    _snprintf_s(mname, _TRUNCATE, "swhook_installed_%lu", GetCurrentProcessId());
    HANDLE mtx = CreateMutexA(nullptr, FALSE, mname);   // held for the DLL's lifetime; closed on unload
    if (mtx && GetLastError() == ERROR_ALREADY_EXISTS) { if (mtx) CloseHandle(mtx); return 0; }
    g_instMutex = mtx;

    InitializeCriticalSection(&g_cs);
    g_startMs = GetTickCount64();
    addon::install();

    SYSTEMTIME st; GetLocalTime(&st);
    char* stamp = g_stamp;
    _snprintf_s(g_stamp, _TRUNCATE, "%04d%02d%02d_%02d%02d%02d",
                st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
    char p[kPathMax], suffix[MAX_PATH];
    u8path::mkdir(BasePath(p, kPathMax, "captures"));

    // Host process: server64.exe (dedicated) or the game client stormworks64.exe (listen server).
    // The client has no GameServer API, so the interface comes from the user-side FindOrCreate.
    {
        char exe[MAX_PATH] = {0};
        GetModuleFileNameA(nullptr, exe, MAX_PATH);
        const char* base = strrchr(exe, '\\'); base = base ? base + 1 : exe;
        if (_stricmp(base, "stormworks64.exe") == 0) { g_client = true; g_hostKind = "client"; }
    }

    // Config first: it decides the startup mode (auto-relay / capture on-off / ipc port / log).
    // The .log opens lazily inside logf() once cfg.log is known.
    EnterCriticalSection(&g_cs);
    load_relay_config();
    g_relay     = relay::g_cfg.relay   != 0;      // auto-enable relay if configured
    g_capturing = relay::g_cfg.capture != 0;      // auto-start capture unless disabled
    if (g_capturing) {
        _snprintf_s(suffix, _TRUNCATE, "captures\\session_%s.swcap", stamp);
        g_cap = u8path::fopen(BasePath(g_capPath, kPathMax, suffix), "wb");
        if (g_cap) fwrite("SWCAP\x02", 1, 6, g_cap); else g_capPath[0] = 0;
    }
    logf("== startup: host=%s relay=%s capture=%s ==\n", g_hostKind,
         g_relay ? "ON" : "OFF", g_capturing ? "ON" : "OFF");
    LeaveCriticalSection(&g_cs);

    // Control plane up BEFORE the (possibly long) wait for Steam, so a GUI can already see status.
    int ie = ipc::start(relay::g_cfg.ipcPort, ipc_handle);
    if (ie) logf("== ipc: FAILED to listen on 127.0.0.1:%d (wsa error %d) ==\n", relay::g_cfg.ipcPort, ie);
    else    logf("== ipc: listening on 127.0.0.1:%d ==\n", relay::g_cfg.ipcPort);
    logflush();

    HMODULE api = nullptr;
    for (int i = 0; i < 600 && !api && !g_stopping; ++i) { api = GetModuleHandleA("steam_api64.dll"); if (!api) Sleep(100); }
    if (g_stopping) return 0;
    if (!api) { fail("steam_api64.dll never loaded"); return 0; }

    auto GetHUser = reinterpret_cast<HSteamUser(*)()>(
        GetProcAddress(api, g_client ? "SteamAPI_GetHSteamUser" : "SteamGameServer_GetHSteamUser"));
    auto FindOrCreate = reinterpret_cast<void*(*)(HSteamUser, const char*)>(
        GetProcAddress(api, g_client ? "SteamInternal_FindOrCreateUserInterface"
                                      : "SteamInternal_FindOrCreateGameServerInterface"));
    if (!GetHUser || !FindOrCreate) { fail("missing steam_api exports"); return 0; }

    void* iface = nullptr;
    HSteamUser hUser = 0;
    for (int i = 0; i < 1200 && !iface && !g_stopping; ++i) {
        HSteamUser h = GetHUser();
        if (h) { hUser = h; iface = FindOrCreate(h, "SteamNetworkingMessages002"); }
        if (!iface) Sleep(100);
    }
    if (g_stopping) return 0;
    if (!iface) { fail("no SteamNetworkingMessages002"); return 0; }

    g_vtable = *reinterpret_cast<void***>(iface);
    logf("interface=%p vtable=%p\n", iface, (void*)g_vtable);
    g_origSend = reinterpret_cast<SendMessageToUser_t>(
        swap_slot(kVT_SendMessageToUser, (void*)&Hooked_Send));
    g_origRecv = reinterpret_cast<ReceiveMessagesOnChannel_t>(
        swap_slot(kVT_ReceiveMessagesOnChannel, (void*)&Hooked_Recv));
    if (!g_origSend || !g_origRecv) { fail("vtable swap failed (VirtualProtect)"); return 0; }
    g_hooked = true;
    logf("hooks installed: send orig=%p recv orig=%p\n", (void*)g_origSend, (void*)g_origRecv);
    logflush();

    // Steam send buffer / rate (steamcfg.h): read Steam's values, then apply the ini keys if set
    // retry for a while: on a dedicated server the utils interface may come up after the messages one
    bool scOk = false;
    for (int i = 0; i < 60 && !g_stopping && !(scOk = steamcfg::init(api, FindOrCreate, hUser)); ++i) Sleep(500);
    if (g_stopping) return 0;
    if (scOk) {
        EnterCriticalSection(&g_cs);
        logf("steam net: default SendBufferSize=%d SendRateMin=%d SendRateMax=%d\n",
             steamcfg::g_def.buffer, steamcfg::g_def.rateMin, steamcfg::g_def.rateMax);
        LeaveCriticalSection(&g_cs);
        steam_apply("startup");
    } else {
        EnterCriticalSection(&g_cs); logf("steam net: unavailable (%s)\n", steamcfg::g_err); logflush(); LeaveCriticalSection(&g_cs);
    }
    return 0;
}

BOOL WINAPI DllMain(HINSTANCE h, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) {
        g_hmod = h;                       // remember our own module for BaseDir()
        DisableThreadLibraryCalls(h);
        g_workerThread = CreateThread(nullptr, 0, Worker, nullptr, 0, nullptr);
    }
    return TRUE;
}
