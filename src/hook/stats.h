// stats.h — per-peer and global counters exposed over IPC (stats.get / peers.get). Cumulative only:
// the DLL never computes rates. Clients poll and diff against the previous sample (nowMs is included
// in every response), which keeps this side trivial and lets any client pick its own window.
// All mutation happens under the send lock (g_cs in dllmain.cpp); reads for IPC also take it.
#pragma once
#include <cstdint>
#include <map>
#include <string>

namespace stats {

struct Peer {
    uint64_t firstSeenMs = 0, lastSeenMs = 0;
    bool     connected   = true;      // cleared on ch15 close (0x02), set again on any later traffic
    // native = what the game itself handed to Steam for this recipient (before our edits)
    uint64_t sendCount = 0, sendBytes = 0;
    // of those, calls Steam refused (SendMessageToUser result != k_EResultOK 1). The game may hand the
    // same frame again right away, so sendBytes overstates what really went out by sendFailBytes.
    uint64_t sendFail = 0, sendFailBytes = 0;
    int32_t  lastFailRc = 0;           // EResult of the latest refused call (0 = none yet)
    uint64_t recvCount = 0, recvBytes = 0;
    // our contribution: extra bytes on top of native, records appended/rewritten
    uint64_t injSends = 0, injBytes = 0, injRecords = 0;
    // understanding gate, per recipient
    uint64_t type8 = 0, walkFull = 0, walkPartial = 0;
    // client→server (RECV msgType=3) understanding, and the player's last reported world position
    uint64_t type3 = 0, rwalkFull = 0, rwalkPartial = 0;
    double   px = 0, py = 0, pz = 0;   // from client 0x2F (~every 5 ticks while moving)
    uint64_t posMs = 0;                // GetTickCount64 of the last 0x2F; 0 = never
    std::string name;                  // in-game player name from the client's join request (RECV msgType=1); "" = not seen
    uint32_t lastTick = 0;             // highest world tick seen in a type=8 to this peer
    // client sync report, from its 1 Hz 0x34 heartbeat (protocol/client.md); hbMs 0 = none yet
    uint32_t cliTick = 0;              // last world tick the client simulated (0 while loading)
    uint32_t cliTps = 0, cliBehind = 0; // client-measured sim rate / client-reported frames behind (the values the server
                                       // relays in its 0x05 player-list row)
    uint32_t tickLag = 0;              // lastTick - cliTick when the heartbeat arrived
    uint64_t hbMs = 0;
    // Steam P2P route, polled from GetSessionConnectionInfo every kRouteMs: -1 = unknown (not connected
    // yet / call failed), 0 = direct, 1 = relayed via Steam Datagram Relay. Only the flag is kept, no address.
    int      relayed = -1;
    int32_t  connState = 0;
    uint64_t routeMs = 0;              // GetTickCount64 of the last poll
};
constexpr uint64_t kRouteMs = 5000;

inline std::map<uint64_t, Peer> g_peers;
struct RcCount { uint64_t calls = 0, bytes = 0; };
inline std::map<int32_t, RcCount> g_sendRc;   // SendMessageToUser result (EResult) → calls / bytes, all peers
// Liveness is inferred from traffic: the server sends every connected peer something every tick, so
// silence means gone (a client-side disconnect message is not reliably observed). Consulted by
// peers.get: silent > kSilentMs reports connected=false; silent > kExpireMs is evicted so a long
// session with many joins does not grow the table (and the peers[] response) without bound.
constexpr uint64_t kSilentMs = 5000, kExpireMs = 10 * 60 * 1000;
inline void expire(uint64_t nowMs) {
    for (auto it = g_peers.begin(); it != g_peers.end();)
        if (nowMs - it->second.lastSeenMs > kExpireMs) it = g_peers.erase(it); else ++it;
}
inline uint64_t g_walkFailDumped = 0;     // walk-fail frames written to disk this session

inline Peer& touch(uint64_t sid, uint64_t nowMs) {
    Peer& p = g_peers[sid];
    if (!p.firstSeenMs) p.firstSeenMs = nowMs;
    p.lastSeenMs = nowMs;
    p.connected = true;
    return p;
}

} // namespace stats
