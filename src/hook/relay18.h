// relay18.h — msgType 18 relay (config `relay18`, default 0). Header-only so tools/rectest/test_relay18 runs the
// exact code the DLL runs (dllmain.cpp Hooked_Send). Design: docs/progress/type18-relay.md, section 段階4.
//
// Idea: the client keeps a sample queue per vehicle and renders `D` behind the newest sample (X = its render delay).
// A far vehicle only gets a sample every X ticks from the server (X ~ 85 for a far vehicle). When a NEAR source peer
// receives the same vehicle every 5 ticks, its samples are added to the recipient's type-8 frame (every tick, ch0) as
// one msgType 18 message, predicted from the newest source samples, with X = lag (with lagAuto: the vehicle's I_src when finer). The first added entry after a
// start has flag=1 (client drops its queue, D = X at once). When a pair stops, its last entry goes out with X = natX
// (the server's own cadence) and flag=1 when natX > 2 x lag, so D returns at once (a close vehicle drifts back instead).
//
// Everything here mutates state only through the functions below; all calls run under the DLL's g_cs.
//   observe + rewrite : on_ch2()      every ch2 msgType 18 frame that walks fully, to any peer
//   append            : apply_type8() the type-8 frame of a recipient (header checked only; the client reads
//                                      messageCount messages), appends at most one msgType 18 message
//   reset             : reset_peer()  on ch15 close
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <map>
#include <vector>
#include <algorithm>
#include "rec.h"
#include "t18dbg.h"

namespace relay18 {

constexpr uint32_t kHoldTicks      = 312;   // a stopped (recipient, vehicle) pair does not restart for this long (5 s)
constexpr uint32_t kHoldMaxTicks   = 3750;  // ... after a run shorter than kShortRunTicks: 30 s, then 1 minute (at most 2 runs = 4 snaps a minute)
constexpr uint32_t kShortRunTicks  = 625;   // a run shorter than 10 s counts as flapping (a source that keeps going stale)
constexpr int32_t  kSrcFreshTicks  = 30;    // a pair starts only when the newest source sample is at most this old
constexpr int32_t  kSrcStopTicks   = 125;   // ... and stops when it gets older than this (2 s). In between, adding pauses and the
                                            // client holds the last sample: a vehicle at rest gets 40..200-tick holes in its 5-tick
                                            // stream (seen live), stopping on those flapped the pair
constexpr int32_t  kSeenTicks      = 125;   // a source peer's X counts for I_src this long (2 s)
constexpr int      kMaxEntHard     = 24;    // entries per appended message (upper bound of Cfg::maxPerSend)
constexpr uint32_t kMaxAppendBytes = 4096;  // bytes added to one type-8 frame
constexpr int      kMaxFrameEnt    = 512;   // entries of one ch2 frame we are willing to walk (more: frame left alone)
constexpr int32_t  kPruneTicks     = 3750;  // idle pairs / sources are dropped after this (1 minute)

struct Params {
    bool enabled = false;          // Cfg::relay18
    int  lag = 5;                  // X of added entries and of rewritten native entries (clamped to >= 1); with lagAuto the upper bound
    bool lagAuto = true;           // follow the vehicle's finest native cadence I_src when it is below lag (a game that sends every 2 ticks -> 2)
    int  relayMinGap = 10;         // start needs natX >= 2 x this; stop when natX < this
    double srcRatio = 0.5;         // start needs I_src <= natX x this; stop when I_src > natX x this x 1.5
    int  maxPerSend = 24;          // entries per appended message (1..24)
    int  budgetWindow = 60;        // per-recipient budget window (ticks)
    int  capKbpsPerPeer = 2000;    // per-recipient bandwidth cap (kbit/s)
};

struct Counters {
    uint64_t rollbacks = 0;
    uint64_t idleResets = 0;
    uint64_t deferredSameTick = 0; // start snap / stop held one tick: a native entry already went at this tick      // a source vehicle went idle (X = 16447): its history restarted at the idle pose       // frames with added entries that Steam refused (state taken back)
    uint64_t pairsStarted = 0, pairsStopped = 0, entriesAdded = 0, snapsStart = 0, snapsStop = 0;
    uint64_t ch2Rewrites = 0;      // native entries whose X was set to lag
    uint64_t ch2Frames = 0;        // ch2 frames edited
    uint64_t refusedAppends = 0;   // type-8 append refused (state left as it was; retried next tick)
    uint64_t bytesAdded = 0, msgs = 0;
    uint64_t budgetSkips = 0, paused = 0, stopNoTemplate = 0, sameTickNative = 0, nativeEntries = 0;
    uint64_t stopUnsent = 0;       // stopped before any entry went out: no stop entry (the client never changed D)
    uint64_t stopWhy[5] = { 0, 0, 0, 0, 0 };   // stop decisions by reason: 1 off, 2 natX < relayMinGap, 3 source stale, 4 I_src too high
};

struct Src {                                                     // one vehicle, all peers' native samples
    T18Dense hist;                                               // newest two flag-0 samples (own = false)
    std::map<uint64_t, std::pair<uint16_t, uint32_t>> seen;      // peer -> (X, tick) of its last native entry
};
struct Pair {                                                    // one (recipient, vehicle)
    uint32_t vid = 0;
    bool hasNat = false; uint16_t natX = 0; uint32_t natTick = 0;   // the server's own cadence to this recipient
    bool active = false, stopPending = false, snapNext = false;
    uint8_t stopWhy = 0;                            // reason of the pending / last stop (Counters::stopWhy)
    bool hasAdded = false; uint32_t lastAdded = 0;
    uint16_t lag = 0;                               // cadence / X of the last added entry (0 = none yet)
    bool hasStopped = false; uint32_t stoppedAt = 0;
    uint32_t startedAt = 0, hold = kHoldTicks;      // restart hold: doubles after short runs, back to kHoldTicks after a long one
    uint64_t added = 0;
};
struct PeerState {
    std::map<uint32_t, Pair> pairs;
    uint32_t budgetWin = 0; uint64_t budgetUsed = 0; bool budgetInit = false;
    // The pairs as they were before the last commit, so a send Steam refuses can be taken back (rollback()).
    std::vector<std::pair<uint32_t, Pair>> undo; uint64_t undoBytes = 0; uint32_t undoTick = 0; bool hasUndo = false;
};
struct State {
    std::map<uint32_t, Src> srcs;
    std::map<uint64_t, PeerState> peers;
    Counters cnt;
    uint32_t lastPrune = 0; bool pruneInit = false;
};

// One entry of an appended message, as the test and the status counters see it.
struct Added { uint32_t vid; uint16_t x; uint8_t flag; bool snap; bool stop; uint32_t bytes; uint8_t why; uint16_t lag; };   // lag: the pair's cadence for this entry

inline uint16_t clamp_x(int v) { return (uint16_t)(v < 1 ? 1 : v > 720 ? 720 : v); }
// Stop entries carry flag=1 only when the server's cadence is more than 2 x the pair's lag.
inline bool stop_snaps(uint16_t natX, int lag) { return natX > 2 * (lag < 1 ? 1 : lag); }

// I_src: smallest X of the vehicle's native entries from any peer seen within kSeenTicks.
inline bool i_src(const Src& s, uint32_t tick, uint16_t& out) {
    bool any = false; uint16_t m = 0;
    for (const auto& kv : s.seen) {
        int32_t d = (int32_t)(tick - kv.second.second);
        if (d > kSeenTicks) continue;
        if (!any || kv.second.first < m) { m = kv.second.first; any = true; }
    }
    out = m;
    return any;
}
// Newest source sample is at most `maxAge` ticks old.
inline bool src_fresh(const Src& s, uint32_t tick, int32_t maxAge = kSrcFreshTicks) {
    if (s.hist.n == 0) return false;
    return (int32_t)(tick - s.hist.s[1].tick) <= maxAge;
}

// The cadence (= X) of the entries added for `vid`: Params::lag, or with lagAuto the vehicle's I_src when finer, so
// the relay follows the game's own finest interval (5 ticks today; 2 if the game sends every 2 ticks again).
inline int lag_for(const State& st, const Params& p, uint32_t vid, uint32_t tick) {
    int base = p.lag < 1 ? 1 : (p.lag > 720 ? 720 : p.lag);
    if (!p.lagAuto) return base;
    auto it = st.srcs.find(vid);
    uint16_t isrc = 0;
    if (it == st.srcs.end() || !i_src(it->second, tick, isrc) || isrc < 1) return base;
    return isrc < base ? (int)isrc : base;
}
// A native entry usable as a sample / for natX: the server's cadence X is in its range (1..720).
inline bool usable_sample(const rec::Entry18& e) { return e.gap >= 1 && e.gap <= 720; }

// Feeds the native entries of a ch2 msgType 18 frame (`es`, `n` entries, walked fully by the caller) to the history
// and the per-recipient natX. Passive: never changes bytes. flag != 0 entries are not history samples.
inline void observe(State& st, uint64_t sid, uint32_t tick, const uint8_t* body, int blen, const rec::Entry18* es, int n) {
    PeerState& ps = st.peers[sid];
    for (int i = 0; i < n; i++) {
        const rec::Entry18& e = es[i];
        // Idle vehicles arrive with X = 16447 (flag 1): not a sample of a moving vehicle. The server's own flag-1
        // entries with a real cadence (X <= 720) ARE samples (a 5-tick stream has a 27-tick hole after each of them).
        if (!usable_sample(e)) {
            // The vehicle went idle: its idle pose becomes the only sample, so nothing is extrapolated past it and a
            // stop entry (template fallback) carries the idle pose instead of the last moving one.
            auto sit = st.srcs.find(e.vehicleId);
            if (sit != st.srcs.end() && sit->second.hist.n > 0 && (int32_t)(tick - sit->second.hist.s[1].tick) > 0) {
                T18Dense& h = sit->second.hist;
                t18_dense_observe(h, body, e, tick, false);
                h.s[0] = h.s[1]; h.n = 1;
                st.cnt.idleResets++;
            }
            continue;
        }
        Src& s = st.srcs[e.vehicleId];
        if (s.hist.n == 0 || (int32_t)(tick - s.hist.s[1].tick) > 0) t18_dense_observe(s.hist, body, e, tick, false);
        s.seen[sid] = std::make_pair(e.gap, tick);
        Pair& pr = ps.pairs[e.vehicleId];
        pr.vid = e.vehicleId; pr.hasNat = true; pr.natX = e.gap; pr.natTick = tick;
        st.cnt.nativeEntries++;
    }
    (void)blen;
}

// Drops idle pairs and sources once a minute. Called from both entry points: with relay18 = 0 only on_ch2 runs
// (passive observe), and the maps must not grow for the DLL's lifetime on a server with vehicle / player churn.
inline void prune(State& st, uint32_t tick) {
    if (!st.pruneInit || (int32_t)(tick - st.lastPrune) >= kPruneTicks) {
        st.pruneInit = true; st.lastPrune = tick;
        for (auto pit = st.peers.begin(); pit != st.peers.end(); ++pit)
            for (auto qit = pit->second.pairs.begin(); qit != pit->second.pairs.end();) {
                const Pair& q = qit->second;
                if (!q.active && !q.stopPending && (int32_t)(tick - q.natTick) > kPruneTicks) qit = pit->second.pairs.erase(qit);
                else ++qit;
            }
        for (auto sit = st.srcs.begin(); sit != st.srcs.end();) {
            Src& s = sit->second;
            for (auto kit = s.seen.begin(); kit != s.seen.end();) {
                if ((int32_t)(tick - kit->second.second) > kPruneTicks) kit = s.seen.erase(kit); else ++kit;
            }
            if (s.seen.empty() && (s.hist.n == 0 || (int32_t)(tick - s.hist.s[1].tick) > kPruneTicks)) sit = st.srcs.erase(sit);
            else ++sit;
        }
    }
}

// ch2 msgType 18 frame to `sid` (`frame` = the whole frame, `es`/`n` = its entries, walked fully by the caller).
// Always observes. Returns a malloc'd copy with the X of every ACTIVE pair's entries set to lag, or nullptr when
// nothing changes (or the copy would not walk fully). Caller frees.
inline uint8_t* on_ch2(State& st, const Params& p, uint64_t sid, const uint8_t* frame, uint32_t cub,
                       const rec::Entry18* es, int n, uint32_t& outcub, bool rewrite = true) {
    const uint8_t* body = frame + 8; int blen = (int)cub - 8;
    uint32_t tick = rec::U32(body, blen, 8);
    observe(st, sid, tick, body, blen, es, n);
    prune(st, tick);
    if (!rewrite) return nullptr;                          // observe only (a debug.t18 run is armed for this peer)
    auto it = st.peers.find(sid);
    if (it == st.peers.end()) return nullptr;
    int hits = 0;
    std::vector<std::pair<int, uint16_t>> idx;
    for (int i = 0; i < n; i++) {
        auto pit = it->second.pairs.find(es[i].vehicleId);
        // Only pairs whose start entry went out (else the client gets lag without the start snap), and only entries with a
        // real cadence: the server's idle entries (X = 16447, flag 1) keep their meaning.
        if (pit == it->second.pairs.end() || !pit->second.active || !pit->second.hasAdded || !usable_sample(es[i])) continue;
        uint16_t x = clamp_x(pit->second.lag ? pit->second.lag : lag_for(st, p, es[i].vehicleId, tick));
        if (es[i].gap != x) { idx.push_back({ i, x }); hits++; }
    }
    if (hits == 0) return nullptr;
    uint8_t* s = static_cast<uint8_t*>(malloc(cub));
    if (!s) return nullptr;
    memcpy(s, frame, cub);
    for (auto& [i, x] : idx) memcpy(s + 8 + es[i].off + 5, &x, 2);   // X only: poses, flags and lengths untouched
    rec::Walk18 w = rec::walk18(s + 8, blen);
    if (!w.full || w.entries != n) { free(s); return nullptr; }
    st.cnt.ch2Rewrites += (uint64_t)hits; st.cnt.ch2Frames++;
    outcub = cub;
    return s;
}

// Deactivates a pair at `tick` and sets its restart hold: a run shorter than kShortRunTicks raises it to 30 s, then
// 1 minute; after a longer run it is 30 s when the source was lost and 5 s otherwise, so a source that keeps going stale cannot flap the vehicle every 5 s.
inline void end_pair(Pair& pr, uint32_t tick) {
    bool shortRun = (int32_t)(tick - pr.startedAt) < (int32_t)kShortRunTicks;
    bool srcLost = pr.stopWhy == 3 || pr.stopWhy == 4;            // the source went quiet / coarse (vehicle at rest, source left)
    if (shortRun) pr.hold = pr.hold < kHoldMaxTicks / 2 ? kHoldMaxTicks / 2 : kHoldMaxTicks;   // flapping: 30 s, then 1 min
    else pr.hold = srcLost ? kHoldMaxTicks / 2 : kHoldTicks;      // a lost source waits 30 s; other stops 5 s
    pr.active = false; pr.stopPending = false; pr.hasStopped = true; pr.stoppedAt = tick; pr.snapNext = false; pr.lag = 0;
}

// Start / stop decisions for one recipient, then the msgType 18 message with the due entries. On success returns a
// malloc'd copy of the type-8 frame with that message appended (messageCount + 1) and COMMITS the entries (lastAdded,
// snap, stop). If the append is refused nothing is committed (the snap / stop stays pending for the next tick).
// `frame`: the type-8 frame (transport header + body). Returns nullptr when nothing is due or on refusal.
inline uint8_t* apply_type8(State& st, const Params& p, uint64_t sid, uint32_t tick,
                            const uint8_t* frame, uint32_t cub, uint32_t& outcub, std::vector<Added>* log = nullptr) {
    if (cub < 12 || rec::U32(frame, (int)cub, 0) != 0 || rec::U32(frame, (int)cub, 4) != cub - 8) return nullptr;
    uint32_t count = rec::U32(frame, (int)cub, 8);
    if (count < 1 || count > 16) return nullptr;
    auto it = st.peers.find(sid);
    if (it == st.peers.end()) return nullptr;
    PeerState& ps = it->second;
    const int maxN = p.maxPerSend < 1 ? 1 : (p.maxPerSend > kMaxEntHard ? kMaxEntHard : p.maxPerSend);
    prune(st, tick);
    // ---- decisions (idempotent: re-evaluated every tick, so they are not rolled back on a refused append) ----
    for (auto& kv : ps.pairs) {
        Pair& pr = kv.second;
        if (!pr.active) {
            if (!p.enabled || !pr.hasNat) continue;
            if (pr.hasStopped && (int32_t)(tick - pr.stoppedAt) < (int32_t)pr.hold) continue;
            auto sit = st.srcs.find(pr.vid);
            if (sit == st.srcs.end() || sit->second.hist.n < 2 || !src_fresh(sit->second, tick)) continue;
            if (sit->second.hist.tmpl.size() + 17 > kMaxAppendBytes) continue;   // one entry alone would not fit in a message
            uint16_t isrc = 0;
            if (!i_src(sit->second, tick, isrc)) continue;
            if (pr.natX >= 2 * p.relayMinGap && (double)isrc <= pr.natX * p.srcRatio) {
                pr.active = true; pr.stopPending = false; pr.snapNext = true; pr.hasAdded = false; pr.startedAt = tick;
            }
        } else if (!pr.stopPending) {
            uint8_t why = 0;
            if (!p.enabled) why = 1;
            else if (pr.natX < p.relayMinGap) why = 2;
            else {
                auto sit = st.srcs.find(pr.vid);
                uint16_t isrc = 0;
                if (sit == st.srcs.end() || !src_fresh(sit->second, tick, kSrcStopTicks) || !i_src(sit->second, tick, isrc)) why = 3;
                else if ((double)isrc > pr.natX * p.srcRatio * 1.5) why = 4;
            }
            if (why) { pr.stopPending = true; pr.stopWhy = why; }
        }
    }
    // ---- candidates: stops first (they are needed at once), then nearer vehicles (smaller natX) ----
    struct Cand { uint32_t vid; bool stop; uint16_t natX; int lag; };
    std::vector<Cand> cands;
    for (auto& kv : ps.pairs) {
        Pair& pr = kv.second;
        if (!pr.active) continue;
        if (pr.stopPending) {
            auto sit = st.srcs.find(pr.vid);
            bool haveTmpl = sit != st.srcs.end() && sit->second.hist.n >= 1 && !sit->second.hist.tmpl.empty();
            if (!haveTmpl) {                        // no sample to build a stop entry from: deactivate without one
                end_pair(pr, tick); st.cnt.pairsStopped++; st.cnt.stopNoTemplate++;
                continue;
            }
            if (!pr.hasAdded) {                     // nothing went out since the start: the client's D never moved
                end_pair(pr, tick); st.cnt.pairsStopped++; st.cnt.stopUnsent++;
                continue;
            }
            cands.push_back({ pr.vid, true, pr.natX, pr.lag ? (int)pr.lag : lag_for(st, p, pr.vid, tick) });
        } else {
            int lag = lag_for(st, p, pr.vid, tick);
            if (!pr.hasAdded || (int32_t)(tick - pr.lastAdded) >= lag) cands.push_back({ pr.vid, false, pr.natX, lag });
        }
    }
    if (cands.empty()) return nullptr;
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
        if (a.stop != b.stop) return a.stop;
        if (a.natX != b.natX) return a.natX < b.natX;
        return a.vid < b.vid;
    });
    // ---- budget window (per recipient) ----
    const uint32_t win = tick / (uint32_t)(p.budgetWindow < 1 ? 1 : p.budgetWindow);
    if (!ps.budgetInit || win != ps.budgetWin) { ps.budgetInit = true; ps.budgetWin = win; ps.budgetUsed = 0; }
    const uint64_t cap = (uint64_t)(p.capKbpsPerPeer < 0 ? 0 : p.capKbpsPerPeer) * 1000 / 8 * (uint64_t)(p.budgetWindow < 1 ? 1 : p.budgetWindow) / 60;
    // ---- build the message ----
    struct Pend { uint32_t vid; bool stop; bool snap; uint16_t x; uint32_t bytes; int lag; bool stopSnap; };
    std::vector<Pend> pend;
    std::vector<uint8_t> ents;
    uint32_t total = 17;                                  // id + tick + blobLen + blob tick + terminator
    for (const Cand& c : cands) {
        if ((int)pend.size() >= maxN) break;
        Pair& pr = ps.pairs[c.vid];
        // A start snap / stop at the tick of a native entry that already went to this recipient would be dropped by
        // the client (a sample not newer than its newest). Keep it pending for the next tick.
        if ((c.stop || pr.snapNext) && pr.hasNat && pr.natTick == tick) { st.cnt.deferredSameTick++; continue; }
        auto sit = st.srcs.find(c.vid);
        if (sit == st.srcs.end()) { if (!c.stop) st.cnt.paused++; continue; }
        const Src& s = sit->second;
        uint16_t x = c.stop ? clamp_x(c.natX) : clamp_x(c.lag);
        std::vector<uint8_t> ent;
        bool ok = s.hist.n >= 2 && t18_dense_build(s.hist, tick, x, ent);
        if (!ok && c.stop && s.hist.n >= 1 && !s.hist.tmpl.empty()) {   // stop fallback: the newest native pose, no extrapolation
            ent = s.hist.tmpl; memcpy(ent.data() + 5, &x, 2); ok = true;
        }
        if (!ok) { if (!c.stop) st.cnt.paused++; continue; }
        bool snap = !c.stop && pr.snapNext;
        // A stop snaps (flag=1, D = natX at once) only when natX is well above lag: when the recipient came close
        // (natX small) the client's D drifts from lag to natX by itself and a snap would only be a visible jump.
        bool stopSnap = c.stop && stop_snaps(x, c.lag);
        ent[7] = (stopSnap || snap) ? 1 : 0;   // the template is a native entry and may carry flag 1 itself
        uint32_t sz = (uint32_t)ent.size();
        if (total + sz > kMaxAppendBytes) continue;            // does not fit beside the others: a smaller one still may
        if (!c.stop && ps.budgetUsed + total + sz > cap) { st.cnt.budgetSkips++; continue; }   // stops are never held back by the budget
        ents.insert(ents.end(), ent.begin(), ent.end());
        total += sz;
        pend.push_back({ c.vid, c.stop, snap, x, sz, c.lag, stopSnap });
    }
    if (pend.empty()) return nullptr;
    // ---- one message: u32 18 | u32 tick | u32 blobLen | u32 tick | entries | u8 0 ----
    std::vector<uint8_t> msg(total);
    uint32_t id = 18, blobLen = 4 + (uint32_t)ents.size() + 1;
    memcpy(msg.data(), &id, 4); memcpy(msg.data() + 4, &tick, 4); memcpy(msg.data() + 8, &blobLen, 4);
    memcpy(msg.data() + 12, &tick, 4);
    if (!ents.empty()) memcpy(msg.data() + 16, ents.data(), ents.size());
    msg[msg.size() - 1] = 0;
    uint8_t* out = t18_append_msg_n(frame, cub, msg, (int)pend.size(), outcub);
    if (!out) { st.cnt.refusedAppends++; return nullptr; }
    // ---- commit (only now that the frame carries the entries) ----
    ps.undo.clear(); ps.hasUndo = true; ps.undoTick = tick; ps.undoBytes = total;
    for (const Pend& q : pend) ps.undo.push_back({ q.vid, ps.pairs[q.vid] });
    for (const Pend& q : pend) {
        Pair& pr = ps.pairs[q.vid];
        if (q.stop) {
            end_pair(pr, tick);
            st.cnt.pairsStopped++; if (q.stopSnap) st.cnt.snapsStop++;
            if (pr.stopWhy < 5) st.cnt.stopWhy[pr.stopWhy]++;
        } else {
            if (pr.snapNext && q.snap) { pr.snapNext = false; st.cnt.snapsStart++; st.cnt.pairsStarted++; }
            pr.hasAdded = true; pr.lastAdded = tick; pr.lag = q.x;
            if (pr.hasNat && pr.natTick == tick) st.cnt.sameTickNative++;
        }
        pr.added++;
        st.cnt.entriesAdded++; st.cnt.bytesAdded += q.bytes;
        if (log) log->push_back(Added{ q.vid, q.x, (uint8_t)((q.stopSnap || q.snap) ? 1 : 0), q.snap && !q.stop, q.stop, q.bytes,
                                       q.stop ? pr.stopWhy : (uint8_t)0, (uint16_t)q.lag });
    }
    ps.budgetUsed += total;
    st.cnt.msgs++;
    return out;
}

// ch15 close: the peer is gone. Its state is dropped (nothing is sent to it any more).
// Steam refused the frame apply_type8 built for `sid` at `tick`: put its pairs back as they were, so the start snap /
// the stop goes out again on the next frame. Counters keep what was built (they count attempts).
inline void rollback(State& st, uint64_t sid, uint32_t tick) {
    auto it = st.peers.find(sid);
    if (it == st.peers.end() || !it->second.hasUndo || it->second.undoTick != tick) return;
    PeerState& ps = it->second;
    for (auto& [vid, old] : ps.undo) ps.pairs[vid] = old;
    ps.budgetUsed = ps.budgetUsed >= ps.undoBytes ? ps.budgetUsed - ps.undoBytes : 0;
    ps.undo.clear(); ps.hasUndo = false;
    st.cnt.rollbacks++;
}

inline void reset_peer(State& st, uint64_t sid) { st.peers.erase(sid); }

// True while the recipient has any pair active or stopping (its type-8 frames still need the stop entries).
inline bool peer_active(const State& st, uint64_t sid) {
    auto it = st.peers.find(sid);
    if (it == st.peers.end()) return false;
    for (const auto& kv : it->second.pairs) if (kv.second.active) return true;
    return false;
}
inline int active_pairs(const State& st) {
    int n = 0;
    for (const auto& kv : st.peers) for (const auto& q : kv.second.pairs) if (q.second.active) n++;
    return n;
}
inline bool is_active(const State& st, uint64_t sid, uint32_t vid) {
    auto it = st.peers.find(sid);
    if (it == st.peers.end()) return false;
    auto q = it->second.pairs.find(vid);
    return q != it->second.pairs.end() && q->second.active;
}

} // namespace relay18
