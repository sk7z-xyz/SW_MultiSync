// test_relay18 — offline check of the msgType 18 relay (src/hook/relay18.h), the same code the DLL runs.
//   1. synthetic scenarios (start / stop / restart hold / I_src band / natX band / caps / switch-off / rewrite /
//      reset / flag=1 source / same-tick duplicates), run first, always;
//   2. replay of a .swcap in order (ch2 msgType 18 frames -> on_ch2, type-8 frames -> apply_type8), checking every
//      edit made on the way: the appended bytes, the message, pacing, flag=1 counts, the ch2 rewrite.
// Usage: test_relay18 <file.swcap> [--off] [--watch <peer> <vehicle>]
//   --off : relay18 = 0 (must report 0 edits). --watch: print the numbers of that (recipient, vehicle) pair.
// Build: cl /std:c++17 /O2 /EHsc /utf-8 /D_CRT_SECURE_NO_WARNINGS /Fe:build\test_relay18.exe /Fo:build\ tools\rectest\test_relay18.cpp
// Exit code: 0 = all checks pass, 2 = a violation (each printed), 1 = usage / I/O error.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <map>
#include <deque>
#include <algorithm>
#include <functional>
#include "../../src/hook/relay18.h"

using namespace relay18;

static int g_fail = 0;
static void check(bool ok, const char* what) { if (!ok) { g_fail++; printf("  FAIL: %s\n", what); } }

// ---------- builders (wire layout of rec.h: entry = u8 1 | u32 vid | u16 X | u8 flag | u16 bc | u16 heavy | bodies) ----------
static std::vector<uint8_t> make_entry(uint32_t vid, uint16_t x, uint8_t flag, int bc, double px, double py, double pz) {
    int len = rec::t18_entry_len(bc);
    std::vector<uint8_t> e(len, 0);
    rec::Entry18 ee{ vid, x, flag, (uint16_t)bc, 0, 0, len };
    e[0] = 1; memcpy(&e[1], &vid, 4); memcpy(&e[5], &x, 2); e[7] = flag;
    uint16_t b16 = (uint16_t)bc, h = 0; memcpy(&e[8], &b16, 2); memcpy(&e[10], &h, 2);
    for (int i = 0; i < bc; i++) {
        int o = rec::t18_body_off(ee, i);
        float rot[4] = { 0, 0, 0, 1 }; memcpy(&e[o], rot, 16);
        double dx = px + 0.1 * i;
        if (i == 0) { double p[3] = { dx, py, pz }; memcpy(&e[o + 16], p, 24); }
        else { float p[3] = { (float)dx, (float)py, (float)pz }; memcpy(&e[o + 16], p, 12); }
    }
    return e;
}
// ch2 frame: u32 0 | u32 bodyLen | body = u32 1 | u32 18 | u32 tick | u32 blobLen | blob (u32 tick | entries | u8 0)
static std::vector<uint8_t> make_ch2(uint32_t tick, const std::vector<std::vector<uint8_t>>& ents) {
    std::vector<uint8_t> ea; for (auto& e : ents) ea.insert(ea.end(), e.begin(), e.end());
    uint32_t blobLen = 4 + (uint32_t)ea.size() + 1, bodyLen = 16 + blobLen, z = 0, one = 1, id = 18;
    std::vector<uint8_t> f(8 + bodyLen, 0);
    memcpy(&f[0], &z, 4); memcpy(&f[4], &bodyLen, 4); memcpy(&f[8], &one, 4); memcpy(&f[12], &id, 4);
    memcpy(&f[16], &tick, 4); memcpy(&f[20], &blobLen, 4); memcpy(&f[24], &tick, 4);
    if (!ea.empty()) memcpy(&f[28], ea.data(), ea.size());
    f[f.size() - 1] = 0;
    return f;
}
// minimal type-8 frame: u32 0 | u32 12 | u32 1 (messageCount) | u32 8 | u32 tick
static std::vector<uint8_t> make_type8(uint32_t tick) {
    std::vector<uint8_t> f(20, 0);
    uint32_t z = 0, bl = 12, one = 1, id = 8;
    memcpy(&f[0], &z, 4); memcpy(&f[4], &bl, 4); memcpy(&f[8], &one, 4); memcpy(&f[12], &id, 4); memcpy(&f[16], &tick, 4);
    return f;
}

struct Ev { uint32_t tick, vid; uint16_t x; uint8_t flag; bool snap, stop; };
static const uint64_t kB = 100, kA = 200, kC = 300;     // recipient, source, second source
static Params base_params() { Params p; p.enabled = true; p.lag = 5; p.relayMinGap = 10; p.srcRatio = 0.5; p.maxPerSend = 24; p.budgetWindow = 60; p.capKbpsPerPeer = 2000; p.lagAuto = false; return p; }
static double posx(uint32_t t) { return 0.5 * t; }

// Delivers one ch2 frame to `sid`. Returns the rewritten copy (or empty) so callers can inspect it.
static std::vector<uint8_t> ch2(State& st, const Params& p, uint64_t sid, const std::vector<uint8_t>& f) {
    std::vector<rec::Entry18> es(kMaxFrameEnt);
    rec::Walk18 w = rec::walk18(f.data() + 8, (int)f.size() - 8, es.data(), kMaxFrameEnt);
    std::vector<uint8_t> out;
    if (!w.full || w.entries > kMaxFrameEnt) return out;
    uint32_t nc = 0; uint8_t* c = on_ch2(st, p, sid, f.data(), (uint32_t)f.size(), es.data(), w.entries, nc);
    if (c) { out.assign(c, c + nc); free(c); }
    return out;
}
static void type8(State& st, const Params& p, uint64_t sid, uint32_t t, std::vector<Ev>& ev) {
    std::vector<uint8_t> f = make_type8(t); std::vector<Added> log; uint32_t nc = 0;
    uint8_t* c = apply_type8(st, p, sid, t, f.data(), (uint32_t)f.size(), nc, &log);
    if (c) free(c);
    for (const Added& a : log) ev.push_back(Ev{ t, a.vid, a.x, a.flag, a.snap, a.stop });
}

// ---------- synthetic scenarios ----------
// Source A sends V (X = srcX) on every 5th tick while `srcOn(t)`; recipient B gets V natively every natPeriod ticks
// with X = natX; B's type-8 frame every tick. Returns the events for B.
struct Scn {
    uint32_t vid = 7; int bc = 2; uint16_t srcX = 5; uint16_t natX = 85; uint32_t natPeriod = 85; uint32_t srcPeriod = 5;
    uint32_t from = 0, to = 2000;
    std::function<bool(uint32_t)> srcOn = [](uint32_t) { return true; };
    std::function<uint16_t(uint32_t)> srcXat;      // optional: X of A's entries by tick
    std::function<uint16_t(uint32_t)> natXat;      // optional: B's native X by tick
    std::function<void(uint32_t)> hook;            // optional per-tick hook (switches)
};
static std::vector<Ev> run(State& st, Params& p, const Scn& s) {
    std::vector<Ev> ev;
    for (uint32_t t = s.from; t <= s.to; t++) {
        if (s.hook) s.hook(t);
        if (t % s.srcPeriod == 0 && s.srcOn(t)) {
            uint16_t x = s.srcXat ? s.srcXat(t) : s.srcX;
            ch2(st, p, kA, make_ch2(t, { make_entry(s.vid, x, 0, s.bc, posx(t), 10, 0) }));
        }
        if (t % s.natPeriod == 0) {
            uint16_t x = s.natXat ? s.natXat(t) : s.natX;
            ch2(st, p, kB, make_ch2(t, { make_entry(s.vid, x, 0, s.bc, posx(t), 10, 0) }));
        }
        type8(st, p, kB, t, ev);
    }
    return ev;
}
static std::vector<Ev> of(const std::vector<Ev>& v, uint32_t vid) { std::vector<Ev> r; for (auto& e : v) if (e.vid == vid) r.push_back(e); return r; }

static void scenario_start_stop_hold() {
    printf("[S1] start / stop / restart hold\n");
    State st; Params p = base_params(); Scn s;
    s.srcOn = [](uint32_t t) { return t <= 1000 || t >= 1300; }; s.to = 4000;
    std::vector<Ev> e = run(st, p, s);
    std::vector<Ev> v = of(e, 7);
    // first event: the start snap at tick 5 (samples at 0 and 5 are known by then)
    check(!v.empty() && v[0].tick == 5 && v[0].snap && v[0].flag == 1 && v[0].x == 5, "start snap at tick 5 with flag=1, X=5");
    // stop: the source is silent after 1000, but the history holds every peer's samples, so the newest one is B's own native at 1020;
    // A's X stops counting for I_src after kSeenTicks (125): at 1126 I_src = B's own 85 > natX x srcRatio x 1.5. Stop entry with X = natX 85 and flag=1.
    Ev stop{}; bool hasStop = false; for (auto& x : v) if (x.stop) { stop = x; hasStop = true; break; }
    check(hasStop && stop.tick == 1126 && stop.flag == 1 && stop.x == 85, "stop entry at tick 1126 (source A last seen 1000 + 126: I_src falls back to B's own 85) with flag=1, X=natX=85");
    printf("  start 5 (snap), stop %u (X=%u)\n", stop.tick, stop.x);
    // no adds between the stop and the hold end
    bool midAdd = false; for (auto& x : v) if (x.tick > stop.tick && x.tick < stop.tick + 1875) midAdd = true;
    check(!midAdd, "no entry for the pair during the hold (source lost: 1875 ticks = 30 s)");
    // restart (source back at 1100) only at or after the hold end; snap flag=1
    Ev restart{}; bool hasRe = false; for (auto& x : v) if (x.tick > stop.tick && x.snap) { restart = x; hasRe = true; break; }
    check(hasRe && restart.tick >= stop.tick + 1875, "restart not before stop + 1875");
    printf("  restart %u (snap)\n", restart.tick);
    // regular entries are at least lag apart (exempt: start / stop entries)
    uint32_t last = 0; bool haveLast = false; bool spacing = true;
    for (auto& x : v) { if (x.flag) { last = x.tick; haveLast = true; continue; } if (haveLast && x.tick - last < 5) spacing = false; last = x.tick; haveLast = true; }
    check(spacing, "regular entries >= lag apart");
}

static void scenario_band() {
    printf("[S2] I_src band: stays on at 60 (< 63.75), stops at 70\n");
    State st; Params p = base_params(); Scn s;
    s.srcXat = [](uint32_t t) -> uint16_t { return t < 300 ? 5 : (t < 500 ? 60 : 70); };
    s.to = 600;
    std::vector<Ev> v = of(run(st, p, s), 7);
    bool stopBefore500 = false, stop500 = false;
    for (auto& x : v) { if (x.stop) { if (x.tick < 500) stopBefore500 = true; else if (x.tick == 500) stop500 = true; } }
    check(!stopBefore500, "no stop while I_src = 60 (band)");
    check(stop500, "stop at tick 500 when I_src = 70 > 63.75");
    int adds300 = 0; for (auto& x : v) if (x.tick >= 300 && x.tick < 500 && !x.flag) adds300++;
    check(adds300 > 30, "entries keep coming through the band");
    printf("  regular entries 300..499: %d, stop at 500: %s\n", adds300, stop500 ? "yes" : "no");
}

static void scenario_natx_band() {
    printf("[S3] natX band: natX 15 never starts, natX 8 stops an active pair\n");
    {
        State st; Params p = base_params(); Scn s; s.natX = 15; s.natPeriod = 15; s.to = 800;
        check(of(run(st, p, s), 7).empty(), "natX 15 (< 2 x relayMinGap) never starts");
    }
    {
        State st; Params p = base_params(); Scn s; s.natX = 85; s.natPeriod = 85; s.to = 700;
        s.natXat = [](uint32_t t) -> uint16_t { return t < 340 ? 85 : 8; };
        std::vector<Ev> v = of(run(st, p, s), 7);
        bool stop340 = false; for (auto& x : v) if (x.stop && x.tick == 341 && x.x == 8 && x.flag == 0) stop340 = true;   // 341: the native entry went at 340 (held one tick)
        check(stop340, "natX drops to 8 at 340: stop at 341 (native at 340) with X=8 and no snap (8 <= 2 x lag)");
    }
}

// n vehicles (ids 1000..), each with `bc` bodies, natX = natOf(i), all active at once (A sends them every 5 ticks).
static std::vector<Ev> multi_run(State& st, const Params& p, int n, int bc, std::function<uint16_t(int)> natOf, uint32_t to) {
    std::vector<Ev> all;
    for (uint32_t t = 0; t <= to; t++) {
        if (t % 5 == 0) { std::vector<std::vector<uint8_t>> es; for (int i = 0; i < n; i++) es.push_back(make_entry(1000 + i, 5, 0, bc, posx(t), 10, 0)); ch2(st, p, kA, make_ch2(t, es)); }
        if (t == 0) { std::vector<std::vector<uint8_t>> es; for (int i = 0; i < n; i++) es.push_back(make_entry(1000 + i, natOf(i), 0, bc, posx(t), 10, 0)); ch2(st, p, kB, make_ch2(t, es)); }
        type8(st, p, kB, t, all);
    }
    return all;
}
static void scenario_caps() {
    printf("[S4] per-message caps: maxPerSend, 4096 B, bandwidth cap\n");
    {
        State st; Params p = base_params(); p.maxPerSend = 24;
        std::vector<Ev> all = multi_run(st, p, 30, 2, [](int i) { return (uint16_t)(40 + i); }, 6);
        std::vector<Ev> at5; for (auto& x : all) if (x.tick == 5) at5.push_back(x);
        check(at5.size() == 24, "tick 5 message carries exactly maxPerSend = 24 entries");
        bool nearFirst = true; for (auto& x : at5) if (x.vid >= 1024) nearFirst = false;   // natX 40..63 = vid 1000..1023
        check(nearFirst, "the 24 nearest (smallest natX) go first");
        printf("  30 vehicles, 2 bodies: tick 5 carries %zu entries (maxPerSend 24)\n", at5.size());
    }
    {
        State st; Params p = base_params(); p.maxPerSend = 24;
        std::vector<Ev> all = multi_run(st, p, 12, 12, [](int i) { return (uint16_t)(40 + i); }, 6);
        std::vector<Ev> at5; for (auto& x : all) if (x.tick == 5) at5.push_back(x);
        // 12-body entry = 12 + 40 + 28*11 = 360 B; 17 + 11*360 = 3977 <= 4096 < 17 + 12*360
        check(at5.size() == 11, "12-body entries: the 4096 B cap admits 11 per message");
        printf("  12 vehicles, 12 bodies: tick 5 carries %zu entries (4096 B cap)\n", at5.size());
    }
    {
        State st; Params p = base_params(); p.capKbpsPerPeer = 1;
        std::vector<Ev> v = multi_run(st, p, 1, 2, [](int) { return (uint16_t)85; }, 130);
        int msgTicks = 0; uint32_t lastT = UINT32_MAX;
        for (auto& x : v) if (x.tick != lastT) { msgTicks++; lastT = x.tick; }
        // cap = 1 kbit/s over a 60-tick window = 125 B; one 97 B message per window (ticks 5, 60, 120)
        check(msgTicks == 3, "bandwidth cap: one message per 60-tick window");
        printf("  capKbpsPerPeer=1: messages in ticks 0..130 = %d (expected 3)\n", msgTicks);
    }
}

static void scenario_switch_off() {
    printf("[S5] switch off: the next type-8 frame carries the stop (flag=1, X=natX)\n");
    State st; Params p = base_params(); Scn s; s.to = 200;
    s.hook = [&](uint32_t t) { p.enabled = t < 100; };
    std::vector<Ev> v = of(run(st, p, s), 7);
    bool stop100 = false; for (auto& x : v) if (x.stop && x.tick == 100 && x.flag == 1 && x.x == 85) stop100 = true;
    check(stop100, "switch-off: stop entry at tick 100 with flag=1, X=85");
    bool later = false; for (auto& x : v) if (x.tick > 100) later = true;
    check(!later, "no entries after switch-off");
    check(!peer_active(st, kB), "pair inactive after the stop");
}

static void scenario_rewrite() {
    printf("[S6] ch2 rewrite: active pair X -> lag, other entries untouched, natX kept\n");
    State st; Params p = base_params();
    for (uint32_t t = 0; t <= 5; t++) {
        if (t % 5 == 0) ch2(st, p, kA, make_ch2(t, { make_entry(7, 5, 0, 2, posx(t), 10, 0) }));
        if (t == 0) ch2(st, p, kB, make_ch2(0, { make_entry(7, 85, 0, 2, 0, 10, 0), make_entry(8, 85, 0, 2, 50, 10, 0) }));
        std::vector<Ev> ev; type8(st, p, kB, t, ev);
    }
    check(relay18::is_active(st, kB, 7), "pair 7 active after tick 5");
    std::vector<uint8_t> orig = make_ch2(10, { make_entry(7, 85, 0, 2, 5, 10, 0), make_entry(8, 85, 0, 2, 50, 10, 0) });
    std::vector<uint8_t> edited = ch2(st, p, kB, orig);
    check(!edited.empty() && edited.size() == orig.size(), "frame edited, same size");
    if (!edited.empty()) {
        std::vector<rec::Entry18> es(4); rec::Walk18 w = rec::walk18(edited.data() + 8, (int)edited.size() - 8, es.data(), 4);
        check(w.full && w.entries == 2, "edited frame walks fully with 2 entries");
        check(es[0].gap == 5 && es[1].gap == 85, "only the active vehicle's X changed (7 -> 5, 8 stays 85)");
        // every differing byte must sit in the X field (u16 at entry +5) of vehicle 7; 85 -> 5 changes only the low byte
        rec::Entry18 eo[4]; rec::walk18(orig.data() + 8, (int)orig.size() - 8, eo, 4);
        size_t xo = 8 + eo[0].off + 5;
        int diff = 0; bool onlyX = true;
        for (size_t i = 0; i < orig.size(); i++) if (orig[i] != edited[i]) { diff++; if (i != xo && i != xo + 1) onlyX = false; }
        check(diff >= 1 && onlyX, "only the X field of vehicle 7 differs");
        printf("  ch2 edit: bytes differing = %d, all inside vehicle 7's X field = %s\n", diff, onlyX ? "yes" : "no");
    }
}

static void scenario_reset_and_flags() {
    printf("[S7] reset on close, flag=1 source entries ignored, same-tick duplicates\n");
    {
        State st; Params p = base_params(); Scn s; s.to = 20;
        run(st, p, s);
        reset_peer(st, kB);
        check(!peer_active(st, kB), "reset_peer drops the recipient's pairs");
    }
    {
        State st; Params p = base_params();
        ch2(st, p, kA, make_ch2(0, { make_entry(9, 16447, 1, 2, 0, 0, 0) }));
        ch2(st, p, kA, make_ch2(5, { make_entry(9, 16447, 1, 2, 2.5, 0, 0) }));
        check(st.srcs.find(9) == st.srcs.end() || st.srcs[9].hist.n == 0, "flag=1 entries never become history samples");
    }
    {
        State st; Params p = base_params();
        ch2(st, p, kA, make_ch2(0, { make_entry(11, 5, 0, 2, 0, 0, 0) }));
        ch2(st, p, kA, make_ch2(5, { make_entry(11, 5, 0, 2, 2.5, 0, 0) }));
        ch2(st, p, kC, make_ch2(5, { make_entry(11, 5, 0, 2, 2.5, 0, 0) }));   // same tick from a second peer
        check(st.srcs[11].hist.n == 2 && st.srcs[11].hist.s[1].tick == 5 && st.srcs[11].hist.s[0].tick == 0,
              "same-tick sample from another peer does not reset the history");
    }
}

// lagAuto: a source every 2 ticks (X = 2) makes the pair add every 2 ticks with X = 2; lagAuto off keeps lag 5.
static void scenario_lag_auto() {
    printf("[S8] lagAuto: source X=2 -> entries every 2 ticks with X=2; off -> 5\n");
    for (int autoOn = 1; autoOn >= 0; autoOn--) {
        State st; Params p = base_params(); p.lagAuto = autoOn != 0; Scn s; s.srcX = 2; s.srcPeriod = 2; s.to = 600;
        std::vector<Ev> v = of(run(st, p, s), 7);
        int want = autoOn ? 2 : 5; bool xs = !v.empty(), sp = true; uint32_t last = 0; bool have = false;
        for (auto& e : v) { if (e.stop) continue; if (e.x != want) xs = false; if (have && (int)(e.tick - last) < want) sp = false; last = e.tick; have = true; }
        check(xs && sp && v.size() > 200u / want, autoOn ? "lagAuto on: X=2, >= 2 ticks apart" : "lagAuto off: X=5, >= 5 ticks apart");
        printf("  lagAuto %d: %zu entries\n", autoOn, v.size());
    }
}
static uint16_t expectLag(const State& st, const Params& p, uint64_t sid, uint32_t vid, uint32_t tick) {
    auto it = st.peers.find(sid);
    if (it != st.peers.end()) { auto q = it->second.pairs.find(vid); if (q != it->second.pairs.end() && q->second.lag) return q->second.lag; }
    return clamp_x(lag_for(st, p, vid, tick));
}

// A source that keeps going stale (on 100 ticks, off 100) must not flap: the restart hold doubles after short runs.
static void scenario_flapping() {
    printf("[S9] flapping source: flag=1 at most 4 per 3750 ticks\n");
    State st; Params p = base_params(); Scn s; s.to = 15000;
    s.srcOn = [](uint32_t t) { return (t / 100) % 2 == 0; };
    std::vector<Ev> v = of(run(st, p, s), 7);
    std::vector<uint32_t> fl; for (auto& e : v) if (e.flag) fl.push_back(e.tick);
    size_t worst = 0; for (size_t i = 0, j = 0; i < fl.size(); i++) { while (fl[i] - fl[j] >= 3750) j++; worst = std::max(worst, i - j + 1); }
    check(worst <= 4, "flag=1 <= 4 in any 3750-tick window");
    printf("  flag=1 total %zu, worst window %zu, stops without an entry %llu\n", fl.size(), worst, (unsigned long long)st.cnt.stopUnsent);
}
// Review fixes (2026-12-13): (a) no native rewrite before the start entry went out, (b) idle entries (X = 16447) keep their X,
// (c) a stop is not held back by the bandwidth cap, (d) relay18 off: passive observation is pruned.
static void scenario_review_fixes() {
    printf("[S10] review fixes: rewrite after start only, idle X kept, stop past the budget, pruning while off\n");
    {   // (a) start decided at tick 5 but the append cannot happen (no type-8 frame yet): a ch2 frame must stay as it is
        State st; Params p = base_params();
        ch2(st, p, kA, make_ch2(0, { make_entry(7, 5, 0, 2, 0, 10, 0) }));
        ch2(st, p, kB, make_ch2(0, { make_entry(7, 85, 0, 2, 0, 10, 0) }));
        ch2(st, p, kA, make_ch2(5, { make_entry(7, 5, 0, 2, 2.5, 10, 0) }));
        // the start is decided but the budget (0) holds the start entry back: active, nothing sent
        p.capKbpsPerPeer = 0; std::vector<Ev> ev; type8(st, p, kB, 5, ev);
        check(relay18::is_active(st, kB, 7) && ev.empty(), "(a) pair active, start entry held back");
        std::vector<uint8_t> e = ch2(st, p, kB, make_ch2(6, { make_entry(7, 85, 0, 2, 3, 10, 0) }));
        check(e.empty(), "(a) no native rewrite before the start entry went out");
    }
    {   // (b) active pair, then the server sends the vehicle's idle entry (X = 16447, flag 1): untouched
        State st; Params p = base_params(); std::vector<Ev> ev;
        for (uint32_t t = 0; t <= 10; t++) {
            if (t % 5 == 0) ch2(st, p, kA, make_ch2(t, { make_entry(7, 5, 0, 2, posx(t), 10, 0) }));
            if (t == 0) ch2(st, p, kB, make_ch2(0, { make_entry(7, 85, 0, 2, 0, 10, 0) }));
            type8(st, p, kB, t, ev);
        }
        std::vector<uint8_t> e = ch2(st, p, kB, make_ch2(11, { make_entry(7, 16447, 1, 2, 5, 10, 0) }));
        check(relay18::is_active(st, kB, 7) && e.empty(), "(b) idle entry of an active pair keeps X = 16447");
    }
    {   // (c) cap lowered to 0 after the start, then relay18 off: the stop entry still goes out
        State st; Params p = base_params(); std::vector<Ev> ev;
        for (uint32_t t = 0; t <= 20; t++) {
            if (t % 5 == 0) ch2(st, p, kA, make_ch2(t, { make_entry(7, 5, 0, 2, posx(t), 10, 0) }));
            if (t == 0) ch2(st, p, kB, make_ch2(0, { make_entry(7, 85, 0, 2, 0, 10, 0) }));
            if (t == 15) { p.capKbpsPerPeer = 0; p.enabled = false; }
            type8(st, p, kB, t, ev);
        }
        bool stop = false; for (auto& x : ev) if (x.stop && x.flag == 1 && x.x == 85) stop = true;
        check(stop && !relay18::peer_active(st, kB), "(c) stop entry sent although the budget is 0");
    }
    {   // (e) Steam refuses the frame with the start entry: rollback, the next frame carries the start snap again
        State st; Params p = base_params(); std::vector<Ev> ev;
        ch2(st, p, kA, make_ch2(0, { make_entry(7, 5, 0, 2, 0, 10, 0) }));
        ch2(st, p, kB, make_ch2(0, { make_entry(7, 85, 0, 2, 0, 10, 0) }));
        ch2(st, p, kA, make_ch2(5, { make_entry(7, 5, 0, 2, 2.5, 10, 0) }));
        type8(st, p, kB, 5, ev);
        bool first = ev.size() == 1 && ev[0].flag == 1;
        relay18::rollback(st, kB, 5); ev.clear();
        type8(st, p, kB, 6, ev);
        check(first && ev.size() == 1 && ev[0].flag == 1 && st.cnt.rollbacks == 1, "(e) refused start frame: start snap sent again next tick");
    }
    {   // (d) relay18 off, only on_ch2 runs: 300 vehicles seen once are dropped after a minute
        State st; Params p = base_params(); p.enabled = false;
        for (uint32_t v = 1; v <= 300; v++) ch2(st, p, kA, make_ch2(v, { make_entry(1000 + v, 5, 0, 2, 0, 10, 0) }));
        size_t before = st.srcs.size();
        ch2(st, p, kA, make_ch2(300 + 3750 * 2, { make_entry(1, 5, 0, 2, 0, 10, 0) }));
        check(before >= 300 && st.srcs.size() <= 2, "(d) passive sources pruned while relay18 is off");
        printf("  (d) sources %zu -> %zu\n", before, st.srcs.size());
    }
}
// Codex review on PR #2 (2026-12-13): (a) only the heavy body is extrapolated, (b) a vehicle going idle restarts the
// history at the idle pose (no extrapolation past it, the stop fallback carries the idle pose).
static double ent_pos(const std::vector<uint8_t>& e, int i) {
    rec::Entry18 ee{ 0, 0, 0, (uint16_t)rec::U16(e.data(), (int)e.size(), 8), (uint16_t)rec::U16(e.data(), (int)e.size(), 10), 0, (int)e.size() };
    int o = rec::t18_body_off(ee, i);
    if (i == ee.heavy) { double d; memcpy(&d, e.data() + o + 16, 8); return d; }
    float f; memcpy(&f, e.data() + o + 16, 4); return f;
}
static void scenario_codex_fixes() {
    printf("[S11] Codex fixes: heavy body only extrapolated, idle entry restarts the history\n");
    {   // (a) body1 moves with body0 in the samples (relative pose changing): the built entry keeps body1 = newest
        T18Dense d;
        auto e0 = make_ch2(0, { make_entry(7, 5, 0, 3, 0.0, 10, 0) }), e1 = make_ch2(5, { make_entry(7, 5, 0, 3, 2.5, 10, 0) });
        rec::Entry18 es[4];
        rec::walk18(e0.data() + 8, (int)e0.size() - 8, es, 4); t18_dense_observe(d, e0.data() + 8, es[0], 0, false);
        rec::walk18(e1.data() + 8, (int)e1.size() - 8, es, 4); t18_dense_observe(d, e1.data() + 8, es[0], 5, false);
        std::vector<uint8_t> out; bool ok = t18_dense_build(d, 10, 5, out);
        double b0 = ok ? ent_pos(out, 0) : -1, b1 = ok ? ent_pos(out, 1) : -1, b2 = ok ? ent_pos(out, 2) : -1;
        check(ok && fabs(b0 - 5.0) < 1e-6, "(a) heavy body extrapolated (2.5 -> 5.0)");
        check(ok && fabs(b1 - 2.6) < 1e-4 && fabs(b2 - 2.7) < 1e-4, "(a) other bodies keep the newest native pose (2.6, 2.7)");
        printf("  (a) body0 %.3f body1 %.3f body2 %.3f\n", b0, b1, b2);
    }
    {   // (b) moving samples at 0 and 5, then the idle entry (X = 16447, flag 1) at 6 at x = 3
        State st; Params p = base_params(); std::vector<Ev> ev;
        ch2(st, p, kB, make_ch2(0, { make_entry(7, 85, 0, 2, 0, 10, 0) }));
        for (uint32_t t = 0; t <= 5; t++) {
            if (t % 5 == 0) ch2(st, p, kA, make_ch2(t, { make_entry(7, 5, 0, 2, posx(t), 10, 0) }));
            type8(st, p, kB, t, ev);
        }
        ch2(st, p, kA, make_ch2(6, { make_entry(7, 16447, 1, 2, 3.0, 10, 0) }));
        const T18Dense& h = st.srcs[7].hist;
        std::vector<uint8_t> out;
        check(h.n == 1 && fabs(h.s[1].bodies[0].pos[0] - 3.0) < 1e-9 && !t18_dense_build(h, 10, 5, out) && st.cnt.idleResets == 1,
              "(b) idle entry: history restarts at the idle pose, nothing is extrapolated");
        ev.clear(); p.enabled = false;
        for (uint32_t t = 7; t <= 200; t++) type8(st, p, kB, t, ev);
        bool stopOk = false; for (auto& x : ev) if (x.stop) stopOk = true;
        check(stopOk && fabs(ent_pos(st.srcs[7].hist.tmpl, 0) - 3.0) < 1e-9, "(b) stop goes out with the idle pose as the template");
    }
}
// Codex review round 2: a stop at the tick of a native entry already sent to the recipient is held one tick.
static void scenario_same_tick() {
    printf("[S12] transition entries are not sent at the tick of a native entry\n");
    State st; Params p = base_params(); std::vector<Ev> ev;
    for (uint32_t t = 0; t <= 90; t++) {
        if (t % 5 == 0) ch2(st, p, kA, make_ch2(t, { make_entry(7, 5, 0, 2, posx(t), 10, 0) }));
        if (t == 85) p.enabled = false;
        if (t % 85 == 0) ch2(st, p, kB, make_ch2(t, { make_entry(7, 85, 0, 2, posx(t), 10, 0) }));   // native before type-8
        type8(st, p, kB, t, ev);
    }
    uint32_t stopAt = 0; for (auto& x : ev) if (x.stop) stopAt = x.tick;
    check(stopAt == 86 && st.cnt.deferredSameTick >= 1, "stop held from 85 (native at 85) to 86");
    printf("  stop at %u, deferred %llu\n", stopAt, (unsigned long long)st.cnt.deferredSameTick);
}
static int run_unit_tests() {
    scenario_start_stop_hold();
    scenario_band();
    scenario_natx_band();
    scenario_caps();
    scenario_switch_off();
    scenario_rewrite();
    scenario_reset_and_flags();
    scenario_lag_auto();
    scenario_flapping();
    scenario_review_fixes();
    scenario_codex_fixes();
    scenario_same_tick();
    printf("unit scenarios: %s\n", g_fail ? "FAILED" : "all ok");
    return g_fail;
}

// ---------- capture replay ----------
struct PairStat { uint64_t adds = 0, snaps = 0, stops = 0, flag1 = 0; uint32_t first = 0, last = 0; std::vector<std::pair<uint32_t, int>> fl; };   // fl: (tick, code) code = 10*kind + why; kind 1 start, 2 stop
int main(int argc, char** argv) {
    if (argc < 2) { printf("usage: test_relay18 <file.swcap> [--off] [--watch <peer> <vehicle>]\n"); return 1; }
    bool off = false; uint64_t wPeer = 76561199213701021ULL; uint32_t wVeh = 114540;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--off")) off = true;
        else if (!strcmp(argv[i], "--watch") && i + 2 < argc) { wPeer = strtoull(argv[i + 1], nullptr, 10); wVeh = (uint32_t)strtoul(argv[i + 2], nullptr, 10); i += 2; }
    }
    int unit = run_unit_tests();
    if (unit) { printf("RESULT: FAIL (unit)\n"); return 2; }

    FILE* f = fopen(argv[1], "rb");
    if (!f) { printf("cannot open %s\n", argv[1]); return 1; }
    char hdr[7] = {0}; fread(hdr, 1, 6, f);
    if (hdr[0] != 'S' || hdr[5] != 0x02) { printf("not SWCAP v2\n"); fclose(f); return 1; }

    Params p = base_params(); p.enabled = !off; p.lagAuto = true;   // as the DLL (Cfg default)
    std::map<int, uint64_t> lagHist;
    State st;
    uint64_t frames = 0, ch2Full = 0, ch2Edited = 0, ch2XChanged = 0, t8 = 0, t8Edited = 0, addedEnt = 0, addedBytes = 0;
    uint64_t chkBytesBad = 0, chkEntBad = 0, chkPrefixBad = 0, chkMsgBad = 0, chkXBad = 0, chkSpacingBad = 0, chkSnapBad = 0,
             chkRewriteBad = 0, chkFlagBad = 0, chkStopBad = 0, chkNoSnapBad = 0, chkStartWireBad = 0, nativeSameTick = 0, flagCapBad = 0;
    uint64_t maxFlagWin = 0; uint64_t lastBad = 0;
    std::map<std::pair<uint64_t, uint32_t>, uint32_t> natOrig;            // original native X per (recipient, vehicle)
    std::map<std::pair<uint64_t, uint32_t>, uint32_t> lastAny;             // tick of the last added entry (any kind)
    std::map<std::pair<uint64_t, uint32_t>, uint32_t> lastNativeTick;      // tick of the last native entry to the recipient
    std::map<std::pair<uint64_t, uint32_t>, bool> sawSnap;                  // a snap was sent since the last stop
    std::map<std::pair<uint64_t, uint32_t>, std::deque<uint32_t>> flags;   // flag=1 ticks per pair (sliding 3750)
    std::map<std::pair<uint64_t, uint32_t>, PairStat> stats;
    std::vector<uint8_t> buf;
    uint64_t events = 0;
    for (;;) {
        uint8_t dir; if (fread(&dir, 1, 1, f) != 1) break;
        uint64_t seq, tickMs, sid; int32_t ch, flags_; uint32_t orig, stored;
        if (fread(&seq, 8, 1, f) != 1 || fread(&tickMs, 8, 1, f) != 1 || fread(&sid, 8, 1, f) != 1 ||
            fread(&ch, 4, 1, f) != 1 || fread(&flags_, 4, 1, f) != 1 || fread(&orig, 4, 1, f) != 1 || fread(&stored, 4, 1, f) != 1) break;
        buf.resize(stored); if (stored && fread(buf.data(), 1, stored, f) != stored) break;
        events++;
        if (dir != 0 || stored != orig || stored < 28) continue;
        if (*reinterpret_cast<const uint32_t*>(buf.data()) != 0) continue;      // frag == 0 only (as the hook)
        uint32_t bodyLen = rec::U32(buf.data(), (int)stored, 4);
        if (bodyLen != stored - 8) continue;
        // ---- ch2 msgType 18 ----
        if (ch == 2 && stored - 8 >= 24 && rec::U32(buf.data(), (int)stored, 12) == 18) {
            frames++;
            std::vector<rec::Entry18> es(kMaxFrameEnt);
            rec::Walk18 w = rec::walk18(buf.data() + 8, (int)stored - 8, es.data(), kMaxFrameEnt);
            if (!w.full || w.entries > kMaxFrameEnt) continue;
            ch2Full++;
            uint32_t ftick = rec::U32(buf.data(), (int)stored, 16);
            // natives to this recipient: test's own record of the original X (before any rewrite)
            for (int i = 0; i < w.entries; i++) {
                if (!usable_sample(es[i])) continue;                 // same rule as the module: X in 1..720
                auto key = std::make_pair(sid, es[i].vehicleId);
                natOrig[key] = es[i].gap;
                lastNativeTick[key] = ftick;
                auto la = lastAny.find(key);
                if (la != lastAny.end() && la->second == ftick) nativeSameTick++;
            }
            uint32_t nc = 0; uint8_t* c = on_ch2(st, p, sid, buf.data(), stored, es.data(), w.entries, nc);
            if (c) {
                ch2Edited++;
                // (d) only X bytes change, only on active pairs, walks fully, X = lag there
                std::vector<rec::Entry18> ed(kMaxFrameEnt);
                rec::Walk18 we = rec::walk18(c + 8, (int)nc - 8, ed.data(), kMaxFrameEnt);
                bool good = we.full && we.entries == w.entries && nc == stored;
                if (good) for (int i = 0; i < w.entries && good; i++) {
                    if (ed[i].off != es[i].off || ed[i].len != es[i].len) { good = false; break; }
                    bool xdiff = ed[i].gap != es[i].gap;
                    if (xdiff) {
                        ch2XChanged++;
                        good = is_active(st, sid, es[i].vehicleId) && ed[i].gap == expectLag(st, p, sid, es[i].vehicleId, ftick);
                    }
                    for (int k = es[i].off; k < es[i].off + es[i].len && good; k++) {
                        bool inX = (k == es[i].off + 5 || k == es[i].off + 6);
                        if (!inX && buf[8 + k] != c[8 + k]) good = false;
                    }
                }
                if (!good) { chkRewriteBad++; }
                free(c);
            }
            continue;
        }
        // ---- type-8 frame to this recipient: append ----
        if (ch == 0 && stored - 8 >= 20 && rec::U32(buf.data(), (int)stored, 12) == 8) {
            if (!(p.enabled || peer_active(st, sid))) continue;
            t8++;
            uint32_t tick = rec::U32(buf.data(), (int)stored, 16);
            std::vector<Added> log; uint32_t nc = 0;
            uint8_t* c = apply_type8(st, p, sid, tick, buf.data(), stored, nc, &log);
            if (!c) continue;
            t8Edited++;
            // (a) prefix unchanged except bodyLen and messageCount; the message walks with the logged entries
            bool prefOk = nc > stored && rec::U32(c, (int)nc, 0) == 0 && rec::U32(c, (int)nc, 4) == nc - 8 &&
                          rec::U32(c, (int)nc, 8) == rec::U32(buf.data(), (int)stored, 8) + 1 &&
                          memcmp(c + 12, buf.data() + 12, stored - 12) == 0;
            if (!prefOk) chkPrefixBad++;
            std::vector<uint8_t> chk(4 + (nc - stored)); uint32_t one = 1; memcpy(chk.data(), &one, 4);
            memcpy(chk.data() + 4, c + stored, nc - stored);
            std::vector<rec::Entry18> me(64);
            rec::Walk18 wm = rec::walk18(chk.data(), (int)chk.size(), me.data(), 64);
            bool msgOk = wm.full && wm.entries == (int)log.size() && rec::U32(chk.data(), (int)chk.size(), 4) == 18 &&
                         rec::U32(chk.data(), (int)chk.size(), 8) == tick && rec::U32(chk.data(), (int)chk.size(), 16) == tick;
            if (!msgOk) chkMsgBad++;
            // (c) bytes and entry count
            uint32_t added = nc - stored;
            if (added > kMaxAppendBytes) chkBytesBad++;
            if ((int)log.size() > p.maxPerSend) chkEntBad++;
            addedBytes += added;
            // (b) per entry: X, flag, spacing, start snap, stop X, flag=1 count
            for (size_t i = 0; i < log.size(); i++) {
                const Added& a = log[i];
                auto key = std::make_pair(sid, a.vid);
                const rec::Entry18* we2 = i < (size_t)wm.entries ? &me[i] : nullptr;
                uint8_t wireFlag = we2 ? we2->flag : 255; uint16_t wireX = we2 ? we2->gap : 0;
                if (!we2 || wireFlag != a.flag || wireX != a.x) chkXBad++;
                addedEnt++;
                PairStat& ps = stats[key];
                ps.adds++; if (ps.first == 0) ps.first = tick; ps.last = tick;
                if (a.stop) {                                               // stop: X = natX, flag=1 iff natX > 2 x lag
                    ps.stops++; if (a.flag) ps.fl.push_back({ tick, 20 + a.why });
                    auto nit = natOrig.find(key);
                    if (wireFlag != (stop_snaps(wireX, a.lag) ? 1 : 0) || nit == natOrig.end() || wireX != nit->second) chkStopBad++;
                    sawSnap[key] = false;
                } else if (a.snap) {                                        // start: flag=1, X = lag
                    ps.snaps++; if (a.flag) ps.fl.push_back({ tick, 10 });
                    if (wireFlag != 1 || wireX != a.lag || a.lag > (p.lag < 1 ? 1 : p.lag)) chkSnapBad++;
                    sawSnap[key] = true;
                } else {                                                    // regular: flag=0, X = lag, spacing, after a snap
                    if (wireFlag != 0 || wireX != a.lag || a.lag > (p.lag < 1 ? 1 : p.lag)) chkXBad++;
                    if (!sawSnap[key]) chkNoSnapBad++;
                    auto la = lastAny.find(key);
                    if (la != lastAny.end() && (int32_t)(tick - la->second) < a.lag) chkSpacingBad++;
                    lagHist[a.lag]++;
                }
                if (a.flag) {
                    auto& dq = flags[key];
                    while (!dq.empty() && (int32_t)(tick - dq.front()) >= 3750) dq.pop_front();
                    dq.push_back(tick); ps.flag1++;
                    if (dq.size() > 4) flagCapBad++;
                    if (dq.size() > maxFlagWin) maxFlagWin = dq.size();
                }
                lastAny[key] = tick;
                auto nl = lastNativeTick.find(key);
                if (nl != lastNativeTick.end() && nl->second == tick) nativeSameTick++;
            }
            free(c);
        }
    }
    fclose(f);
    printf("capture %s: events %llu, ch2 msgType18 frames (full walk) %llu, type-8 frames %llu\n", argv[1],
           (unsigned long long)events, (unsigned long long)ch2Full, (unsigned long long)t8);
    printf("  ch2 frames edited %llu, native X rewritten %llu (relay18 %s)\n", (unsigned long long)ch2Edited,
           (unsigned long long)ch2XChanged, off ? "OFF" : "ON");
    printf("  type-8 frames with an appended message %llu, entries added %llu, bytes added %llu\n",
           (unsigned long long)t8Edited, (unsigned long long)addedEnt, (unsigned long long)addedBytes);
    printf("  counters: pairs started %llu, stopped %llu, snaps start %llu / stop %llu, refused %llu, paused %llu, budget skips %llu, stop without template %llu\n",
           (unsigned long long)st.cnt.pairsStarted, (unsigned long long)st.cnt.pairsStopped,
           (unsigned long long)st.cnt.snapsStart, (unsigned long long)st.cnt.snapsStop, (unsigned long long)st.cnt.refusedAppends,
           (unsigned long long)st.cnt.paused, (unsigned long long)st.cnt.budgetSkips, (unsigned long long)st.cnt.stopNoTemplate);
    printf("  active pairs at end %d; native entries to a recipient at the same tick as an added one: %llu (reference)\n",
           active_pairs(st), (unsigned long long)nativeSameTick);
    uint64_t pairsWith = 0; for (auto& kv : stats) if (kv.second.adds) pairsWith++;
    printf("  (recipient, vehicle) pairs with added entries: %llu; max flag=1 in any 3750-tick window: %llu\n",
           (unsigned long long)pairsWith, (unsigned long long)maxFlagWin);
    printf("  stop reasons (decisions committed): off %llu, natX<relayMinGap %llu, source stale/none %llu, I_src too high %llu\n",
           (unsigned long long)st.cnt.stopWhy[1], (unsigned long long)st.cnt.stopWhy[2],
           (unsigned long long)st.cnt.stopWhy[3], (unsigned long long)st.cnt.stopWhy[4]);
    if (getenv("T18R_FLAPS")) {   // diagnostics: the pair with the most flag=1 entries, its flag=1 timeline
        const PairStat* worst = nullptr; std::pair<uint64_t, uint32_t> wk{};
        for (auto& kv : stats) if (!worst || kv.second.flag1 > worst->flag1) { worst = &kv.second; wk = kv.first; }
        if (worst) {
            printf("  worst pair peer %llu vehicle %u (flag=1 %llu): kind 1=start 2=stop, why 1 off 2 natX 3 stale 4 I_src\n",
                   (unsigned long long)wk.first, wk.second, (unsigned long long)worst->flag1);
            size_t k = 0;
            for (auto& e : worst->fl) { if (k++ >= 60) break; printf("    tick %u kind %d why %d\n", e.first, e.second / 10, e.second % 10); }
        }
    }
    auto wit = stats.find(std::make_pair(wPeer, wVeh));
    if (wit != stats.end()) {
        const PairStat& w2 = wit->second;
        printf("  watch peer %llu vehicle %u: added %llu (snap %llu, stop %llu, flag=1 %llu), ticks %u..%u\n",
               (unsigned long long)wPeer, wVeh, (unsigned long long)w2.adds, (unsigned long long)w2.snaps,
               (unsigned long long)w2.stops, (unsigned long long)w2.flag1, w2.first, w2.last);
    } else printf("  watch peer %llu vehicle %u: no entries added\n", (unsigned long long)wPeer, wVeh);
    struct Row { const char* name; uint64_t v; } rows[] = {
        { "entry spacing (regular, >= lag)", chkSpacingBad },
        { "entry bytes <= 4096 per frame", chkBytesBad }, { "entries <= maxPerSend", chkEntBad },
        { "prefix unchanged (bodyLen/count only)", chkPrefixBad }, { "message walks, tick = frame tick", chkMsgBad },
        { "entry X / flag as logged", chkXBad }, { "start snap flag=1, X=lag", chkSnapBad },
        { "regular entry after a start snap", chkNoSnapBad }, { "stop flag=1, X=natX", chkStopBad },
        { "flag=1 at most 4 per 3750 ticks", flagCapBad }, { "ch2 rewrite only X of active pairs", chkRewriteBad } };
    uint64_t total = 0;
    for (auto& r : rows) { printf("  check %-42s %s (%llu)\n", r.name, r.v ? "FAIL" : "ok", (unsigned long long)r.v); total += r.v; }
    (void)lastBad; (void)chkStartWireBad;
    printf("  added entries by lag:"); for (auto& [l, n] : lagHist) printf(" %d:%llu", l, (unsigned long long)n); printf("\n");
    if (total) { printf("RESULT: FAIL (%llu violations)\n", (unsigned long long)total); return 2; }
    printf("RESULT: ok\n");
    return 0;
}
