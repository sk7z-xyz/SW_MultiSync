// t18dbg.h — one-vehicle edits of the msgType 18 stream (IPC debug.t18). Header-only so tools/rectest/test_t18
// can run the exact edit code on captured frames. Experiments only; see docs/progress/type18-relay.md.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include "rec.h"

// debug.t18: one-vehicle edits of the msgType 18 (transform_stream, ch2) stream to ONE peer, to learn how the
// client treats the entry fields (progress doc docs/progress/type18-relay.md, experiments E1..E4). Never on by
// default, never in the GUI, every use is logged. The edit is made on a COPY and only sent if the copy still
// walks as a whole (rec::walk18 full with the expected entry count); otherwise the original goes out.
//   dup  : append a byte-identical copy of the vehicle's entry (E1)
//   pos  : add `value` metres to the height (y) of every body of the entry (E2)
//   gap  : set the entry's u16 X to `value` (E3)
//   flag : set the entry's u8 flag to `value` (E4)
//   dense: on every frame to the peer WITHOUT the vehicle, append a predicted entry with X = `value`; on frames
//          WITH the vehicle's native entry, set that entry's X to `value` (pose untouched). Prediction = linear
//          extrapolation from the last two native samples to the frame tick (promise model with Lambda = X:
//          pose = predict(ETA - Lambda) = predict(tick)). `remaining` counts frames touched.
//   dense8: like dense, but the predicted entry rides on the peer's type-8 frame (ch0, sent every tick) as a second
//          message `u32 18 | u32 tick | u32 blobLen | blob` (frame messageCount 1 -> 2), so it does not depend on a
//          ch2 frame being sent to the peer. The client reads messageCount messages per frame and
//          applies every id 18 unconditionally (seen live: appended messages are accepted).
struct T18Dbg { uint32_t vid = 0; std::string kind; double value = 0; int remaining = 0; uint64_t untilMs = 0;
                int pace = 0;                                    // dense/dense8: ticks between added entries (0 = value)
                int snap = 0;                                    // dense8: send the next N added entries with flag=1 (client drops queued samples -> D = X at once)
                uint64_t src = 0;                                // dense/dense8: learn the vehicle from this peer's stream (0 = the target's own)
                int appended = 0, rewritten = 0, skipped = 0; };   // dense counters (logged)

// ---- dense: per-(peer, vehicle) native samples ----
struct T18Pose { double pos[3]; float rot[4]; };
struct T18Sample { uint32_t tick = 0; uint16_t gap = 0; std::vector<T18Pose> bodies; };
struct T18Dense {
    T18Sample s[2]; int n = 0;                 // s[1] = newest
    std::vector<uint8_t> tmpl;                 // newest native entry bytes (header + bodies)
    uint16_t bodyCount = 0, heavy = 0;
    uint32_t lastOut = 0; bool hasOut = false;  // tick of the last entry the peer got for the vehicle (native or added)
};
// Pacing: one entry per X ticks (frames to a peer can be 1..4 ticks apart; adding to all of them would be denser
// and heavier than the promise cadence under test).
static bool t18_dense_due(const T18Dense& d, uint32_t tick, uint16_t gap) { return !d.hasOut || (int32_t)(tick - d.lastOut) >= (int32_t)gap; }
// Reads the poses of every body of an entry of `body` (the msgType 18 body, after the transport header).
static void t18_read_poses(const uint8_t* body, const rec::Entry18& e, std::vector<T18Pose>& out) {
    out.resize(e.bodyCount);
    for (int i = 0; i < e.bodyCount; i++) {
        int o = rec::t18_body_off(e, i); T18Pose& p = out[i];
        memcpy(p.rot, body + o, 16);
        if (i == (int)e.heavy) memcpy(p.pos, body + o + 16, 24);
        else { float f[3]; memcpy(f, body + o + 16, 12); for (int k = 0; k < 3; k++) p.pos[k] = f[k]; }
    }
}
// Feed a native entry of the vehicle (frame tick `tick`). A body-layout change restarts the history.
// `own` = the sample is also an entry the target peer itself received (then it counts as the last one sent to it);
// false for a sample learned from another peer's stream (dense `src`).
static void t18_dense_observe(T18Dense& d, const uint8_t* body, const rec::Entry18& e, uint32_t tick, bool own = true) {
    if (d.n > 0 && (d.bodyCount != e.bodyCount || d.heavy != e.heavy || tick <= d.s[1].tick)) d.n = 0;
    T18Sample t; t.tick = tick; t.gap = e.gap; t18_read_poses(body, e, t.bodies);
    if (d.n == 0) { d.s[0] = t; d.s[1] = t; d.n = 1; }       // s[1] is always the newest
    else { d.s[0] = d.s[1]; d.s[1] = t; d.n = 2; }
    d.tmpl.assign(body + e.off, body + e.off + e.len);
    d.bodyCount = e.bodyCount; d.heavy = e.heavy;
    if (own) { d.lastOut = tick; d.hasOut = true; }
}
// Predicted entry for frame tick `tick` with X = `gap`, or false when there is no usable velocity:
// fewer than two samples, samples too far apart (> 4 x the older one's X), or the newest sample older than
// 2 x its own X (the server should have sent a fresh one by then; the vehicle may be gone for this peer), or the
// heavy body moved faster than kT18MaxSpeed between them (a teleport / respawn, not motion to extrapolate).
constexpr double kT18MaxSpeed = 8.0;           // m per tick (= 500 m/s at 62.5 ticks/s)
static bool t18_dense_build(const T18Dense& d, uint32_t tick, uint16_t gap, std::vector<uint8_t>& out) {
    if (d.n < 2 || d.tmpl.empty()) return false;
    const T18Sample &a = d.s[0], &b = d.s[1];
    uint32_t dt = b.tick - a.tick, age = tick - b.tick;
    if (dt == 0 || (int32_t)(tick - b.tick) < 0) return false;   // age 0 = the newest sample itself (src mode)
    if (dt > 4u * (a.gap ? a.gap : 1) || age > 2u * (b.gap ? b.gap : 1)) return false;
    double k = (double)age / dt, mv = 0;
    for (int c = 0; c < 3; c++) { double v = b.bodies[d.heavy].pos[c] - a.bodies[d.heavy].pos[c]; mv += v * v; }
    if (sqrt(mv) > kT18MaxSpeed * dt) return false;
    out = d.tmpl;
    memcpy(out.data() + 5, &gap, 2);
    rec::Entry18 e{ 0, gap, out[7], d.bodyCount, d.heavy, 0, (int)out.size() };
    // Only the heavy body (world pose) is extrapolated. The others carry poses relative to it (seen: f32 offsets of a
    // few metres) and keep the newest native values from the template (目的と設計.md §4 invariant 5).
    for (int i = 0; i < d.bodyCount; i++) {
        if (i != (int)d.heavy) continue;
        const T18Pose &p0 = a.bodies[i], &p1 = b.bodies[i];
        double q0[4], q[4], nn = 0, dot = 0;
        for (int c = 0; c < 4; c++) { q0[c] = p0.rot[c]; dot += q0[c] * p1.rot[c]; }
        if (dot < 0) for (int c = 0; c < 4; c++) q0[c] = -q0[c];        // same hemisphere before extrapolating
        for (int c = 0; c < 4; c++) { q[c] = p1.rot[c] + (p1.rot[c] - q0[c]) * k; nn += q[c] * q[c]; }
        nn = sqrt(nn); if (nn < 1e-6) return false;
        float r[4]; for (int c = 0; c < 4; c++) r[c] = (float)(q[c] / nn);
        int o = rec::t18_body_off(e, i);
        memcpy(out.data() + o, r, 16);
        double pos[3]; for (int c = 0; c < 3; c++) pos[c] = p1.pos[c] + (p1.pos[c] - p0.pos[c]) * k;
        if (i == (int)d.heavy) memcpy(out.data() + o + 16, pos, 24);
        else { float f[3] = { (float)pos[0], (float)pos[1], (float)pos[2] }; memcpy(out.data() + o + 16, f, 12); }
    }
    return true;
}
// Appends `ent` (a complete entry) before the terminator of the frame `orig` (transport header + body) and
// fixes bodyLen / blobLen. Returns a malloc'd copy, or nullptr if the result does not walk with one more entry.
static uint8_t* t18_append_entry(const uint8_t* orig, uint32_t cub, const uint8_t* ent, int elen, uint32_t& outcub) {
    int blen = (int)cub - 8, nblen = blen + elen;
    rec::Walk18 w0 = rec::walk18(orig + 8, blen);
    if (!w0.full) return nullptr;
    uint8_t* s = static_cast<uint8_t*>(malloc(cub + elen));
    if (!s) return nullptr;
    memcpy(s, orig, 8 + blen - 1);
    memcpy(s + 8 + blen - 1, ent, elen);
    s[8 + nblen - 1] = 0;
    uint32_t v = (uint32_t)nblen; memcpy(s + 4, &v, 4);
    v = (uint32_t)(nblen - 16); memcpy(s + 8 + 12, &v, 4);
    rec::Walk18 w = rec::walk18(s + 8, nblen);
    if (!w.full || w.entries != w0.entries + 1) { free(s); return nullptr; }
    outcub = (uint32_t)(8 + nblen);
    return s;
}
static uint8_t* apply_t18(const T18Dbg& d, const rec::Entry18& e, const uint8_t* orig, uint32_t cub, uint32_t& outcub) {
    int blen = (int)cub - 8;
    int extra = d.kind == "dup" ? e.len : 0;
    uint8_t* s = static_cast<uint8_t*>(malloc(cub + extra));
    if (!s) return nullptr;
    uint8_t* body = s + 8; int nblen = blen + extra;
    if (d.kind == "dup") {
        memcpy(s, orig, 8 + blen - 1);                               // everything up to the terminator
        memcpy(s + 8 + blen - 1, orig + 8 + e.off, e.len);           // the duplicate entry
        s[8 + blen - 1 + e.len] = 0;                                 // terminator
        uint32_t v = (uint32_t)nblen; memcpy(s + 4, &v, 4);          // frame bodyLen
        v = (uint32_t)(nblen - 16); memcpy(body + 12, &v, 4);        // blobLen
    } else {
        memcpy(s, orig, cub);
        if (d.kind == "pos") {
            for (int i = 0; i < e.bodyCount; i++) {
                int o = rec::t18_body_off(e, i);
                if (i == (int)e.heavy) { double y; memcpy(&y, body + o + 24, 8); y += d.value; memcpy(body + o + 24, &y, 8); }
                else                   { float y;  memcpy(&y, body + o + 20, 4); y += (float)d.value; memcpy(body + o + 20, &y, 4); }
            }
        } else if (d.kind == "gap") { uint16_t x = (uint16_t)d.value; memcpy(body + e.off + 5, &x, 2); }
        else if (d.kind == "flag") body[e.off + 7] = (uint8_t)d.value;
    }
    rec::Entry18 chk[64];
    int want = 0; { rec::Walk18 w0 = rec::walk18(orig + 8, blen); want = w0.entries + (d.kind == "dup" ? 1 : 0); }
    rec::Walk18 w = rec::walk18(body, nblen, chk, 64);
    if (!w.full || w.entries != want) { free(s); return nullptr; }
    outcub = (uint32_t)(8 + nblen);
    return s;
}

// dense8: a complete msgType 18 message (without the frame's messageCount) carrying one entry.
static void t18_build_msg(uint32_t tick, const std::vector<uint8_t>& ent, std::vector<uint8_t>& msg) {
    uint32_t blobLen = (uint32_t)(4 + ent.size() + 1), id = 18;
    msg.resize(12 + blobLen);
    memcpy(msg.data(), &id, 4); memcpy(msg.data() + 4, &tick, 4); memcpy(msg.data() + 8, &blobLen, 4);
    memcpy(msg.data() + 12, &tick, 4);
    memcpy(msg.data() + 16, ent.data(), ent.size());
    msg[msg.size() - 1] = 0;
}
// Appends `msg` (one msgType 18 message carrying `n` entries) as one more message to the frame `orig` (transport
// header u32 0 | u32 bodyLen, body = u32 count, ...): count + 1, bodyLen + msg. Refuses (nullptr) a fragment, an
// inconsistent length, a count outside 1..16, or a msg that does not walk as a msgType 18 message with exactly n entries.
static uint8_t* t18_append_msg_n(const uint8_t* orig, uint32_t cub, const std::vector<uint8_t>& msg, int n, uint32_t& outcub) {
    if (cub < 12 || rec::U32(orig, (int)cub, 0) != 0 || rec::U32(orig, (int)cub, 4) != cub - 8) return nullptr;
    uint32_t count = rec::U32(orig, (int)cub, 8);
    if (count < 1 || count > 16 || n < 1) return nullptr;
    std::vector<uint8_t> chk(4 + msg.size()); uint32_t one = 1;
    memcpy(chk.data(), &one, 4); memcpy(chk.data() + 4, msg.data(), msg.size());
    rec::Walk18 w = rec::walk18(chk.data(), (int)chk.size());
    if (!w.full || w.entries != n) return nullptr;
    uint8_t* s = static_cast<uint8_t*>(malloc(cub + msg.size()));
    if (!s) return nullptr;
    memcpy(s, orig, cub);
    memcpy(s + cub, msg.data(), msg.size());
    uint32_t v = (uint32_t)(cub - 8 + msg.size()); memcpy(s + 4, &v, 4);
    v = count + 1; memcpy(s + 8, &v, 4);
    outcub = (uint32_t)(cub + msg.size());
    return s;
}
// dense8 (one entry): the original single-entry form.
static uint8_t* t18_append_msg(const uint8_t* orig, uint32_t cub, const std::vector<uint8_t>& msg, uint32_t& outcub) {
    return t18_append_msg_n(orig, cub, msg, 1, outcub);
}
