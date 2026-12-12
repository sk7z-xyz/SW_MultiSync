// Offline check of the debug.t18 edit code (src/hook/t18dbg.h) on real msgType 18 frames of a .swcap:
// for every kind (dup|pos|gap|flag) and every entry of up to N frames, the edited copy must walk as a whole
// and differ from the original only where intended. Build: cl /std:c++17 /O2 /EHsc /Fe:build\test_t18.exe tools\rectest\test_t18.cpp
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include <map>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include "../../src/hook/t18dbg.h"

int main(int argc, char** argv) {
    if (argc < 2) { printf("usage: test_t18 <file.swcap>\n"); return 1; }
    {   // heavy-first layout (as the client reads it): 3 bodies, heavy = 1 -> wire order body1(40 B), body0, body2
        std::vector<uint8_t> b(16 + 4 + 12 + 40 + 28 * 2 + 1, 0);
        auto put32 = [&](int o, uint32_t v) { memcpy(&b[o], &v, 4); };
        auto put16 = [&](int o, uint16_t v) { memcpy(&b[o], &v, 2); };
        put32(0, 1); put32(4, 18); put32(8, 100); put32(12, (uint32_t)b.size() - 16); put32(16, 100);
        int e = 20; b[e] = 1; put32(e + 1, 7); put16(e + 5, 85); b[e + 7] = 0; put16(e + 8, 3); put16(e + 10, 1);
        float q[4] = { 0, 0, 0, 1 };
        int o = e + 12; memcpy(&b[o], q, 16); double hp[3] = { 1000, 50, 2000 }; memcpy(&b[o + 16], hp, 24);    // body 1 (heavy)
        o += 40; memcpy(&b[o], q, 16); float p0[3] = { 10, 11, 12 }; memcpy(&b[o + 16], p0, 12);                // body 0
        o += 28; memcpy(&b[o], q, 16); float p2[3] = { 20, 21, 22 }; memcpy(&b[o + 16], p2, 12);                // body 2
        rec::Entry18 es1[4]; rec::Walk18 w1 = rec::walk18(b.data(), (int)b.size(), es1, 4);
        std::vector<T18Pose> ps; if (w1.full) t18_read_poses(b.data(), es1[0], ps);
        bool hok = w1.full && w1.entries == 1 && ps.size() == 3 && ps[1].pos[0] == 1000 && ps[1].pos[2] == 2000
                   && ps[0].pos[0] == 10 && ps[2].pos[0] == 20;
        printf("heavy-first layout (heavy=1): %s\n", hok ? "ok" : "BAD");
        if (!hok) return 2;
        // dense src: samples learned from another peer's stream must not count as sent to the target;
        // age 0 (target tick == newest sample) builds the sample itself
        T18Dense d1; t18_dense_observe(d1, b.data(), es1[0], 100, false);
        put32(8, 105); put32(16, 105); double hp2[3] = { 1005, 50, 2000 }; memcpy(&b[e + 12 + 16], hp2, 24);
        rec::Walk18 w2 = rec::walk18(b.data(), (int)b.size(), es1, 4);
        t18_dense_observe(d1, b.data(), es1[0], 105, false);
        std::vector<uint8_t> ent0; bool built = w2.full && t18_dense_build(d1, 105, 5, ent0);
        double px = 0; if (built) memcpy(&px, ent0.data() + 12 + 16, 8);
        bool sok = !d1.hasOut && t18_dense_due(d1, 105, 5) && built && px == 1005;
        printf("dense src (own=false, age 0): %s\n", sok ? "ok" : "BAD");
        if (!sok) return 2;
    }
    FILE* f = fopen(argv[1], "rb"); if (!f) { printf("cannot open\n"); return 1; }
    char hdr[7] = {0}; fread(hdr, 1, 6, f);
    if (hdr[0] != 'S' || hdr[5] != 0x02) { printf("not SWCAP v2\n"); return 1; }
    const char* kinds[] = { "dup", "pos", "gap", "flag" };
    uint64_t frames = 0, tried[4] = {0}, ok[4] = {0}, bad[4] = {0};
    std::vector<uint8_t> buf;
    // dense replay: every (peer, vehicle) independently, as if armed for the whole capture with X = 5
    std::map<std::pair<uint64_t, uint32_t>, T18Dense> dense;
    uint64_t dAppend = 0, dOk = 0, dBad = 0, dSkip = 0, dNative = 0, dPaced = 0;
    std::map<std::pair<uint64_t, uint32_t>, uint32_t> prevOut;
    std::map<std::pair<uint64_t, uint32_t>, T18Dense> dense8;      // dense8 replay: learned from ch2, added on type-8 frames
    uint64_t d8Ok = 0, d8Bad = 0;     // spacing check: added entries never closer than 5 ticks
    std::vector<double> err;                                        // |predict(tick) - native| of the heavy body, moving vehicles
    for (;;) {
        uint8_t dir; if (fread(&dir, 1, 1, f) != 1) break;
        uint64_t seq, tickMs, sid; int32_t ch, flags; uint32_t orig, stored;
        fread(&seq, 8, 1, f); fread(&tickMs, 8, 1, f); fread(&sid, 8, 1, f);
        fread(&ch, 4, 1, f); fread(&flags, 4, 1, f); fread(&orig, 4, 1, f); fread(&stored, 4, 1, f);
        buf.resize(stored); if (stored) fread(buf.data(), 1, stored, f);
        if (dir == 0 && ch == 0 && stored == orig && stored >= 28 && *reinterpret_cast<const uint32_t*>(buf.data()) == 0
            && rec::U32(buf.data() + 8, (int)stored - 8, 4) == 8) {          // dense8: ride on the type-8 frame
            uint32_t t8 = rec::U32(buf.data() + 8, (int)stored - 8, 8);
            for (auto& [key, ds] : dense8) {
                if (key.first != sid) continue;
                std::vector<uint8_t> ent, msg;
                if (!t18_dense_due(ds, t8, 5) || !t18_dense_build(ds, t8, 5, ent)) continue;
                ds.lastOut = t8; ds.hasOut = true;
                t18_build_msg(t8, ent, msg);
                uint32_t nc = 0; uint8_t* s8 = t18_append_msg(buf.data(), stored, msg, nc);
                bool good = s8 != nullptr;
                if (good) {
                    std::vector<uint8_t> chk(4 + msg.size()); uint32_t one = 1;
                    memcpy(chk.data(), &one, 4); memcpy(chk.data() + 4, s8 + stored, msg.size());
                    rec::Entry18 e8[2]; rec::Walk18 w8 = rec::walk18(chk.data(), (int)chk.size(), e8, 2);
                    good = nc == stored + msg.size() && rec::U32(s8, (int)nc, 4) == nc - 8 && rec::U32(s8, (int)nc, 8) == 2
                        && memcmp(s8 + 12, buf.data() + 12, stored - 12) == 0 && memcmp(s8, buf.data(), 4) == 0
                        && w8.full && w8.entries == 1 && e8[0].vehicleId == key.second && e8[0].gap == 5
                        && rec::U32(chk.data(), (int)chk.size(), 8) == t8;
                    free(s8);
                }
                if (good) d8Ok++; else d8Bad++;
            }
            continue;
        }
        if (dir != 0 || ch != 2 || stored != orig || stored < 28) continue;
        if (*reinterpret_cast<const uint32_t*>(buf.data()) != 0 || rec::U32(buf.data() + 8, (int)stored - 8, 4) != 18) continue;
        rec::Entry18 es[64]; rec::Walk18 w = rec::walk18(buf.data() + 8, (int)stored - 8, es, 64);
        if (!w.full) continue;
        frames++;
        uint32_t ftick = rec::U32(buf.data() + 8, (int)stored - 8, 8);
        for (auto& [key, ds] : dense) {
            if (key.first != sid) continue;
            bool present = false;
            for (int i = 0; i < w.entries && i < 64; i++) if (es[i].vehicleId == key.second) present = true;
            if (present) continue;
            std::vector<uint8_t> ent;
            if (!t18_dense_due(ds, ftick, 5)) { dPaced++; continue; }
            if (!t18_dense_build(ds, ftick, 5, ent)) { dSkip++; continue; }
            dAppend++; ds.lastOut = ftick;
            { auto& po = prevOut[key]; if (po && ftick - po < 5) dBad++; po = ftick; }
            uint32_t nc = 0; uint8_t* s = t18_append_entry(buf.data(), stored, ent.data(), (int)ent.size(), nc);
            bool good = s != nullptr;
            if (good) {
                rec::Entry18 e2[64]; rec::Walk18 w2 = rec::walk18(s + 8, (int)nc - 8, e2, 64);
                int last = w2.entries - 1;
                // one more entry, it is ours with X = 5, everything before it byte-identical except bodyLen/blobLen
                good = w2.full && w2.entries == w.entries + 1 && (int)rec::U32(s, (int)nc, 4) == (int)nc - 8
                    && e2[last].vehicleId == key.second && e2[last].gap == 5
                    && memcmp(s, buf.data(), 4) == 0 && memcmp(s + 8, buf.data() + 8, 12) == 0
                    && memcmp(s + 8 + 16, buf.data() + 8 + 16, e2[last].off - 16) == 0;
                if (good) for (int b = 0; b < e2[last].bodyCount; b++) {     // finite poses, unit quaternions
                    int o = rec::t18_body_off(e2[last], b); float q[4]; memcpy(q, s + 8 + o, 16);
                    double n = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
                    double p[3]; if (b == e2[last].heavy) memcpy(p, s + 8 + o + 16, 24); else { float f[3]; memcpy(f, s + 8 + o + 16, 12); for (int c = 0; c < 3; c++) p[c] = f[c]; }
                    if (!(fabs(n - 1) < 1e-3) || !std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) good = false;
                }
                free(s);
            }
            if (good) dOk++; else dBad++;
        }
        for (int i = 0; i < w.entries && i < 64; i++) {
            T18Dense& ds = dense[{ sid, es[i].vehicleId }];
            std::vector<uint8_t> ent;
            if (t18_dense_build(ds, ftick, 5, ent)) {              // prediction for this tick vs the native sample
                const T18Pose &a = ds.s[0].bodies[ds.heavy], &b = ds.s[1].bodies[ds.heavy];
                double mv = 0; for (int c = 0; c < 3; c++) mv += (b.pos[c] - a.pos[c]) * (b.pos[c] - a.pos[c]);
                if (sqrt(mv) > 0.5) {
                    rec::Entry18 ep{ 0, 0, 0, ds.bodyCount, ds.heavy, 0, (int)ent.size() };
                    int o = rec::t18_body_off(ep, ds.heavy), on = rec::t18_body_off(es[i], es[i].heavy);
                    double pp[3], pn[3]; memcpy(pp, ent.data() + o + 16, 24); memcpy(pn, buf.data() + 8 + on + 16, 24);
                    double e2 = 0; for (int c = 0; c < 3; c++) e2 += (pp[c] - pn[c]) * (pp[c] - pn[c]);
                    err.push_back(sqrt(e2));
                    if (sqrt(e2) > 30 && getenv("T18_OUTLIERS"))
                        printf("  outlier: peer %llu veh %u tick %u err %.1f m | samples %u,%u (X %u,%u) moved %.1f m, speed %.2f m/tick\n",
                               (unsigned long long)sid, es[i].vehicleId, ftick, sqrt(e2), ds.s[0].tick, ds.s[1].tick, ds.s[0].gap, ds.s[1].gap,
                               sqrt(mv), sqrt(mv) / (ds.s[1].tick - ds.s[0].tick));
                }
            }
            t18_dense_observe(ds, buf.data() + 8, es[i], ftick);
            t18_dense_observe(dense8[{ sid, es[i].vehicleId }], buf.data() + 8, es[i], ftick);
            prevOut[{ sid, es[i].vehicleId }] = ftick;
            dNative++;
        }
        for (int i = 0; i < w.entries && i < 64; i++) {
            for (int k = 0; k < 4; k++) {
                T18Dbg d; d.vid = es[i].vehicleId; d.kind = kinds[k];
                d.value = k == 0 ? 0 : k == 1 ? 10.0 : k == 2 ? 600 : (es[i].flag ? 0 : 1);
                uint32_t nc = 0; uint8_t* s = apply_t18(d, es[i], buf.data(), stored, nc);
                tried[k]++;
                bool good = s != nullptr;
                if (good) {
                    const uint8_t* body = s + 8; int nb = (int)nc - 8;
                    rec::Entry18 e2[64]; rec::Walk18 w2 = rec::walk18(body, nb, e2, 64);
                    good = w2.full && (int)rec::U32(s, (int)nc, 4) == nb;                       // frame bodyLen consistent
                    if (good && k == 0) good = w2.entries == w.entries + 1 && memcmp(body + e2[w2.entries - 1].off, buf.data() + 8 + es[i].off, es[i].len) == 0;
                    if (good && k == 2) good = e2[i].gap == 600;
                    if (good && k == 3) good = e2[i].flag == d.value;
                    if (good && k == 1) {   // heavy body y moved by exactly +10, rotation untouched
                        int o = rec::t18_body_off(e2[i], e2[i].heavy), o0 = rec::t18_body_off(es[i], es[i].heavy);
                        double y2, y0; memcpy(&y2, body + o + 24, 8); memcpy(&y0, buf.data() + 8 + o0 + 24, 8);
                        good = y2 - y0 > 9.999 && y2 - y0 < 10.001 && memcmp(body + o, buf.data() + 8 + o0, 16) == 0;
                    }
                    free(s);
                }
                if (good) ok[k]++; else bad[k]++;
            }
        }
    }
    fclose(f);
    printf("type18 frames %llu\n", (unsigned long long)frames);
    std::sort(err.begin(), err.end());
    auto q = [&](double f) { return err.empty() ? 0.0 : err[(size_t)(f * (err.size() - 1))]; };
    printf("  dense appended %llu ok %llu bad %llu (paced: %llu; no velocity yet / stale: %llu; native entries %llu)\n",
           (unsigned long long)dAppend, (unsigned long long)dOk, (unsigned long long)dBad, (unsigned long long)dPaced, (unsigned long long)dSkip, (unsigned long long)dNative);
    printf("  dense8 (on type-8 frames) appended ok %llu bad %llu\n", (unsigned long long)d8Ok, (unsigned long long)d8Bad);
    printf("  dense prediction error at the next native sample, moving vehicles (n=%zu): median %.2f m, p90 %.2f m, max %.2f m\n",
           err.size(), q(0.5), q(0.9), q(1.0));
    for (int k = 0; k < 4; k++) printf("  %-4s tried %llu ok %llu bad %llu\n", kinds[k], (unsigned long long)tried[k], (unsigned long long)ok[k], (unsigned long long)bad[k]);
    return (bad[0] | bad[1] | bad[2] | bad[3] | dBad | d8Bad) ? 2 : 0;
}
