// rec.h — C++ port of the msgType=8 record-length rules (mirror of tools/swcap/Records.cs).
// Used in-process to (a) GATE mutation — we only ever touch a message our walker fully decodes —
// and (b) locate 0x81 vehicle-sync records for edit/inject. Keep in lockstep with Records.cs:
// every length rule here must match, or the offline validator and the live hook disagree.
#pragma once
#include <cstdint>

namespace rec {

inline uint32_t U16(const uint8_t* b, int len, int o) {
    return (o + 2 <= len) ? (uint32_t)(b[o] | (b[o + 1] << 8)) : 0xFFFFu;
}
inline uint32_t U32(const uint8_t* b, int len, int o) {
    return (o + 4 <= len) ? (uint32_t)(b[o] | (b[o+1]<<8) | (b[o+2]<<16) | ((uint32_t)b[o+3]<<24)) : 0xFFFFFFFFu;
}

// Length of the record whose tag u32 is at `off` in body[0..len). Returns -1 if the rule is unknown
// or the computed length would overrun (walk must stop). Mirrors Records.Decode.
// Pre-2026-11-update captures: server tags >= 0x8B were one lower and 0x9D was 67 B. Offline tools set
// this (--legacy) to replay old captures; the live hook never does. Drop once old captures are retired.
inline bool g_legacy = false;

inline int decode_len(const uint8_t* b, int len, int off) {
    uint32_t tag = U32(b, len, off);
    if (g_legacy && tag >= 0x8B && tag <= 0xFF) tag++;   // old numbering -> current
    int L = -1;
    switch (tag) {
        // --- fixed-length (see protocol/*.md for meaning) ---
        case 0x39: L = 36; break;
        case 0x38: L = 8;  break;   // vehicle despawn marker (with 0x2C)
        case 0x1D: L = 34; break;   // object position/physics sync (object 0x1B)
        case 0xB6: L = 136; break;  // vehicle teleport / setVehiclePos (4x4 matrix)
        case 0x5E: L = 29; break;   // player teleport: map fast-travel
        case 0x3F: L = 26; break;   // tree felled marker
        case 0xAE: L = 20; break;   // tree fall physics
        case 0x46: L = 12; break;   // tile streaming ring (x,z)
        case 0x49: L = 12; break;   // fog-of-war tile revealed (x,z), pairs w/ 0x45
        case 0x45: L = 13; break;   // fog tile state (x,z,u8)
        case 0x4A: L = 12; break;   // tile purchased (x,z), + 0x62
        case 0x97: L = 13; break;   // vehicle create marker (13-B pair)
        case 0x37: {                                                    // vehicle spawn placement: +50 u16 nA + name + u16 nB + strB (54 when both empty)
            int a = (int)U16(b, len, off + 50);
            L = 54 + a + (int)U16(b, len, off + 52 + a); break;
        }
        case 0xA9: L = 22; break;   // player look broadcast (peer_id, yaw, pitch)
        case 0x05: L = 34; break;
        case 0xA7: L = 22; break;   // seat key state (peer_id, keyMask)
        case 0x1A: L = 40; break;   // component interact broadcast
        case 0xA8: L = 11; break;   // seat axis (peer_id, idx, value)
        case 0x07: L = 71; break;   // seat-entry snapshot (peer_id, yaw, pitch)
        case 0x1B: L = 34; break;
        case 0x09: L = 4;  break;
        case 0x14: L = 30; break;   // seat enter
        case 0x15: L = 10; break;   // seat exit
        case 0x20: L = 52; break;
        case 0x55: L = 31; break;
        case 0x62: L = 12; break;   // load/purchase companion (u32 20000, u32 5)
        case 0x67: L = 25; break;   // character vitals (hp)
        case 0x68: L = 52; break;   // fish spawn (fish_type, f64 xyz, heading, scale) — protocol/sync.md "wildlife fish"
        case 0x69: L = 8;  break;   // fish remove (uid)
        case 0x6A: L = 38; break;   // fish state (uid, f32[3], target_heading, u16 0, jump_timer, out_of_water_timer)
        case 0x84: L = 52; break;   // fish pose (uid, tick, f64 xyz, f32 quat)
        case 0x88: L = 37; break;   // game settings bool[33]
        case 0x0A: L = 5;  break;   // join sequence: tag + u8 0, between the 0x06 character dump and the 0x88 settings
        case 0x95: L = 8;  break;
        case 0x4F: L = 8;  break;
        case 0x0B: L = 38; break;
        case 0x0C: L = 14; break;
        case 0x0D: L = 14; break;   // NPC follow toggle
        case 0x0E: L = 14; break;   // NPC pick-up
        case 0x17: L = 25; break;   // NPC put-down
        case 0x63: L = 30; break;   // respawn position
        case 0x26: L = 35; break;   // inventory slot state
        case 0x65: L = 13; break;   // heal applied
        case 0x2A: L = 14; break;   // character hp set (was mis-read as a 24+len "tooltip" = 0x2A + 0x95)
        case 0x27: L = 12; break;
        case 0x35: L = 34; break;   // body damage
        case 0x61: L = 116; break;  // character appearance
        case 0x19: L = 54; break;
        case 0x2C: L = 8;  break;   // vehicle remove
        case 0x3B: L = 8;  break;   // map-object family (u32 id)
        case 0x4C: L = 8;  break;
        case 0x90: L = 8;  break;
        case 0x3D: L = 8;  break;
        case 0x30: L = 36; break;
        case 0x34: L = 49; break;
        case 0x5A: L = 20; break;   // weather f32[3] + wind dir
        case 0x57: L = 8;  break;   // time of day
        case 0x89: L = 8;  break;   // wind direction
        case 0x8B: L = 16; break;   // NEW in the 2026-11 update: slowly rotating vec3 (|xy|~0.07), all peers ~every 100 ticks
        case 0x8C: L = 8;  break;   // day length?
        case 0x59: L = 5;  break;   // settings bools
        case 0x5D: L = 5;  break;
        case 0x8A: L = 5;  break;
        case 0x93: L = 44; break;   // combat: pos + f32[4]
        case 0x76: L = 32; break;   // combat: pos + f32
        case 0x31: L = 20; break;   // voxel event (veh, x, y, z)
        case 0x9E: L = g_legacy ? 67 : 87; break;   // 67 -> 87 in the 2026-11 update (+vehId, u32, u32, f32, f32)
        case 0xAA: L = 32; break;
        case 0x74: L = 40; break;
        case 0x75: L = 36; break;
        case 0x92: L = 28; break;   // per-peer lobby records
        case 0x5F: L = 10; break;
        case 0x16: L = 11; break;
        case 0xB9: L = 52; break;   // vehicle component/body state runs: 2x(veh,idx,i32[3]) + u32 + u32
        case 0xBA: L = 48; break;   //   2 entries + u32
        case 0xBB: L = 45; break;   //   2 entries + u8
        case 0xC0: L = 88; break;   //   4 entries + u32 RGBA (paint?), pairs with 0xC1
        case 0xC1: L = 100; break;  //   4x(veh,idx,i32[3],f32)
        case 0x04: L = 16; break;   // walkfail_20260919_125459 x13, always last record
        // --- subtype / payload-length driven ---
        case 0x28: L = (U32(b, len, off + 8) == 1) ? 12 : 46; break;
        case 0x50: L = 12 + (int)U32(b, len, off + 8); break;          // NPC/object state
        case 0x2D: case 0x2F: case 0x2E: case 0x4D:
            L = 12 + (int)U32(b, len, off + 8); break;
        case 0x47: L = 16 + (int)U32(b, len, off + 12); break;
        case 0x64: L = 20 + (int)U32(b, len, off + 16); break;         // character death (payload of component-value entries)
        // --- string-length driven ---
        case 0x01: {                                                    // chat / system message
            int a2 = (int)U16(b, len, off + 4);
            int b2 = (int)U16(b, len, off + 6 + a2);
            L = 8 + a2 + b2; break;
        }
        case 0x29: L = 23 + (int)U16(b, len, off + 12); break;         // item action mirror
        case 0x2B: {                                                    // spawn placement-2: two strings
            int nA = (int)U16(b, len, off + 44);
            int nB = (int)U16(b, len, off + 46 + nA);
            L = 90 + nA + nB; break;
        }
        case 0x96: L = 10 + (int)U16(b, len, off + 8); break;          // map-object create marker (id + label)
        case 0x7B: {                                                    // addon notification (title, subtitle, type)
            int n1 = (int)U16(b, len, off + 4);
            int n2 = (int)U16(b, len, off + 6 + n1);
            L = 12 + n1 + n2; break;
        }
        case 0x03: L = 11 + (int)U16(b, len, off + 6); break;          // player joined (peer_id, name)
        case 0x8E: {                                                    // peer-addressed message
            int n1 = (int)U16(b, len, off + 12);
            int n2 = (int)U16(b, len, off + 14 + n1);
            L = 16 + n1 + n2; break;
        }
        case 0x3A: { // map object (addon addMapObject): 64-B header + u32 + u16 label + u16 hover + 12
            int p = off + 68;
            if (p + 2 <= len) { int l1 = (int)U16(b, len, p); p += 2 + l1;
                if (p + 2 <= len) { int l2 = (int)U16(b, len, p); p += 2 + l2; } }
            p += 12;
            L = p - off; break;
        }
        case 0x8F: {                                                    // popup
            int p = off + 4;
            int nameSize = (int)U16(b, len, p); p += 2 + nameSize;
            p += 2;
            int textSize = (int)U16(b, len, p); p += 2 + textSize;
            p += 16 + 12;
            L = p - off; break;
        }
        case 0x81: {                                                    // vehicle sync (bodies)
            int p = off + 12;
            int bodyCount = (int)U16(b, len, p); p += 2;
            for (int i = 0; i < bodyCount; i++) {
                if (p >= len) return -1;
                int type = b[p]; p += 1;
                if (type == 1) p += 40;
                else if (type == 2) p += 28;
                else if (type != 0) return -1;     // unknown body type
            }
            L = p - off; break;
        }
        // 0x06 = character full state on player join: tag · u16 peer_id · u32 charId · u32 len · payload[len];
        // the payload is the same one a 0x4D spawn of that character carries (session_20260923_182705_304).
        case 0x06: L = 14 + (int)U32(b, len, off + 10); break;
        default: return -1;
    }
    // `off + L` would overflow int for an attacker-chosen length near INT_MAX and slip past the
    // check; `L > len - off` cannot overflow (callers guarantee 0 <= off < len). See rec.h header.
    if (L <= 0 || off >= len || L > len - off) return -1;
    return L;
}

// Walk result. full = every record decoded and consumed the body exactly (records begin at off 20).
struct Walk {
    bool full;
    int  consumed;
    int  recordCount;      // declared count (body+16)
    int  walked;           // records actually decoded
    int  first81;          // body offset of the first 0x81, or -1
};

// Walk a msgType=8 message body (const1 at body[0]; records at body[20]).
inline Walk walk(const uint8_t* body, int len) {
    Walk w{ false, 20, 0, 0, -1 };
    if (len < 20) { w.consumed = 0; return w; }
    int count = (int)U32(body, len, 16);
    w.recordCount = count;
    int off = 20;
    for (int i = 0; i < count; i++) {
        if (off >= len) break;
        uint32_t tag = U32(body, len, off);
        int L = decode_len(body, len, off);
        if (L <= 0) { w.consumed = off; w.walked = i; return w; }
        if (tag == 0x81 && w.first81 < 0) w.first81 = off;
        off += L; w.walked = i + 1;
    }
    w.consumed = off;
    w.full = (off == len && w.walked == count);
    return w;
}

// ---- client→server stream (RECV, ch0, msgType=3) — protocol/client.md ----
// Envelope: u32 1 · u32 3 · u16 1 · u16 recordCount · records at +14. Records are `u8 tag + 3 pad`
// then payload. Lengths from client.md plus session_20260913 byte dumps (0x1B/0x15/0x68 = tag+u32,
// 0x1F = bare, 0x02 = chat text, 0x22 = tag+double[3]+u8, 0x09 = 52). Unknown tags (join burst,
// 0x35, 0x17 variants) stop the walk: the frame is counted partial and dumped like a SEND failure.
inline int decode_client_len(const uint8_t* b, int len, int off) {
    if (off + 4 > len) return -1;
    int L = -1;
    switch (b[off]) {
        case 0x66: L = 20; break;   // camera look
        case 0x2F: L = 60; break;   // player pose: +4 double[3] (const) · +28 double[3] world pos · u32 · u32
        case 0x04: L = 5;  break;
        case 0x34: L = 24; break;   // 1 Hz heartbeat
        case 0x0B: L = 32; break;   // keypad value set
        case 0x51: L = 42; break;   // held-item state
        case 0x50: L = 8;  break;   // hotbar select
        case 0x0C: L = 28; break;   // seat enter request
        case 0x0D: L = 8;  break;   // seat exit request
        case 0x30: L = 12; break;   // seat state
        case 0x64: L = 20; break;   // seat key state
        case 0x65: L = 9;  break;   // seat axis value
        case 0x39: L = 25; break;   // character vitals
        case 0x48: L = 37; break;   // game settings bool[33]
        case 0x31: case 0x4B: case 0x49: L = 8; break;   // time / day-length / wind sliders
        case 0x2A: L = 16; break;   // weather slider
        case 0x32: case 0x2C: case 0x4A: case 0x45: L = 5; break;   // settings bools, menu open/close
        case 0x1C: L = 8;  break;   // vehicle despawn request
        case 0x28: L = 12; break;   // fog cleared on tile
        case 0x19: L = 13; break;   // tile purchase
        case 0x1A: case 0x37: case 0x36: case 0x2E: case 0x1F: L = 4; break;   // bare tags
        case 0x38: L = 13; break;   // heal request
        case 0x01: L = 73; break;   // seat-entry snapshot
        case 0x14: case 0x13: L = 12; break;   // NPC follow / pick up
        case 0x06: L = 25; break;   // NPC put down
        case 0x17: L = 8 + (int)U32(b, len, off + 4); break;   // character appearance: +4 u32 = remaining len (0x6A -> 114 B; 118-B variant assumed 0x6E)
        case 0x05: L = 9;  break;   // tag + u32 vehId + u8
        case 0x21: L = 4;  break;   // bare
        case 0x18: L = 28; break;   // tag + double[3]
        case 0x22: L = 29; break;   // tag + double[3] + u8
        case 0x1B: case 0x29: case 0x15: case 0x68: L = 8; break;   // tag + u32 (vehicle load acks etc.)
        case 0x09: L = 52; break;
        case 0x02: L = 6 + (int)U16(b, len, off + 4); break;          // chat text
        case 0x0A: L = 40 + (int)U16(b, len, off + 38); break;        // component interact (name)
        case 0x52: L = 23 + (int)U16(b, len, off + 12); break;        // item action request
        default: return -1;
    }
    // See decode_len: avoid the `off + L` int overflow that a hostile client length could exploit.
    if (L <= 0 || off >= len || L > len - off) return -1;
    return L;
}

// Walk a msgType=3 client body; first81 is reused for the offset of the first 0x2F (player pose).
inline Walk walk_client(const uint8_t* body, int len) {
    Walk w{ false, 14, 0, 0, -1 };
    if (len < 14) { w.consumed = 0; return w; }
    int count = (int)U16(body, len, 10);
    w.recordCount = count;
    int off = 14;
    for (int i = 0; i < count; i++) {
        if (off >= len) break;
        int L = decode_client_len(body, len, off);
        if (L <= 0) { w.consumed = off; w.walked = i; return w; }
        if (body[off] == 0x2F && w.first81 < 0) w.first81 = off;
        off += L; w.walked = i + 1;
    }
    w.consumed = off;
    w.full = (off == len && w.walked == count);
    return w;
}

// ---- msgType 18 transform_stream (game >= v1.15.28), mirror of tools/swcap/Type18.cs ----
// Standalone frame on Send ch2. Body (after the 8-byte transport header):
//   u32 1 | u32 18 | u32 tick | u32 blobLen | blob = u32 tick, entries..., u8 0
// entry = u8 1 | u32 vehicleId | u16 gap(X) | u8 flag | u16 bodyCount | u16 heavyIdx | bodies
// bodies: the heavy body FIRST (f32[4] rot + f64[3] pos, 40 B), then the others in index order with the heavy
// index skipped (f32[4] rot + f32[3] pos, 28 B each) (as the v1.15.32 client reads it).
struct Entry18 { uint32_t vehicleId; uint16_t gap; uint8_t flag; uint16_t bodyCount; uint16_t heavy; int off; int len; };
struct Walk18 { bool full; int entries; int consumed; };
constexpr int kT18Header = 16, kT18EntryHeader = 12;
inline int t18_entry_len(int bodyCount) { return kT18EntryHeader + 40 + 28 * (bodyCount - 1); }
// Offset of body `index` inside the entry: heavy first, then the others in index order (see above).
inline int t18_body_off(const Entry18& e, int index) {
    int o = e.off + kT18EntryHeader;
    if (index == (int)e.heavy) return o;
    return o + 40 + 28 * (index - (index > (int)e.heavy ? 1 : 0));
}
// Walks a complete msgType 18 body. `out`/`maxOut` optional: receives the entries (up to maxOut).
inline Walk18 walk18(const uint8_t* b, int len, Entry18* out = nullptr, int maxOut = 0) {
    Walk18 w{ false, 0, 0 };
    if (len < kT18Header + 5) return w;
    if (U32(b, len, 0) != 1 || U32(b, len, 4) != 18) return w;
    uint32_t tick = U32(b, len, 8), blobLen = U32(b, len, 12);
    if ((int64_t)kT18Header + (int64_t)blobLen != len) return w;
    if (U32(b, len, kT18Header) != tick) return w;
    int o = kT18Header + 4;
    while (o < len) {
        if (b[o] == 0) { w.consumed = o; w.full = (o + 1 == len); return w; }
        if (b[o] != 1 || o + kT18EntryHeader > len) { w.consumed = o; return w; }
        uint32_t bc = U16(b, len, o + 8), heavy = U16(b, len, o + 10);
        if (bc < 1 || heavy >= bc) { w.consumed = o; return w; }
        int L = t18_entry_len((int)bc);
        if (L > len - o) { w.consumed = o; return w; }
        if (out && w.entries < maxOut)
            out[w.entries] = Entry18{ U32(b, len, o + 1), (uint16_t)U16(b, len, o + 5), b[o + 7], (uint16_t)bc, (uint16_t)heavy, o, L };
        w.entries++; o += L;
    }
    w.consumed = o;   // no terminator
    return w;
}

} // namespace rec
