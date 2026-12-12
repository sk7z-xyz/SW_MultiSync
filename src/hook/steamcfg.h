// steamcfg.h — Steam networking send buffer / send rate, set through ISteamNetworkingUtils (global
// scope, so every connection of this process). No game memory is touched: these are Steam's own
// public config values, read and written with the flat API exported by steam_api64.dll.
//
// Why: the game splits big messages (map tiles, mod files, vehicle definitions) into 523,272 B chunks
// (0x7FC00 + 8 B header). Steam's default send buffer is 524,288 B and its default rate 262,144 B/s,
// so a chunk only fits once the previous one has almost fully drained. Until then SendMessageToUser
// returns k_EResultLimitExceeded (25) and the game hands the same chunk back on every update (a
// thousand-plus times per chunk), and because its flush stops at the first refusal, the later
// channels of that peer (ch2: msgType 18 vehicle transforms) are not sent at all meanwhile (~7.5 s
// for one vehicle spawn in the 2026-12-13 capture). A bigger buffer and rate remove both.
// Details: protocol/transport.md "Bulk transfers".
//
// 0 in the config means "Steam's own value": the values read at injection are put back, so turning a
// key off (or unloading the DLL) undoes what we did. The shipped swhook.ini sets 4 MiB and 1 MiB/s (the built-in default is 0).
#pragma once
#include <windows.h>
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include "steam_min.h"

namespace steamcfg {

// ESteamNetworkingConfigValue / Scope / DataType (steamnetworkingtypes.h)
enum : int { kSendBufferSize = 9, kSendRateMin = 10, kSendRateMax = 11 };
enum : int { kScopeGlobal = 1, kTypeInt32 = 1 };
enum : int { kGetOK = 1, kGetOKInherited = 2 };   // ESteamNetworkingGetConfigValueResult values that mean "read"

typedef int  (*GetConfigValue_t)(void* self, int eValue, int eScope, intptr_t scopeObj,
                                 int* pOutDataType, void* pResult, size_t* cbResult);
typedef bool (*SetGlobalInt32_t)(void* self, int eValue, int32_t val);

struct Values { int32_t buffer = 0, rateMin = 0, rateMax = 0; };

inline std::mutex       g_mu;
inline void*            g_utils = nullptr;     // ISteamNetworkingUtils*
inline GetConfigValue_t g_get   = nullptr;
inline SetGlobalInt32_t g_set   = nullptr;
inline bool             g_ready = false;
inline bool             g_defKnown = false;
inline Values           g_def;                 // Steam's values before our first change
inline bool             g_changed = false;     // Steam's values (read back) differ from g_def
inline bool             g_closed  = false;     // restore() ran (unload): nothing may be set after it
inline char             g_err[96] = "";

inline bool read_one(int id, int32_t& v) {
    int type = 0; int32_t out = 0; size_t cb = sizeof out;
    int r = g_get(g_utils, id, kScopeGlobal, 0, &type, &out, &cb);
    if ((r != kGetOK && r != kGetOKInherited) || type != kTypeInt32) return false;
    v = out; return true;
}
inline bool read_all(Values& v) {
    return read_one(kSendBufferSize, v.buffer) && read_one(kSendRateMin, v.rateMin) && read_one(kSendRateMax, v.rateMax);
}

// Resolve the interface. `find` is the same SteamInternal_FindOrCreate{User,GameServer}Interface the
// hook uses for SteamNetworkingMessages002, so the dedicated server gets its game-server instance.
// Called once Steam is up (after the hook is installed). Returns false with g_err set on failure.
inline bool init(HMODULE api, void* (*find)(HSteamUser, const char*), HSteamUser user) {
    std::lock_guard<std::mutex> lk(g_mu);
    g_get = reinterpret_cast<GetConfigValue_t>(GetProcAddress(api, "SteamAPI_ISteamNetworkingUtils_GetConfigValue"));
    g_set = reinterpret_cast<SetGlobalInt32_t>(GetProcAddress(api, "SteamAPI_ISteamNetworkingUtils_SetGlobalConfigValueInt32"));
    if (!g_get || !g_set) { strcpy_s(g_err, "missing steam_api ISteamNetworkingUtils exports"); return false; }
    void* u = find ? find(user, "SteamNetworkingUtils004") : nullptr;
    if (!u && find) u = find(0, "SteamNetworkingUtils004");
    if (!u) { strcpy_s(g_err, "no SteamNetworkingUtils004"); return false; }
    g_utils = u;
    Values d;
    if (!read_all(d)) { g_utils = nullptr; strcpy_s(g_err, "GetConfigValue failed"); return false; }
    g_def = d; g_defKnown = true; g_ready = true; g_err[0] = 0;
    return true;
}

// Make Steam's global values match the config: >0 = that value, 0 = Steam's own (g_def).
// `rate` raises SendRateMax only. SendRateMin stays Steam's own (262,144 B/s): with Min = Max the rate is
// pinned, so a player on a thinner line would get `rate` regardless; Min < Max leaves Steam's bandwidth
// estimate free between the two.
// Returns a short description of what changed ("" = nothing to do; "not ready" / "... FAILED" on errors).
inline std::string apply_locked(int buffer, int rate) {
    if (!g_ready) return "not ready";
    if (buffer <= 0 && rate <= 0 && !g_changed) return "";   // never touched: leave whatever is set now
    Values want = g_def;
    if (buffer > 0) want.buffer = buffer;
    if (rate > 0) { want.rateMax = rate; if (want.rateMin > rate) want.rateMin = rate; }
    Values cur;
    if (!read_all(cur)) return "read failed";
    std::string what;
    auto put = [&](int id, const char* name, int32_t was, int32_t v) {
        if (was == v) return;
        bool ok = g_set(g_utils, id, v);
        char b[96]; snprintf(b, sizeof b, "%s%s %d->%d%s", what.empty() ? "" : ", ", name, was, v, ok ? "" : " FAILED");
        what += b;
    };
    // Raise the max before the min and lower the min before the max, so Min <= Max holds at each step.
    if (want.rateMax >= cur.rateMax) { put(kSendRateMax, "SendRateMax", cur.rateMax, want.rateMax); put(kSendRateMin, "SendRateMin", cur.rateMin, want.rateMin); }
    else                             { put(kSendRateMin, "SendRateMin", cur.rateMin, want.rateMin); put(kSendRateMax, "SendRateMax", cur.rateMax, want.rateMax); }
    put(kSendBufferSize, "SendBufferSize", cur.buffer, want.buffer);
    // what Steam really holds now decides whether a later restore has work to do (a refused set stays "changed")
    Values now;
    if (read_all(now)) g_changed = now.buffer != g_def.buffer || now.rateMin != g_def.rateMin || now.rateMax != g_def.rateMax;
    else { g_changed = true; what += what.empty() ? "read-back failed" : ", read-back failed"; }
    return what;
}
inline std::string apply(int buffer, int rate) {
    std::lock_guard<std::mutex> lk(g_mu);
    if (g_closed) return "";
    return apply_locked(buffer, rate);
}

// Put Steam's values back (DLL unload) and refuse every later apply. Safe when nothing was changed.
inline std::string restore() {
    std::lock_guard<std::mutex> lk(g_mu);
    g_closed = true;
    if (!g_ready) return "";
    return apply_locked(0, 0);
}

inline bool current(Values& v) {
    std::lock_guard<std::mutex> lk(g_mu);
    return g_ready && read_all(v);
}

}  // namespace steamcfg
