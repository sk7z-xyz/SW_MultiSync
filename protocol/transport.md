# Transport framing, channels, fragmentation

Part of the [protocol index](../protocol.md). What one `SendMessageToUser` call carries, before the
record level. Decoded live 2026-09-12 on v1.15.23 and verified across the captured sessions.

## Frame header (24 bytes, then records)

```
+0  u32  laneOrFlag   0 for a self-contained single-frame message (all gameplay type=8).
                      For BULK transfers it takes values 0..3 — a lane/stream id, NOT a
                      simple head/continuation flag (see "Bulk" below). Do not assume 0/1.
+4  u32  bodyLen      = cubData - 8 for single-frame messages (holds for every gameplay pkt)
+8  u32  =1           protocol constant
+12 u32  msgType      1=join request (client), 6=version/password prompt, 7=join accepted, 8=game-update, 9=tile transfer, 16=file-transfer, ...
+16 u32  tick         monotonic frame/sequence counter (world tick)
+20 u32  subType      always 0x10 for msgType 8
+24 u32  recordCount  number of records that follow
+28..    records[]
```

The first 8 bytes are the transport prefix; everything from `+8` on is the **message body**.
[reference.md](reference.md) describes the `msgType=8` envelope with body-relative offsets
(`+0 const1, +4 msgType, +8 tick, +12 subType, +16 recordCount, +20 records`), i.e. shifted by 8
from the table above.

Most ticks send `recordCount=0` (empty heartbeat, 28 B on the wire).

## Join handshake (`session_20260923_135519_159`, one password-protected join)

```
client → server  ch0 msgType=1  join request: u16 n · name[n] (in-game player name, UTF-8)
                                · u16 n · version ("v1.15.23") · u16 n · password (empty on the first try)
                                · u16 n · hex string (~516 chars, Steam auth ticket)
server → client  ch0 msgType=6  u16 n · version — sent when the password was missing/wrong; the client
                                prompts and resends msgType=1 with the password (10 s later here)
server → client  ch0 msgType=7  accepted (world/session info); client answers msgType=15, then 2 …
```
The name only ever appears in msgType=1 (and later inside the player's own 0x4D character state, which
carries no SteamID), so the DLL keeps it per peer from msgType=1 (`peers[].name`, ipc-protocol.md).
Never log or expose the password field.

## Channels

- **ch0** — state / version / tiles, and the live gameplay stream (`msgType=8`).
- **ch1** — reliable addon/mod file push (`/data/components`, `/mod.png`, `/mod.xml`,
  `/data/definitions`).
- **ch15** — 1-byte control: session open = `0x01`, close = `0x02`.

## Fragmentation — who splits what (confirmed 2026-09-12, `swcap frag`)

**Every gameplay `msgType=8` message is a single frame** (body 20..~16 KB, well under Steam's
message cap), so reassembly for the gameplay stream is a no-op. Across light and heavy-vehicle
captures type=8 stayed single-frame up to 16,792 B with 0 game-level fragments; ch1 mod files went
180,053 B in one frame too. The game hands large messages to Steam in ONE `SendMessageToUser` call
and **Steam does the wire-level fragmentation** up to
`k_cbMaxSteamNetworkingSocketsMessageSizeSend = 524288` (512 KB).

**Design rule for edit/inject:** build the whole logical message and send it with a single
`SendMessageToUser` call; as long as it stays under ~512 KB (normal gameplay always does), Steam
fragments it. Do NOT reimplement the game's lane-multiplex splitting.

## Bulk transfers (not decoded, deliberately)

The only game-level splitting is the map-tile transfer (`msgType=9`, ~2.5 MB > 512 KB), which the
game hand-chunks at **523,272 B/frame** and multiplexes across lanes (`+0` cycles 0,1,2,3). Only the
first frame of a chunk carries a header; continuation bytes look like random `msgType` values, so
**filter frames by size before parsing**.

An earlier guess (flag=0 head + flag=1 continuation) was wrong and silently dropped ~3,000 frames.
The analyzer now refuses to guess: `Message.Reassemble` emits only genuine single-frame messages as
`Complete`; every other frame passes through as `Bulk=true` (raw bytes kept) so nothing is lost.
Bulk decoding is asset download, not gameplay, and not on the path to editing game state.

### Send path and Steam's send buffer (disassembly + captures, 2026-12-13)

Static reading of `stormworks64.exe` (the per-connection flush; `server64.exe` has the same logic):

- Any message larger than `0x7FC00` (523,264 B), on any channel, is split by the game into chunks of
  523,264 B plus an 8-byte header `[u32 chunk index][u32 total length]` = 523,272 B per
  `SendMessageToUser`. Seen: the map tiles on ch0 (~2.0 MB, 4 chunks) and a vehicle spawn's ch1 data
  (1.41 MB, 3 chunks).
- The flush walks channels 0..7 in order. Per message: result 1 = next; 41 (`Ignored`) on ch2 counts as
  sent; **25 (`k_EResultLimitExceeded`) stops the whole flush for that peer**, and the same chunk is
  handed back on the next update with no backoff; any other failure drops the connection. The
  connection is also dropped when nothing arrives for 60 s or the queue passes 256 MB.
- Steam's defaults (read in game): `SendBufferSize` 524,288 B, `SendRateMin` = `SendRateMax`
  262,144 B/s. One chunk nearly fills the buffer, so the next is refused until the previous has
  drained (~2 s each at 256 KB/s). Measured: a tile download took 4,747 refused calls; a vehicle spawn 5,023 refused calls, during which **ch2 (msgType 18 vehicle
  transforms) to that player stalled 7.5 s**, because the flush never reached ch2.
- With 4 MiB and 1 MiB/s (min and max) set through `ISteamNetworkingUtils::SetGlobalConfigValueInt32` (live; it
  applies to existing connections at once), the same tile download and vehicle spawn went out with 0
  refusals and no ch2 stall (same PC, listen server: a thin line, where ch2 now waits behind the queued chunks instead, is not measured). swhook sets these at injection (`steamSendBuffer`, `steamSendRate`,
  `src/hook/steamcfg.h`) and puts Steam's values back on unload. swhook raises only `SendRateMax`:
  with Min = Max the rate is pinned regardless of the player's line, so `SendRateMin` stays at Steam's
  262,144 (the Max-only setting has not been measured separately yet).
