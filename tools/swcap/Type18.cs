using System.Buffers.Binary;

namespace SwCap;

// msgType 18 `transform_stream` (game >= v1.15.28), see protocol/transform-stream.md.
// Standalone frame on Send channel 2. Message body (after the 8-byte transport header):
//   +0 u32 1 | +4 u32 18 | +8 u32 tick | +12 u32 blobLen | +16 blob[blobLen]
// blob = u32 tick, then entries, then u8 0:
//   u8 1 | u32 vehicleId | u16 gap(X) | u8 flag | u16 bodyCount | u16 heavyIdx |
//   bodies: heavy FIRST = f32[4] rot + f64[3] pos (40 B), then the others in index order (heavy skipped),
//           f32[4] rot + f32[3] pos (28 B) each (as the v1.15.32 client reads it)
// The C++ mirror is rec::walk18 in src/hook/rec.h — keep both in lockstep.
public readonly record struct T18Entry(uint VehicleId, ushort Gap, byte Flag, int BodyCount, int Heavy, int Offset, int Length);

public static class Type18
{
    public const int BodyHeaderLen = 16;      // 1, 18, tick, blobLen
    public const int EntryHeaderLen = 12;     // 1 + u32 + u16 + u8 + u16 + u16

    public static int EntryLen(int bodyCount) => EntryHeaderLen + 40 + 28 * (bodyCount - 1);

    // Walks a complete msgType 18 body. full = layout parsed with no leftover bytes.
    public static (List<T18Entry> Entries, bool Full, int Consumed) Walk(ReadOnlySpan<byte> body)
    {
        var list = new List<T18Entry>();
        if (body.Length < BodyHeaderLen + 5) return (list, false, 0);
        if (BinaryPrimitives.ReadUInt32LittleEndian(body) != 1 || BinaryPrimitives.ReadUInt32LittleEndian(body[4..]) != 18)
            return (list, false, 0);
        uint tick = BinaryPrimitives.ReadUInt32LittleEndian(body[8..]);
        uint blobLen = BinaryPrimitives.ReadUInt32LittleEndian(body[12..]);
        if (BodyHeaderLen + (long)blobLen != body.Length) return (list, false, 0);
        if (BinaryPrimitives.ReadUInt32LittleEndian(body[BodyHeaderLen..]) != tick) return (list, false, 0);
        int o = BodyHeaderLen + 4;
        while (o < body.Length)
        {
            if (body[o] == 0) return (list, o + 1 == body.Length, o);
            if (body[o] != 1 || o + EntryHeaderLen > body.Length) return (list, false, o);
            uint vid = BinaryPrimitives.ReadUInt32LittleEndian(body[(o + 1)..]);
            ushort gap = BinaryPrimitives.ReadUInt16LittleEndian(body[(o + 5)..]);
            byte flag = body[o + 7];
            int bc = BinaryPrimitives.ReadUInt16LittleEndian(body[(o + 8)..]);
            int heavy = BinaryPrimitives.ReadUInt16LittleEndian(body[(o + 10)..]);
            if (bc < 1 || heavy >= bc) return (list, false, o);
            int len = EntryLen(bc);
            if (o + len > body.Length) return (list, false, o);
            list.Add(new T18Entry(vid, gap, flag, bc, heavy, o, len));
            o += len;
        }
        return (list, false, o);   // no terminator
    }

    // Offset of body `index`: the heavy body is always first in the entry (as the client reads it).
    public static int BodyOffset(T18Entry e, int index)
    {
        int o = e.Offset + EntryHeaderLen;          // heavy body first, then the others (heavy index skipped)
        if (index == e.Heavy) return o;
        o += 40 + 28 * (index - (index > e.Heavy ? 1 : 0));
        return o;
    }

    public static void Report(string path, string[] a)
    {
        string? peerS = null;
        for (int i = 0; i < a.Length - 1; i++) if (a[i] == "--peer") peerS = a[i + 1];
        ulong? peer = peerS is null ? null : ulong.Parse(peerS);
        var msgs = Message.Reassemble(Container.Read(path).ToList())
            .Where(m => m.Complete && m.Dir == Dir.Send && m.Channel == 2 && m.MsgType == 18
                        && (peer is null || m.SteamId == peer)).ToList();
        int full = 0, entries = 0, bodies = 0, shown = 0;
        var gaps = new SortedDictionary<int, int>();
        foreach (var m in msgs)
        {
            var (es, ok, consumed) = Walk(m.Body);
            if (ok) full++;
            else if (shown++ < 5) Console.WriteLine($"  partial: seq {m.StartSeq} len {m.Body.Length} consumed {consumed} entries {es.Count}");
            entries += es.Count;
            foreach (var e in es) { bodies += e.BodyCount; gaps[e.Gap] = gaps.GetValueOrDefault(e.Gap) + 1; }
        }
        Console.WriteLine($"msgType 18 (Send ch2): {msgs.Count} messages, fully walked {full} ({(msgs.Count == 0 ? 0 : 100.0 * full / msgs.Count):F2}%)");
        Console.WriteLine($"  entries {entries}, bodies {bodies}");
        Console.WriteLine("  gap (X) top: " + string.Join(", ", gaps.OrderByDescending(kv => kv.Value).Take(8).Select(kv => $"{kv.Key}x{kv.Value}")));
    }
}
