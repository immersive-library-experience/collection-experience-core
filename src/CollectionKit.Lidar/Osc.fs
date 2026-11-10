namespace CollectionKit.Lidar

open System
open System.Buffers.Binary
open System.Collections.Generic
open System.Net.Sockets
open System.Text
open System.Threading

/// OSC 1.0 encoding, just what the contract needs: address, type tags, big-endian int / float /
/// string arguments and blobs, everything padded to four bytes. The decoder lives in the Explorer.
module Osc =
    type Arg =
        | Int of int
        | Float of float32
        | Str of string
        | Blob of byte[]

    let private pad4 n = (n + 3) &&& ~~~3

    let private writeString (buffer: ResizeArray<byte>) (s: string) =
        let bytes = Encoding.UTF8.GetBytes s
        buffer.AddRange bytes
        // at least one terminating zero, then up to the next multiple of four
        for _ in 1 .. pad4 (bytes.Length + 1) - bytes.Length do
            buffer.Add 0uy

    let encode (address: string) (args: Arg list) : byte[] =
        let buffer = ResizeArray<byte>(64)
        writeString buffer address

        let tags =
            "," + String(args |> List.map (function Int _ -> 'i' | Float _ -> 'f' | Str _ -> 's' | Blob _ -> 'b') |> Array.ofList)

        writeString buffer tags
        let four = Array.zeroCreate<byte> 4

        for a in args do
            match a with
            | Int i ->
                BinaryPrimitives.WriteInt32BigEndian(Span four, i)
                buffer.AddRange four
            | Float f ->
                BinaryPrimitives.WriteSingleBigEndian(Span four, f)
                buffer.AddRange four
            | Str s -> writeString buffer s
            | Blob b ->
                // size, the bytes, then zeros up to the next multiple of four
                BinaryPrimitives.WriteInt32BigEndian(Span four, b.Length)
                buffer.AddRange four
                buffer.AddRange b

                for _ in 1 .. pad4 b.Length - b.Length do
                    buffer.Add 0uy

        buffer.ToArray()

    /// The scan channel (contract v0.4): the points of one revolution for a consumer that wants the
    /// plane itself (a point cloud, a presence rule), as /scan/points seq part parts count rateHz blob.
    /// The blob holds int16 little-endian x,y pairs in plane mm as the visitor sees it; at most
    /// `scanPointsPerMessage` points per datagram, so every datagram stays well under a LAN's MTU.
    let scanPointsPerMessage = 300

    let scanMessages (seq: int64) (rateHz: float) (points: float32[]) : (string * Arg list) list =
        let count = points.Length / 2
        let parts = max 1 ((count + scanPointsPerMessage - 1) / scanPointsPerMessage)
        let clip (v: float32) = int16 (max -32768f (min 32767f (MathF.Round v)))

        [ for part in 0 .. parts - 1 do
              let first = part * scanPointsPerMessage
              let n = max 0 (min scanPointsPerMessage (count - first))
              let blob = Array.zeroCreate<byte> (n * 4)

              for k in 0 .. n - 1 do
                  BinaryPrimitives.WriteInt16LittleEndian(Span(blob, k * 4, 2), clip points[(first + k) * 2])
                  BinaryPrimitives.WriteInt16LittleEndian(Span(blob, k * 4 + 2, 2), clip points[(first + k) * 2 + 1])

              "/scan/points", [ Int(int seq); Int part; Int parts; Int n; Float(float32 rateHz); Blob blob ] ]

/// Fire-and-forget UDP to the consumers of the surfaces (the Explorer's --osc-port). A closed
/// port or an absent Explorer is normal: nothing here may throw into the scan loop.
type OscSender() =
    let udp = new UdpClient()
    let mutable sent = 0L
    let mutable failed = 0L

    do
        // WinSock: an ICMP "port unreachable" would otherwise surface on a later call
        try
            udp.Client.IOControl(-1744830452, [| 0uy; 0uy; 0uy; 0uy |], null) |> ignore
        with _ ->
            ()

    member _.Sent = Interlocked.Read &sent
    member _.Failed = Interlocked.Read &failed

    member _.Send(host: string, port: int, address: string, args: Osc.Arg list) =
        try
            let datagram = Osc.encode address args
            udp.Send(datagram, datagram.Length, host, port) |> ignore
            Interlocked.Increment &sent |> ignore // the scan thread and the stream thread both send
        with _ ->
            Interlocked.Increment &failed |> ignore

    /// Contract v0.3: /pointer/{down,move,up} id u v — a contact on the glass, device-independent;
    /// every target of the surface gets it
    member this.Pointer(targets: (string * int) list, e: PointerEvent) =
        let address =
            match e.Phase with
            | Down -> "/pointer/down"
            | Move -> "/pointer/move"
            | Up -> "/pointer/up"

        for host, port in targets do
            this.Send(host, port, address, [ Osc.Int e.Id; Osc.Float(float32 e.U); Osc.Float(float32 e.V) ])

    /// Contract v0.4: the points of one revolution, in as many datagrams as they need
    member this.Scan(host: string, port: int, seq: int64, rateHz: float, points: float32[]) =
        for address, args in Osc.scanMessages seq rateHz points do
            this.Send(host, port, address, args)

    interface IDisposable with
        member _.Dispose() = udp.Dispose()
