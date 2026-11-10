namespace CollectionKit.Explorer

open System
open System.Buffers.Binary
open System.Net
open System.Net.Sockets
open System.Text
open System.Threading

/// Minimal OSC 1.0 decoding for the sensor-service / TouchDesigner contract (contract.md v0.2):
/// messages and (nested) bundles, the standard argument types. No dependency — the whole
/// protocol is "address, type tags, big-endian arguments, everything padded to 4 bytes".
type OscArg =
    | OscInt of int
    | OscFloat of float32
    | OscString of string
    | OscBlob of byte[]
    | OscBool of bool
    | OscNil

type OscMessage = { Address: string; Args: OscArg list }

module Osc =
    let private pad4 n = (n + 3) &&& ~~~3

    let private readString (buf: byte[]) (pos: int) =
        let mutable stop = pos
        while stop < buf.Length && buf[stop] <> 0uy do
            stop <- stop + 1
        Encoding.UTF8.GetString(buf, pos, stop - pos), pad4 (stop + 1)

    let private readInt32 (buf: byte[]) pos = BinaryPrimitives.ReadInt32BigEndian(ReadOnlySpan(buf, pos, 4))

    let rec private decodeAt (buf: byte[]) (start: int) (length: int) (acc: ResizeArray<OscMessage>) =
        let stop = start + length
        if length >= 16 && buf[start] = '#'B then
            // "#bundle\0" + 8-byte timetag, then size-prefixed elements (messages or bundles)
            let mutable pos = start + 16
            while pos + 4 <= stop do
                let size = readInt32 buf pos
                pos <- pos + 4
                if size > 0 && pos + size <= stop then decodeAt buf pos size acc
                pos <- pos + max size 0
        elif length > 0 && buf[start] = '/'B then
            let address, afterAddress = readString buf start
            let tags, afterTags =
                if afterAddress < stop && buf[afterAddress] = ','B then readString buf afterAddress
                else "", afterAddress
            let args = ResizeArray<OscArg>()
            let mutable pos = afterTags
            let mutable ok = true
            for tag in tags.TrimStart ',' do
                if ok then
                    match tag with
                    | 'i' | 'c' | 'r' | 'm' when pos + 4 <= stop ->
                        args.Add(OscInt(readInt32 buf pos)); pos <- pos + 4
                    | 'f' when pos + 4 <= stop ->
                        args.Add(OscFloat(BinaryPrimitives.ReadSingleBigEndian(ReadOnlySpan(buf, pos, 4)))); pos <- pos + 4
                    | 'd' when pos + 8 <= stop ->
                        args.Add(OscFloat(float32 (BinaryPrimitives.ReadDoubleBigEndian(ReadOnlySpan(buf, pos, 8))))); pos <- pos + 8
                    | 'h' when pos + 8 <= stop ->
                        args.Add(OscInt(int (BinaryPrimitives.ReadInt64BigEndian(ReadOnlySpan(buf, pos, 8))))); pos <- pos + 8
                    | 't' when pos + 8 <= stop -> pos <- pos + 8 // timetag: skipped
                    | 's' | 'S' ->
                        let s, next = readString buf pos
                        args.Add(OscString s); pos <- next
                    | 'b' when pos + 4 <= stop ->
                        let size = readInt32 buf pos
                        let size = max 0 (min size (stop - pos - 4))
                        args.Add(OscBlob(Array.sub buf (pos + 4) size)); pos <- pos + 4 + pad4 size
                    | 'T' -> args.Add(OscBool true)
                    | 'F' -> args.Add(OscBool false)
                    | 'N' | 'I' -> args.Add OscNil
                    | _ -> ok <- false // unknown tag: we cannot know its size, keep what we have
            acc.Add { Address = address; Args = List.ofSeq args }

    /// Every message in one datagram, in order (a bare message yields one).
    let decode (datagram: byte[]) : OscMessage list =
        let acc = ResizeArray<OscMessage>()
        (try decodeAt datagram 0 datagram.Length acc with _ -> ())
        List.ofSeq acc

    /// Lenient numeric reads: the contract says "float" but Python sends ints for 0/1 flags.
    let toFloat (arg: OscArg) =
        match arg with
        | OscFloat f -> f
        | OscInt i -> float32 i
        | OscBool b -> if b then 1f else 0f
        | _ -> 0f

    let toInt (arg: OscArg) =
        match arg with
        | OscInt i -> i
        | OscFloat f -> int (Math.Round(float f))
        | OscBool b -> if b then 1 else 0
        | _ -> 0

    let toString (arg: OscArg) =
        match arg with
        | OscString s -> s
        | OscInt i -> string i
        | OscFloat f -> string f
        | OscBool b -> (if b then "1" else "0")
        | _ -> ""

    /// Argument i as float/int/string; 0 or "" when absent.
    let floatAt i (m: OscMessage) = m.Args |> List.tryItem i |> Option.map toFloat |> Option.defaultValue 0f
    let intAt i (m: OscMessage) = m.Args |> List.tryItem i |> Option.map toInt |> Option.defaultValue 0
    let stringAt i (m: OscMessage) = m.Args |> List.tryItem i |> Option.map toString |> Option.defaultValue ""

    let format (m: OscMessage) =
        let arg a =
            match a with
            | OscInt i -> string i
            | OscFloat f -> f.ToString("0.###", Globalization.CultureInfo.InvariantCulture)
            | OscString s -> "\"" + s + "\""
            | OscBlob b -> $"<{b.Length} bytes>"
            | OscBool b -> (if b then "true" else "false")
            | OscNil -> "nil"
        m.Address + " " + String.Join(" ", m.Args |> List.map arg)

/// Receives OSC datagrams on a background thread and hands each message to `onMessage`
/// ON THAT THREAD — hosts marshal to their UI thread themselves. Binds all interfaces so the
/// sensor-service may run on another machine than the wall.
type OscListener(port: int, onMessage: OscMessage -> unit) =
    let udp = new UdpClient(IPEndPoint(IPAddress.Any, port))
    let cts = new CancellationTokenSource()
    let mutable received = 0L

    do
        // WinSock quirk: an ICMP "port unreachable" from any peer we sent to would otherwise
        // surface as an exception on the next Receive (SIO_UDP_CONNRESET off)
        try udp.Client.IOControl(-1744830452, [| 0uy; 0uy; 0uy; 0uy |], null) |> ignore with _ -> ()
        let worker =
            Thread((fun () ->
                let mutable peer = IPEndPoint(IPAddress.Any, 0)
                while not cts.IsCancellationRequested do
                    try
                        let datagram = udp.Receive(&peer)
                        for m in Osc.decode datagram do
                            Interlocked.Increment(&received) |> ignore
                            onMessage m
                    with
                    | :? ObjectDisposedException -> ()
                    | :? SocketException -> ()
                    | _ -> ()),
                   IsBackground = true, Name = $"osc-listener:{port}")
        worker.Start()

    member _.Port = port
    member _.Received = Interlocked.Read(&received)

    interface IDisposable with
        member _.Dispose() =
            cts.Cancel()
            udp.Close()
