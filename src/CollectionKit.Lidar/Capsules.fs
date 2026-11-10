namespace CollectionKit.Lidar

open System
open System.Buffers.Binary

/// One measurement: angle in the sensor's own frame (0..360, as the lidar reports it), distance
/// in millimetres (0 = no return), quality (UltraDense only; DenseBoost reports a constant).
[<Struct>]
type Node =
    { AngleDeg: float32
      DistMm: float32
      Quality: byte }

/// One revolution, angles ascending
type Scan =
    { Seq: int64
      Nodes: Node[]
      /// revolutions per second, from the sample rate and the number of samples in this turn
      RateHz: float }

type CapsuleKind =
    /// answer type 0x85, "DenseBoost" on the S3: 40 distances, 84 bytes
    | Dense
    /// answer type 0x86, "UltraDense" on the S3: 64 scale-coded distances with quality, 170 bytes
    | UltraDense

module Capsule =
    let size kind =
        match kind with
        | Dense -> 84
        | UltraDense -> 170

    let points kind =
        match kind with
        | Dense -> 40
        | UltraDense -> 64

    let ofAnswerType (answerType: byte) =
        match answerType with
        | Protocol.AnsDenseCapsule -> Some Dense
        | Protocol.AnsUltraDenseCapsule -> Some UltraDense
        | _ -> None

/// Byte stream → validated capsules. Same state machine as the SDK's unpacker: the high nibbles
/// of the first two bytes are 0xA and 0x5, their low nibbles carry an xor checksum over the rest.
/// Resynchronises by itself after lost or corrupt bytes; the counters tell how often.
type CapsuleFramer(kind: CapsuleKind) =
    let size = Capsule.size kind
    let buffer = Array.zeroCreate<byte> size
    let mutable pos = 0
    let mutable capsules = 0L
    let mutable checksumErrors = 0L
    let mutable skipped = 0L

    member _.Capsules = capsules
    member _.ChecksumErrors = checksumErrors
    /// bytes dropped while hunting for the sync nibbles
    member _.SkippedBytes = skipped

    member _.Reset() = pos <- 0

    /// `onCapsule` gets the framer's own buffer: read it before returning, do not keep it
    member _.Feed(data: byte[], offset: int, count: int, onCapsule: byte[] -> unit) =
        for i in offset .. offset + count - 1 do
            let b = data[i]

            if pos = 0 && (b >>> 4) <> 0xAuy then
                skipped <- skipped + 1L
            elif pos = 1 && (b >>> 4) <> 0x5uy then
                pos <- 0
                skipped <- skipped + 2L
            else
                buffer[pos] <- b
                pos <- pos + 1

                if pos = size then
                    pos <- 0
                    let mutable checksum = 0uy

                    for k in 2 .. size - 1 do
                        checksum <- checksum ^^^ buffer[k]

                    let received = (buffer[0] &&& 0xFuy) ||| (buffer[1] <<< 4)

                    if received = checksum then
                        capsules <- capsules + 1L
                        onCapsule buffer
                    else
                        checksumErrors <- checksumErrors + 1L

/// Capsules → nodes. A capsule only carries its start angle: the angles of its samples come from
/// the start angle of the NEXT capsule, so every capsule is decoded one late (SDK:
/// _onScanNodeDenseCapsuleData / _onScanNodeUltraDenseCapsuleData in handler_capsules.cpp).
type CapsuleDecoder(kind: CapsuleKind) =
    let n = Capsule.points kind
    let previous = Array.zeroCreate<uint32> n
    let mutable previousStartQ6 = 0
    let mutable havePrevious = false
    let mutable lastDistQ2 = 0
    let mutable discarded = 0L

    // UltraDense distance scales (mm): (2^10-1)*2, (2^11-1)*3 + 2046, (2^12-1)*4 + 8187
    let scale1, scale2, scale3 = 2046, 8187, 24567

    /// capsules dropped because the angle jump to the next one was implausible (> 36°)
    member _.Discarded = discarded

    member _.Reset() =
        havePrevious <- false
        lastDistQ2 <- 0

    member _.Decode(capsule: byte[], onNode: Node -> unit) =
        let startOffset, dataOffset =
            match kind with
            | Dense -> 2, 4
            | UltraDense -> 8, 10 // after s_checksum 1+2: time_stamp u32, dev_status u16

        let startRaw = int (BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(capsule, startOffset, 2)))
        // bit 15: the encoder restarted, what we hold from before does not connect to this capsule
        if startRaw &&& 0x8000 <> 0 then
            havePrevious <- false

        let startQ6 = startRaw &&& 0x7FFF

        if havePrevious then
            let currentQ8, previousQ8 = startQ6 <<< 2, previousStartQ6 <<< 2
            let diffQ8 = if previousQ8 > currentQ8 then currentQ8 - previousQ8 + (360 <<< 8) else currentQ8 - previousQ8

            if diffQ8 > (36 <<< 8) then
                discarded <- discarded + 1L
            else
                let incQ16 = (diffQ8 <<< 8) / n
                let mutable angleQ16 = previousQ8 <<< 8

                for i in 0 .. n - 1 do
                    let v = int previous[i]

                    let distQ2, quality =
                        match kind with
                        | Dense -> v <<< 2, (if v <> 0 then 0xBCuy else 0uy) // the SDK's synthetic quality (0x2F << 2)
                        | UltraDense ->
                            match v &&& 0x3 with
                            | 0 ->
                                let d = (v &&& 0xFFC) * 2
                                // two neighbours within 2 mm are averaged (SDK)
                                let d = if lastDistQ2 <> 0 && abs (d - lastDistQ2) <= 8 then (d + lastDistQ2) >>> 1 else d
                                d, byte (v >>> 12)
                            | 1 -> (v &&& 0x1FFC) * 3 + (scale1 <<< 2), byte ((v >>> 13) <<< 1)
                            | 2 -> (v &&& 0x3FFC) * 4 + (scale2 <<< 2), byte ((v >>> 14) <<< 2)
                            | _ -> (v &&& 0x7FFC) * 5 + (scale3 <<< 2), byte ((v >>> 15) <<< 3)

                    if kind = UltraDense then
                        lastDistQ2 <- distQ2

                    let mutable angleQ6 = angleQ16 >>> 10

                    if angleQ6 >= (360 <<< 6) then
                        angleQ6 <- angleQ6 - (360 <<< 6)

                    angleQ16 <- angleQ16 + incQ16

                    onNode
                        { AngleDeg = float32 angleQ6 / 64f
                          DistMm = float32 distQ2 / 4f
                          Quality = quality }

        match kind with
        | Dense ->
            for i in 0 .. n - 1 do
                previous[i] <- uint32 (BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(capsule, dataOffset + i * 2, 2)))
        | UltraDense ->
            // a cabin: two 16-bit words plus one byte whose nibbles extend them to 20 bits
            for c in 0 .. 31 do
                let o = dataOffset + c * 5
                let a = uint32 (BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(capsule, o, 2)))
                let b = uint32 (BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(capsule, o + 2, 2)))
                let high = uint32 capsule[o + 4]
                previous[c * 2] <- a ||| ((high &&& 0xFu) <<< 16)
                previous[c * 2 + 1] <- b ||| ((high >>> 4) <<< 16)

        previousStartQ6 <- startQ6
        havePrevious <- true

/// Nodes → revolutions, cut where the angle wraps past 360°. The first, partial turn is dropped.
type ScanAssembler(samplesPerSecond: float) =
    let nodes = ResizeArray<Node>(4096)
    let mutable lastAngle = -1f
    let mutable seq = 0L
    let mutable sawWrap = false

    member _.Reset() =
        nodes.Clear()
        lastAngle <- -1f
        sawWrap <- false

    member _.Add(node: Node, onScan: Scan -> unit) =
        if lastAngle >= 0f && node.AngleDeg < lastAngle - 180f then
            if sawWrap && nodes.Count > 0 then
                seq <- seq + 1L

                onScan
                    { Seq = seq
                      Nodes = nodes.ToArray()
                      RateHz = (if samplesPerSecond > 0.0 then samplesPerSecond / float nodes.Count else 0.0) }

            sawWrap <- true
            nodes.Clear()

        lastAngle <- node.AngleDeg

        if sawWrap then
            nodes.Add node

/// Byte stream → scans: framer, decoder and assembler behind one call
type ScanReader(kind: CapsuleKind, samplesPerSecond: float) =
    let framer = CapsuleFramer kind
    let decoder = CapsuleDecoder kind
    let assembler = ScanAssembler samplesPerSecond

    member _.Kind = kind
    member _.Capsules = framer.Capsules
    member _.ChecksumErrors = framer.ChecksumErrors
    member _.SkippedBytes = framer.SkippedBytes
    member _.Discarded = decoder.Discarded

    member _.Reset() =
        framer.Reset()
        decoder.Reset()
        assembler.Reset()

    member _.Feed(data: byte[], offset: int, count: int, onScan: Scan -> unit) =
        framer.Feed(data, offset, count, (fun capsule -> decoder.Decode(capsule, (fun node -> assembler.Add(node, onScan)))))
