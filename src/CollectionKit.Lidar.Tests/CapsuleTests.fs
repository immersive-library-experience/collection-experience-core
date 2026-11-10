module CollectionKit.Lidar.Tests.CapsuleTests

open System
open System.IO
open Xunit
open CollectionKit.Lidar

/// Recordings of the S3 on a desk, 600 rpm, cut out of the middle of a capture: they start in the
/// middle of a capsule on purpose. The first seven bytes are the scan descriptor.
let fixture (name: string) = File.ReadAllBytes(Path.Combine(AppContext.BaseDirectory, "fixtures", name))

let decode (bytes: byte[]) (chunk: int) =
    let kind = (Protocol.tryParseDescriptor bytes |> Option.bind (fun d -> Capsule.ofAnswerType d.AnswerType)).Value
    let reader = ScanReader(kind, 1e6 / 31.0)
    let scans = ResizeArray<Scan>()
    let mutable pos = Protocol.descriptorLength

    while pos < bytes.Length do
        let n = min chunk (bytes.Length - pos)
        reader.Feed(bytes, pos, n, scans.Add)
        pos <- pos + n

    reader, List.ofSeq scans

let median (values: float list) = (List.sort values)[values.Length / 2]

[<Theory>]
[<InlineData("s3_denseboost_600rpm.bin", 84)>]
[<InlineData("s3_ultradense_600rpm.bin", 170)>]
let ``a real recording decodes into clean revolutions`` (name: string, capsuleSize: int) =
    let bytes = fixture name
    let reader, scans = decode bytes 4096
    Assert.Equal(capsuleSize, Capsule.size reader.Kind)
    Assert.Equal(0L, reader.ChecksumErrors)
    Assert.Equal(0L, reader.Discarded)
    // cut mid-capsule: the framer had to hunt for sync once, and not for long
    Assert.InRange(reader.SkippedBytes, 1L, int64 capsuleSize * 3L)
    Assert.InRange(scans.Length, 8, 20)
    // 32 258 samples/s at 600 rpm: 3 226 per turn, 0,1125 degrees apart (the S3 datasheet)
    let perTurn = median (scans |> List.map (fun s -> float s.Nodes.Length))
    Assert.InRange(perTurn, 3150.0, 3300.0)
    Assert.InRange(median (scans |> List.map (fun s -> s.RateHz)), 9.7, 10.3)

    for s in scans do
        let angles = s.Nodes |> Array.map (fun n -> n.AngleDeg)
        Assert.True(angles |> Array.pairwise |> Array.forall (fun (a, b) -> b >= a), $"scan {s.Seq}: angles ascend")
        Assert.InRange(angles[0], 0f, 1f)
        Assert.InRange(angles[angles.Length - 1], 359f, 360f)
        // a desk in a room: most beams return something, and nothing beyond the S3's 40 m
        let valid = s.Nodes |> Array.filter (fun n -> n.DistMm > 0f)
        Assert.True(float valid.Length > 0.5 * float s.Nodes.Length)
        Assert.True(valid |> Array.forall (fun n -> n.DistMm >= 30f && n.DistMm < 40000f))

[<Fact>]
let ``the chunk size of the byte stream does not change the result`` () =
    let bytes = fixture "s3_ultradense_600rpm.bin"
    let _, reference = decode bytes 4096

    for chunk in [ 1; 7; 170; 1000 ] do
        let _, scans = decode bytes chunk
        Assert.Equal(reference.Length, scans.Length)
        Assert.True(List.forall2 (fun (a: Scan) (b: Scan) -> a.Nodes = b.Nodes) reference scans, $"chunk {chunk}")

[<Fact>]
let ``UltraDense and DenseBoost agree on the distances of the same room`` () =
    // two encodings of the same scene, seconds apart: plain millimetres against the scale-coded
    // 20-bit values. If the scale decoding were off, the two would not meet.
    let perDegree (scans: Scan list) =
        scans
        |> List.collect (fun s -> s.Nodes |> Array.filter (fun n -> n.DistMm > 0f) |> Array.map (fun n -> int n.AngleDeg, float n.DistMm) |> List.ofArray)
        |> List.groupBy fst
        |> List.filter (fun (_, v) -> v.Length >= 40)
        |> List.map (fun (deg, v) -> deg, median (v |> List.map snd))
        |> Map.ofList

    let dense = perDegree (snd (decode (fixture "s3_denseboost_600rpm.bin") 4096))
    let ultra = perDegree (snd (decode (fixture "s3_ultradense_600rpm.bin") 4096))
    let shared = dense |> Map.toList |> List.choose (fun (deg, d) -> ultra |> Map.tryFind deg |> Option.map (fun u -> abs (d - u)))
    Assert.True(shared.Length > 150, $"{shared.Length} shared degrees")
    let close = shared |> List.filter (fun delta -> delta <= 20.0) |> List.length
    Assert.True(float close / float shared.Length > 0.9, $"{close} of {shared.Length} degrees within 20 mm")

[<Fact>]
let ``UltraDense carries a quality per return, DenseBoost a constant`` () =
    let qualities name = snd (decode (fixture name) 4096) |> List.collect (fun s -> s.Nodes |> Array.filter (fun n -> n.DistMm > 0f) |> Array.map (fun n -> int n.Quality) |> List.ofArray)
    Assert.True((qualities "s3_ultradense_600rpm.bin" |> List.distinct).Length > 10)
    Assert.Equal<int list>([ 0xBC ], qualities "s3_denseboost_600rpm.bin" |> List.distinct)

[<Fact>]
let ``corrupt and missing bytes cost a capsule or two, not the stream`` () =
    let bytes = fixture "s3_denseboost_600rpm.bin"
    let _, clean = decode bytes 4096
    let damaged = Array.copy bytes
    damaged[20_000] <- damaged[20_000] ^^^ 0x40uy // one flipped bit
    let shortened = Array.append damaged[.. 49_999] damaged[50_013 ..] // thirteen bytes lost on the wire
    let reader, scans = decode shortened 4096
    Assert.InRange(reader.ChecksumErrors, 1L, 6L)
    Assert.InRange(scans.Length, clean.Length - 1, clean.Length)
    // the revolutions after the damage are intact again
    let last = List.last scans
    Assert.InRange(float last.Nodes.Length, 3100.0, 3300.0)

[<Fact>]
let ``a recording replays through the source like the device`` () =
    let path = Path.Combine(AppContext.BaseDirectory, "fixtures", "s3_ultradense_600rpm.bin")
    let scans = ResizeArray<Scan>()
    let source = new ReplaySource(path, false, 0.0)
    (source :> ISource).Start scans.Add
    source.Wait()
    let status = (source :> ISource).Status
    Assert.Equal(Stopped, status.State)
    Assert.Equal(0L, status.ChecksumErrors)
    Assert.Equal(int64 scans.Count, status.Scans)
    Assert.Equal((snd (decode (fixture "s3_ultradense_600rpm.bin") 4096)).Length, scans.Count)
