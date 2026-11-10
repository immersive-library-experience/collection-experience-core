module CollectionKit.Lidar.Tests.OscConfigTests

open System
open System.IO
open Xunit
open CollectionKit.Lidar

[<Fact>]
let ``a pointer message is address, type tags and big-endian arguments, all padded to four`` () =
    let bytes = Osc.encode "/pointer/down" [ Osc.Int 3; Osc.Float 0.25f; Osc.Float 0.5f ]
    Assert.Equal(36, bytes.Length)
    Assert.Equal("/pointer/down", Text.Encoding.ASCII.GetString(bytes, 0, 13))
    Assert.Equal<byte[]>([| 0uy; 0uy; 0uy |], bytes[13..15])
    Assert.Equal(",iff", Text.Encoding.ASCII.GetString(bytes, 16, 4))
    Assert.Equal<byte[]>([| 0uy; 0uy; 0uy; 0uy |], bytes[20..23])
    Assert.Equal<byte[]>([| 0uy; 0uy; 0uy; 3uy |], bytes[24..27])
    Assert.Equal<byte[]>([| 0x3Euy; 0x80uy; 0uy; 0uy |], bytes[28..31]) // 0.25
    Assert.Equal<byte[]>([| 0x3Fuy; 0uy; 0uy; 0uy |], bytes[32..35]) // 0.5
    // an address of exactly a multiple of four still gets its terminating zeros
    Assert.Equal(12, (Osc.encode "/abc" []).Length)

let parse (json: string) =
    let log = ResizeArray<string>()
    Config.parse json log.Add, List.ofSeq log

let minimal =
    """{ "schema": 1, "port": "COM7", "baud": 1000000, "scanMode": "UltraDense", "rpm": 900,
         "mount": { "zeroAngleDeg": 180, "clockwise": true },
         "surfaces": [ { "name": "scherm", "roi": { "xMin": -465, "xMax": 465, "yMin": 1360, "yMax": 1890 }, "calibration": null, "osc": "127.0.0.1:7401" } ],
         "view": { "port": 7410 }, "telemetry": "", "instance": "lidar" }"""

[<Fact>]
let ``the example config that ships with the service is valid`` () =
    let log = ResizeArray<string>()

    match Config.load (Path.Combine(AppContext.BaseDirectory, "lidar.example.json")) log.Add with
    | Error errors -> failwithf "%A" errors
    | Ok config ->
        Assert.Equal("UltraDense", config.ScanMode)
        Assert.Equal(900, config.Rpm)
        Assert.Equal(930.0, (Assert.Single config.Surfaces).Roi.Width)
        Assert.Equal(TrackerSettings.defaults, config.Tracker)
        // it spells everything out: no default was needed, nothing was unknown
        Assert.Empty log

[<Fact>]
let ``a relative telemetry directory counts from the config file, not from where the service was started`` () =
    let folder = Path.Combine(Path.GetTempPath(), "lidar-telemetry-" + Guid.NewGuid().ToString "N")
    Directory.CreateDirectory folder |> ignore

    try
        let load (telemetry: string) =
            let path = Path.Combine(folder, "lidar.json")
            File.WriteAllText(path, minimal.Replace("\"telemetry\": \"\"", $"\"telemetry\": \"{telemetry}\""))
            (Config.load path ignore |> Result.defaultWith (fun e -> failwithf "%A" e)).TelemetryDir

        Assert.Equal(Path.Combine(folder, "telemetry"), load "telemetry")
        Assert.Equal(Path.GetFullPath(Path.Combine(folder, "..", "elders")), load "../elders")
        // off stays off, and an absolute path is taken as written
        Assert.Equal("", load "")
        let absolute = Path.Combine(folder, "abs").Replace("\\", "/")
        Assert.Equal(absolute, load absolute)
    finally
        Directory.Delete(folder, true)

[<Fact>]
let ``nothing falls back silently: defaults are logged, unknown keys warned about`` () =
    match parse minimal with
    | Ok config, log ->
        Assert.Equal(TrackerSettings.defaults, config.Tracker)
        Assert.Contains(log, fun line -> line.Contains "tracker absent")
    | Error errors, _ -> failwithf "%A" errors

    match parse (minimal.Replace("\"rpm\": 900,", "\"rpm\": 900, \"rpn\": 1, \"tracker\": { \"maxJumpMm\": 90 },")) with
    | Ok config, log ->
        Assert.Equal(90.0, config.Tracker.MaxJumpMm)
        Assert.Contains(log, fun line -> line.Contains "unknown key .rpn")
        Assert.Contains(log, fun line -> line.Contains "tracker.clusterGapMm absent, default 25")
    | Error errors, _ -> failwithf "%A" errors

[<Fact>]
let ``a config that does not fit stops the service with a reason`` () =
    let errorsOf json = match parse json with Error e, _ -> String.Join(" | ", e) | Ok _, _ -> ""
    Assert.Contains("schema 2 does not match", errorsOf (minimal.Replace("\"schema\": 1", "\"schema\": 2")))
    Assert.Contains("schema is missing", errorsOf (minimal.Replace("\"schema\": 1,", "")))
    Assert.Contains("at least one surface", errorsOf (minimal.Replace("\"surfaces\": [", "\"surfaces_off\": [")))
    Assert.Contains("xMax must exceed xMin", errorsOf (minimal.Replace("\"xMax\": 465", "\"xMax\": -500")))
    Assert.Contains("rpm: expected a number", errorsOf (minimal.Replace("\"rpm\": 900", "\"rpm\": \"fast\"")))
    Assert.Contains("480 to 1200", errorsOf (minimal.Replace("\"rpm\": 900", "\"rpm\": 2400")))
    Assert.Contains("host:port", errorsOf (minimal.Replace("127.0.0.1:7401", "localhost")))
    Assert.Contains("mount: required", errorsOf (minimal.Replace("\"mount\":", "\"mount_off\":")))
    Assert.Contains("not valid JSON", errorsOf "{ nope")

// ── one config per installation of a profile ─────────────────────────────────────────────

[<Fact>]
let ``which installation this machine is: named, marked in active.install, or the only one`` () =
    let dir = Path.Combine(Path.GetTempPath(), "lidar-install-" + Guid.NewGuid().ToString "N")
    Directory.CreateDirectory dir |> ignore
    let touch (name: string) = File.WriteAllText(Path.Combine(dir, name), "{}")
    let nameOf (r: Result<Install.Choice, string>) = match r with Ok c -> c.Name | Error e -> "ERROR " + e

    try
        Assert.StartsWith("ERROR no lidar.<installation>.json", nameOf (Install.resolve dir None))
        touch "lidar.42.json"
        // the sidecars and backups of an installation are no installations
        for other in [ "lidar.42.mask.json"; "lidar.42.reference.json"; "lidar.mask.json"; "lidar.reference.json"; "lidar.42.json.bak-20260917-231500"; "lidar.json" ] do
            touch other

        Assert.Equal<string list>([ "42" ], Install.available dir)
        let only = (Install.resolve dir None) |> Result.defaultWith failwith
        Assert.Equal(("42", Path.Combine(dir, "lidar.42.json"), None), (only.Name, only.Path, only.Warning))

        touch "lidar.etalage.json"
        // a machine that does not say which it is gets production, and is told so
        let unknown = (Install.resolve dir None) |> Result.defaultWith failwith
        Assert.Equal("etalage", unknown.Name)
        Assert.Contains("active.install", unknown.Warning.Value)
        // the marker decides; a comment line and blank lines are fine
        File.WriteAllText(Install.markerPath dir, "# this machine\n\n  42  \n")
        Assert.Equal("42", nameOf (Install.resolve dir None))
        // the command line beats the marker
        Assert.Equal("etalage", nameOf (Install.resolve dir (Some "Etalage")))
        Assert.StartsWith("ERROR there is no lidar.scratch.json", nameOf (Install.resolve dir (Some "scratch")))
        File.WriteAllText(Install.markerPath dir, "scratch")
        Assert.Contains("says \"scratch\"", nameOf (Install.resolve dir None))
    finally
        Directory.Delete(dir, true)

[<Fact>]
let ``the installations that ship with the Beeld en Geluid profile load without a remark`` () =
    // the profile ships with the workshop, not with the public core (tools/publish_public.py): nothing to check there
    let rec up (dir: string) =
        if isNull dir then None
        elif Directory.Exists(Path.Combine(dir, "profiles", "beeldengeluid")) then Some dir
        else up (Path.GetDirectoryName dir)
    match up AppContext.BaseDirectory with
    | None -> ()
    | Some root ->
    let profile = Path.Combine(root, "profiles", "beeldengeluid")
    Assert.Equal<string list>([ "42"; "demo"; "etalage" ], Install.available profile)

    for name in Install.available profile do
        let log = ResizeArray<string>()

        match Config.load (Install.configPath profile name) log.Add with
        | Error errors -> failwithf "%s: %A" name errors
        | Ok config ->
            Assert.NotEmpty config.Surfaces
            Assert.Empty log

[<Fact>]
let ``osc is a string for one consumer, the form every profile has, or a list of targets`` () =
    match parse minimal with
    | Ok c, _ -> Assert.Equal<(string * int) list>([ "127.0.0.1", 7401 ], (Assert.Single c.Surfaces).OscTargets)
    | Error errors, _ -> failwithf "%A" errors

    let two = minimal.Replace("\"osc\": \"127.0.0.1:7401\"", "\"osc\": [\"127.0.0.1:7401\", \"127.0.0.1:7420\"]")

    match parse two with
    | Ok c, _ -> Assert.Equal<(string * int) list>([ "127.0.0.1", 7401; "127.0.0.1", 7420 ], (Assert.Single c.Surfaces).OscTargets)
    | Error errors, _ -> failwithf "%A" errors

    // a target that is no host:port is an error, in both forms; an empty list too
    for bad in [ "\"osc\": \"7401\""; "\"osc\": [\"127.0.0.1:7401\", 7420]"; "\"osc\": []" ] do
        match parse (minimal.Replace("\"osc\": \"127.0.0.1:7401\"", bad)) with
        | Ok _, _ -> failwithf "%s should not parse" bad
        | Error errors, _ -> Assert.Contains(errors, fun e -> e.Contains "osc")

[<Fact>]
let ``the scan channel is off unless scan.osc names a target`` () =
    match parse minimal with
    | Ok c, log ->
        Assert.Equal(None, c.ScanOsc)
        Assert.DoesNotContain(log, fun line -> line.Contains "scan") // off without a remark: the profiles stay remark-free
    | Error errors, _ -> failwithf "%A" errors

    let on = minimal.Replace("\"view\": { \"port\": 7410 }", "\"scan\": { \"osc\": \"127.0.0.1:7421\" }, \"view\": { \"port\": 7410 }")

    match parse on with
    | Ok c, _ ->
        Assert.Equal(Some("127.0.0.1", 7421), c.ScanOsc)
    | Error errors, _ -> failwithf "%A" errors

    match parse (minimal.Replace("\"view\": { \"port\": 7410 }", "\"scan\": { \"osc\": \"\" }, \"view\": { \"port\": 7410 }")) with
    | Ok c, _ -> Assert.Equal(None, c.ScanOsc)
    | Error errors, _ -> failwithf "%A" errors

[<Fact>]
let ``a blob is sized, written and padded to four bytes`` () =
    let bytes = Osc.encode "/scan/points" [ Osc.Int 1; Osc.Blob [| 1uy; 2uy; 3uy |] ]
    // "/scan/points" + zero -> 16; ",ib" + zero -> 4; the int -> 4; size 4 + 3 bytes padded to 4 -> 8
    Assert.Equal(32, bytes.Length)
    Assert.Equal(",ib", Text.Encoding.ASCII.GetString(bytes, 16, 3))
    Assert.Equal<byte[]>([| 0uy; 0uy; 0uy; 3uy; 1uy; 2uy; 3uy; 0uy |], bytes[24..])

[<Fact>]
let ``a revolution goes out in datagrams of at most 300 points, int16 millimetres little-endian`` () =
    let points = Array.init (650 * 2) (fun k -> if k % 2 = 0 then float32 (k / 2) - 300.5f else 1234.4f)
    let messages = Osc.scanMessages 42L 14.9 points
    Assert.Equal(3, messages.Length)

    let counts =
        [ for _, args in messages ->
              match args with
              | [ Osc.Int seq; Osc.Int _; Osc.Int parts; Osc.Int n; Osc.Float rate; Osc.Blob blob ] ->
                  Assert.Equal(42, seq)
                  Assert.Equal(3, parts)
                  Assert.Equal(14.9f, rate)
                  Assert.Equal(n * 4, blob.Length)
                  n
              | other -> failwithf "unexpected arguments %A" other ]

    Assert.Equal<int list>([ 300; 300; 50 ], counts)
    // the first point: x = -300.5 rounds to -300 (banker's rounding), y = 1234
    match snd messages[0] with
    | [ _; _; _; _; _; Osc.Blob blob ] ->
        Assert.Equal(-300s, BitConverter.ToInt16(blob, 0))
        Assert.Equal(1234s, BitConverter.ToInt16(blob, 2))
    | _ -> failwith "no blob"
    // nothing in, one empty message out (a consumer still sees the revolution)
    Assert.Equal(1, (Osc.scanMessages 1L 15.0 [||]).Length)
