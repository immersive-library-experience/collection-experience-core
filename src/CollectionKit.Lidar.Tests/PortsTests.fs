module CollectionKit.Lidar.Tests.PortsTests

open Xunit
open CollectionKit.Lidar

let port name vid pid =
    { Name = name; Vid = vid; Pid = pid; Description = "" }

[<Fact>]
let ``the CP210x adapter is tried first, other adapters after it, a CH340 never`` () =
    let ports =
        [ port "COM10" "1A86" "7523" // radar
          port "COM3" "067B" "23A3" // some Prolific adapter
          port "COM8" "1A86" "7523" // radar
          port "COM7" "10C4" "EA60" // the lidar's CP2102
          port "COM1" "" "" ] // a bare port

    let ranked = Ports.rank ports |> List.map (fun p -> p.Name)
    Assert.Equal<string list>([ "COM7"; "COM1"; "COM3" ], ranked)

[<Fact>]
let ``ports sort by number, not by text`` () =
    let ranked = Ports.rank [ port "COM10" "" ""; port "COM9" "" ""; port "COM2" "" "" ] |> List.map (fun p -> p.Name)
    Assert.Equal<string list>([ "COM2"; "COM9"; "COM10" ], ranked)

[<Fact>]
let ``presence is checked without regard to case`` () =
    let ports = [ port "COM7" "10C4" "EA60" ]
    Assert.True(Ports.isPresent "com7" ports)
    Assert.False(Ports.isPresent "COM8" ports)

[<Fact>]
let ``a port describes itself with its adapter when it has one`` () =
    Assert.Equal("COM7 (USB 10C4:EA60)", Ports.describe (port "COM7" "10C4" "EA60"))
    Assert.Equal("COM1", Ports.describe (port "COM1" "" ""))
    Assert.Equal("COM7 (Silicon Labs CP210x)", Ports.describe { port "COM7" "10C4" "EA60" with Description = "Silicon Labs CP210x" })
    Assert.Equal("none", Ports.names [])

[<Fact>]
let ``the config accepts port auto`` () =
    let log = ResizeArray<string>()

    let json =
        """{ "schema": 1, "port": "auto", "baud": 1000000, "scanMode": "UltraDense", "rpm": 900,
             "mount": { "zeroAngleDeg": 180, "clockwise": true },
             "surfaces": [ { "name": "scherm", "roi": { "xMin": -465, "xMax": 465, "yMin": 1360, "yMax": 1890 }, "calibration": null, "osc": "127.0.0.1:7401" } ],
             "view": { "port": 7410 }, "telemetry": "", "instance": "lidar" }"""

    match Config.parse json log.Add with
    | Ok c -> Assert.Equal("auto", c.Port)
    | Error errors -> failwithf "%A" errors
