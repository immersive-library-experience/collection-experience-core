module CollectionKit.Lidar.Tests.ProtocolTests

open System
open Xunit
open CollectionKit.Lidar

[<Fact>]
let ``a request without payload is two bytes, with payload it carries size and xor checksum`` () =
    Assert.Equal<byte[]>([| 0xA5uy; 0x25uy |], Protocol.request Protocol.CmdStop [||])
    // the classic express scan request of the protocol manual
    Assert.Equal<byte[]>([| 0xA5uy; 0x82uy; 0x05uy; 0uy; 0uy; 0uy; 0uy; 0uy; 0x22uy |], Protocol.expressScanRequest 0)
    let ultra = Protocol.expressScanRequest 2
    Assert.Equal(2uy, ultra[3])
    Assert.Equal(0uy, ultra |> Array.fold (^^^) 0uy) // xor over a whole packet including its checksum is zero

[<Fact>]
let ``motor speed and conf requests are little endian`` () =
    let speed = Protocol.motorSpeedRequest 900
    Assert.Equal<byte[]>([| 0xA5uy; 0xA8uy; 0x02uy; 0x84uy; 0x03uy |], speed[0..4])
    let conf = Protocol.confRequest Protocol.ConfScanModeName (Some 2)
    Assert.Equal<byte[]>([| 0xA5uy; 0x84uy; 0x06uy; 0x7Fuy; 0uy; 0uy; 0uy; 0x02uy; 0uy |], conf[0..8])

[<Fact>]
let ``the descriptors the S3 really sent parse to size, loop flag and answer type`` () =
    let dense = Protocol.tryParseDescriptor (Convert.FromHexString "A55A5400004085")
    Assert.Equal(Some { Protocol.Size = 84; Protocol.Loop = true; Protocol.AnswerType = 0x85uy }, dense)
    let ultra = Protocol.tryParseDescriptor (Convert.FromHexString "A55AAA00004086")
    Assert.Equal(Some { Protocol.Size = 170; Protocol.Loop = true; Protocol.AnswerType = 0x86uy }, ultra)
    let info = Protocol.tryParseDescriptor (Convert.FromHexString "A55A1400000004")
    Assert.Equal(Some { Protocol.Size = 20; Protocol.Loop = false; Protocol.AnswerType = 0x04uy }, info)
    Assert.Equal(None, Protocol.tryParseDescriptor (Convert.FromHexString "A55B1400000004"))
    Assert.Equal(None, Protocol.tryParseDescriptor [| 0xA5uy; 0x5Auy |])

[<Fact>]
let ``device info of the S3 on the desk: model 0x81 is an S3M1`` () =
    let body = Array.append [| 0x81uy; 0x02uy; 0x01uy; 18uy |] (Convert.FromHexString "830FE18AC0E098D6A5E29CF716DF4E6A")
    let info = (Protocol.tryParseDeviceInfo body).Value
    Assert.Equal("S3M1", info.ModelName)
    Assert.Equal((1, 2, 18), (info.FirmwareMajor, info.FirmwareMinor, info.Hardware))
    Assert.Equal("830FE18AC0E098D6A5E29CF716DF4E6A", info.Serial)
    Assert.Equal("A1M8", { info with Model = 0x18uy }.ModelName)
    Assert.Equal("C1M1", { info with Model = 0x41uy }.ModelName)
    Assert.True((Protocol.tryParseDeviceInfo [| 1uy; 2uy |]).IsNone)

[<Fact>]
let ``conf answers only count when they echo the asked type`` () =
    let body = [| 0x71uy; 0uy; 0uy; 0uy; 0x00uy; 0x1Fuy; 0uy; 0uy |] // 31.0 us per sample in q8
    Assert.Equal(Some 31.0, Protocol.confPayload Protocol.ConfScanModeUsPerSample body |> Option.bind Protocol.q8)
    Assert.Equal(None, Protocol.confPayload Protocol.ConfScanModeName body)
    Assert.Equal("UltraDense", Protocol.cString (Array.append (Text.Encoding.ASCII.GetBytes "UltraDense") [| 0uy; 0x55uy |]))
    Assert.Equal("ok", Protocol.healthName (Protocol.tryParseHealth [| 0uy; 0uy; 0uy |]).Value)
