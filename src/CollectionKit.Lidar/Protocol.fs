namespace CollectionKit.Lidar

open System
open System.Buffers.Binary
open System.Text

/// Slamtec RPLIDAR serial protocol, the subset a touch plane needs: requests, the response
/// descriptor, device info / health, and the scan-mode catalogue (GET_LIDAR_CONF).
/// Ported from the official rplidar_sdk (BSD 2-clause, (c) Shanghai Slamtec Co., Ltd.):
/// sl_lidar_protocol.h, sl_lidar_cmd.h, sl_lidar_driver.cpp. Checked against an S3M1, fw 1.02.
module Protocol =

    [<Literal>]
    let CmdStop = 0x25uy
    [<Literal>]
    let CmdReset = 0x40uy
    [<Literal>]
    let CmdGetInfo = 0x50uy
    [<Literal>]
    let CmdGetHealth = 0x52uy
    [<Literal>]
    let CmdExpressScan = 0x82uy
    [<Literal>]
    let CmdGetLidarConf = 0x84uy
    /// S series: the motor speed is a command (rpm), there is no motor pin
    [<Literal>]
    let CmdMotorSpeed = 0xA8uy

    [<Literal>]
    let AnsDevInfo = 0x04uy
    [<Literal>]
    let AnsDevHealth = 0x06uy
    [<Literal>]
    let AnsLidarConf = 0x20uy
    /// "DenseBoost" on the S3: 40 plain distances per 84-byte capsule, no quality
    [<Literal>]
    let AnsDenseCapsule = 0x85uy
    /// "UltraDense" on the S3: 64 scale-coded distances with quality per 170-byte capsule
    [<Literal>]
    let AnsUltraDenseCapsule = 0x86uy

    let ConfScanModeCount = 0x70u
    let ConfScanModeUsPerSample = 0x71u
    let ConfScanModeMaxDistance = 0x74u
    let ConfScanModeAnsType = 0x75u
    let ConfScanModeTypical = 0x7Cu
    let ConfScanModeName = 0x7Fu
    let ConfMinRotFreq = 0x04u
    let ConfMaxRotFreq = 0x05u

    /// A5 cmd, or with a payload: A5 cmd|0x80 size payload... xor-checksum over everything before it
    let request (cmd: byte) (payload: byte[]) : byte[] =
        if payload.Length = 0 then
            [| 0xA5uy; cmd |]
        else
            let pkt = Array.zeroCreate<byte> (4 + payload.Length)
            pkt[0] <- 0xA5uy
            pkt[1] <- cmd ||| 0x80uy
            pkt[2] <- byte payload.Length
            Array.blit payload 0 pkt 3 payload.Length
            let mutable checksum = 0uy
            for i in 0 .. pkt.Length - 2 do
                checksum <- checksum ^^^ pkt[i]
            pkt[pkt.Length - 1] <- checksum
            pkt

    /// working_mode u8, working_flags u16, param u16
    let expressScanRequest (modeId: int) =
        request CmdExpressScan [| byte modeId; 0uy; 0uy; 0uy; 0uy |]

    let motorSpeedRequest (rpm: int) =
        let payload = Array.zeroCreate<byte> 2
        BinaryPrimitives.WriteUInt16LittleEndian(Span payload, uint16 (max 0 (min 65535 rpm)))
        request CmdMotorSpeed payload

    /// conf type u32, optionally followed by the scan mode id u16
    let confRequest (confType: uint32) (mode: int option) =
        let payload = Array.zeroCreate<byte> (match mode with Some _ -> 6 | None -> 4)
        BinaryPrimitives.WriteUInt32LittleEndian(Span(payload, 0, 4), confType)
        mode |> Option.iter (fun m -> BinaryPrimitives.WriteUInt16LittleEndian(Span(payload, 4, 2), uint16 m))
        request CmdGetLidarConf payload

    /// The 7 bytes before every answer: A5 5A, size (30 bits) + subtype (2 bits), answer type.
    /// Loop = a measurement stream: the descriptor comes once, then packets of `Size` bytes.
    type Descriptor = { Size: int; Loop: bool; AnswerType: byte }

    let descriptorLength = 7

    let tryParseDescriptor (bytes: byte[]) : Descriptor option =
        if bytes.Length < descriptorLength || bytes[0] <> 0xA5uy || bytes[1] <> 0x5Auy then
            None
        else
            let sizeSub = BinaryPrimitives.ReadUInt32LittleEndian(ReadOnlySpan(bytes, 2, 4))
            Some
                { Size = int (sizeSub &&& 0x3FFFFFFFu)
                  Loop = (sizeSub >>> 30) &&& 1u = 1u
                  AnswerType = bytes[6] }

    type DeviceInfo =
        { Model: byte
          FirmwareMajor: int
          FirmwareMinor: int
          Hardware: int
          Serial: string }

        /// "S3M1" for model 0x81: the SDK's naming (A below major 4, C from 4, S from 6, T from 9, M from 12)
        member this.ModelName =
            let major, minor = int (this.Model >>> 4), int (this.Model &&& 0xFuy)
            if major >= 12 then $"M{major - 11}M{minor}"
            elif major >= 9 then $"T{major - 8}M{minor}"
            elif major >= 6 then $"S{major - 5}M{minor}"
            elif major >= 4 then $"C{major - 3}M{minor}"
            else $"A{major}M{minor}"

    let tryParseDeviceInfo (body: byte[]) : DeviceInfo option =
        if body.Length < 20 then
            None
        else
            let fw = BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(body, 1, 2))
            Some
                { Model = body[0]
                  FirmwareMajor = int (fw >>> 8)
                  FirmwareMinor = int (fw &&& 0xFFus)
                  Hardware = int body[3]
                  Serial = Convert.ToHexString(body, 4, 16) }

    type Health = { Status: int; ErrorCode: int }

    let healthName (h: Health) =
        match h.Status with
        | 0 -> "ok"
        | 1 -> "warning"
        | 2 -> "error"
        | n -> $"status {n}"

    let tryParseHealth (body: byte[]) : Health option =
        if body.Length < 3 then
            None
        else
            Some
                { Status = int body[0]
                  ErrorCode = int (BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(body, 1, 2))) }

    type ScanMode =
        { Id: int
          Name: string
          AnswerType: byte
          UsPerSample: float
          MaxDistanceM: float }

        member this.SamplesPerSecond = if this.UsPerSample > 0.0 then 1e6 / this.UsPerSample else 0.0

    /// The payload of a GET_LIDAR_CONF answer once its echoed type matches; None otherwise
    let confPayload (confType: uint32) (body: byte[]) : byte[] option =
        if body.Length >= 4 && BinaryPrimitives.ReadUInt32LittleEndian(ReadOnlySpan(body, 0, 4)) = confType then
            Some body[4..]
        else
            None

    let u16 (payload: byte[]) = if payload.Length >= 2 then Some(int (BinaryPrimitives.ReadUInt16LittleEndian(ReadOnlySpan(payload, 0, 2)))) else None
    /// q8 fixed point: microseconds per sample, metres
    let q8 (payload: byte[]) = if payload.Length >= 4 then Some(float (BinaryPrimitives.ReadUInt32LittleEndian(ReadOnlySpan(payload, 0, 4))) / 256.0) else None

    let cString (payload: byte[]) =
        let stop = Array.IndexOf(payload, 0uy)
        Encoding.ASCII.GetString(payload, 0, (if stop < 0 then payload.Length else stop))
