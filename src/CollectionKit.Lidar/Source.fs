namespace CollectionKit.Lidar

open System
open System.Diagnostics
open System.IO
open System.IO.Ports
open System.Threading

/// Where scans come from. Everything slow or blocking (opening a port, a handshake with hardware
/// that may be silent, a stalled stream) happens on the source's own thread with a timeout; the
/// rest of the service only ever sees scans arriving, or not arriving.
type SourceState =
    | Connecting
    /// the port does not exist or is in use
    | NoPort
    /// the port opens but nothing answers: no power, wrong device, wrong baud rate
    | Silent
    | Streaming
    | Stopped

module SourceState =
    let name state =
        match state with
        | Connecting -> "connecting"
        | NoPort -> "noport"
        | Silent -> "silent"
        | Streaming -> "streaming"
        | Stopped -> "stopped"

type SourceStatus() =
    member val State = Connecting with get, set
    /// the port the source is on, or tried last; empty until the first attempt
    member val Port = "" with get, set
    member val Device: Protocol.DeviceInfo option = None with get, set
    member val Mode: Protocol.ScanMode option = None with get, set
    member val Reconnects = 0 with get, set
    member val LastError = "" with get, set
    member val Scans = 0L with get, set
    member val ChecksumErrors = 0L with get, set
    member val SkippedBytes = 0L with get, set
    member val Discarded = 0L with get, set
    /// turns per second as measured on the last scan (not the configured value)
    member val MeasuredHz = 0.0 with get, set

type ISource =
    inherit IDisposable
    abstract Status: SourceStatus
    /// `onScan` runs on the source's thread
    abstract Start: onScan: (Scan -> unit) -> unit

/// Raw bytes to disk, descriptor first, so a recording replays as a source and serves as a test
/// fixture. Stops by itself at the size cap.
type Recorder(path: string, maxBytes: int64) =
    let stream = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.Read)
    let mutable written = 0L
    let mutable full = false

    member _.Path = path

    member _.Write(data: byte[], offset: int, count: int) =
        if not full then
            try
                stream.Write(data, offset, count)
                written <- written + int64 count

                if written >= maxBytes then
                    full <- true
                    stream.Flush()
                    Log.info $"recording {path} reached {maxBytes / 1_000_000L} MB and stops"
            with ex ->
                full <- true
                Log.warn $"recording stopped: {ex.Message}"

    interface IDisposable with
        member _.Dispose() = stream.Dispose()

exception private LidarFault of string

/// Finding the lidar without being told its port: every port worth a try (Ports.rank) gets a
/// GET_INFO at the baud rate, each on its own thread with a hard time limit, because an adapter
/// that hangs on opening must never hold the service. The first port that answers with device
/// info is the lidar.
module Discovery =
    /// Ok device info; Error "in use" when another program holds the port, "cannot open: ..." for
    /// any other refusal, "silent" when it opens but nothing answers
    let private askInfo (portName: string) (baud: int) : Result<Protocol.DeviceInfo, string> =
        use port = new SerialPort(portName, baud, Parity.None, 8, StopBits.One)
        port.ReadTimeout <- 200
        port.WriteTimeout <- 500
        port.DtrEnable <- false
        port.RtsEnable <- false

        try
            port.Open()
        with
        | :? UnauthorizedAccessException -> raise (LidarFault "in use")
        | ex -> raise (LidarFault $"cannot open: {ex.Message}")

        port.Write(Protocol.request Protocol.CmdStop [||], 0, 2)
        Thread.Sleep 100
        port.DiscardInBuffer()
        let request = Protocol.request Protocol.CmdGetInfo [||]
        port.Write(request, 0, request.Length)

        let readExact (count: int) (timeoutMs: int) =
            let buffer = Array.zeroCreate<byte> count
            let clock = Stopwatch.StartNew()
            let mutable got = 0

            while got < count && clock.ElapsedMilliseconds < int64 timeoutMs do
                try
                    got <- got + port.Read(buffer, got, count - got)
                with :? TimeoutException ->
                    ()

            if got = count then Some buffer else None

        let info =
            match readExact Protocol.descriptorLength 800 |> Option.bind Protocol.tryParseDescriptor with
            | Some d when d.AnswerType = Protocol.AnsDevInfo && d.Size > 0 && d.Size <= 64 -> readExact d.Size 800 |> Option.bind Protocol.tryParseDeviceInfo
            | _ -> None

        match info with
        | Some i -> Ok i
        | None -> Error "silent"

    /// Ok device info, or why not: "in use", "silent", "cannot open: ...", or "no answer within N ms"
    /// (a stuck adapter: its thread is abandoned, the port is left to it)
    let probe (portName: string) (baud: int) (limitMs: int) : Result<Protocol.DeviceInfo, string> =
        let result = ref (Error $"no answer within {limitMs} ms (a stuck adapter: re-plug it)")

        let t =
            Thread(
                (fun () ->
                    try
                        result.Value <- askInfo portName baud
                    with
                    | LidarFault reason -> result.Value <- Error reason
                    | ex -> result.Value <- Error $"cannot open: {ex.Message}"),
                IsBackground = true,
                Name = $"probe-{portName}"
            )

        t.Start()
        t.Join limitMs |> ignore
        result.Value

    /// the first present port that answers as a lidar, in the order of Ports.rank
    let find (baud: int) : (PortInfo * Protocol.DeviceInfo) option =
        Ports.rank (Ports.present ())
        |> List.tryPick (fun p ->
            match probe p.Name baud 3000 with
            | Ok info -> Some(p, info)
            | Error _ -> None)

/// The S3 on a serial port (CP2102 adapter, 1 Mbaud). Connect, handshake, stream; on any fault
/// close, wait, try again — forever. "Port opens but the device is silent" is an ordinary state
/// here (on the TU Delft wall exactly that froze the host process). The port may be "auto": then,
/// and when a configured port is not there, the lidar is looked for on the ports that are.
type SerialSource(portName: string, baud: int, scanMode: string, rpm: int, recorder: Recorder option) =
    let status = SourceStatus()
    let mutable stopping = false
    let mutable worker: Thread = null
    let noticed = Collections.Generic.HashSet<string>()
    let auto = String.IsNullOrWhiteSpace portName || portName.Equals("auto", StringComparison.OrdinalIgnoreCase)

    /// logged once, not once per retry: a lidar that stays unplugged must not fill the log. Finding
    /// the lidar clears the memory, so that losing it again is reported again.
    let notice (level: string -> unit) (text: string) =
        if noticed.Add text then level text

    /// The port to open now: the configured one when it exists, else the one the lidar answers on
    let resolvePort () : string option =
        let ports = Ports.present ()

        if not auto && Ports.isPresent portName ports then
            Some portName
        else
            if not auto then
                notice Log.warn $"{portName} is not present (serial ports: {Ports.names ports}): looking for the lidar on the others"

            match Discovery.find baud with
            | Some(p, info) ->
                noticed.Clear()
                Log.info $"lidar found on {Ports.describe p}: {info.ModelName} serial {info.Serial}"
                Some p.Name
            | None ->
                notice Log.warn $"no lidar answers on any serial port (present: {Ports.names ports}) at {baud} baud"
                None

    let readExact (port: SerialPort) (count: int) (timeoutMs: int) : byte[] option =
        let buffer = Array.zeroCreate<byte> count
        let clock = Stopwatch.StartNew()
        let mutable got = 0

        while got < count && clock.ElapsedMilliseconds < int64 timeoutMs && not stopping do
            try
                got <- got + port.Read(buffer, got, count - got)
            with :? TimeoutException ->
                ()

        if got = count then Some buffer else None

    /// request → (descriptor, body), or None on a timeout or a malformed answer
    let ask (port: SerialPort) (request: byte[]) (timeoutMs: int) =
        port.DiscardInBuffer()
        port.Write(request, 0, request.Length)

        readExact port Protocol.descriptorLength timeoutMs
        |> Option.bind Protocol.tryParseDescriptor
        |> Option.bind (fun d ->
            if d.Size <= 0 || d.Size > 4096 then None else readExact port d.Size timeoutMs |> Option.map (fun body -> d, body))

    let conf (port: SerialPort) (confType: uint32) (mode: int option) =
        ask port (Protocol.confRequest confType mode) 1000
        |> Option.bind (fun (d, body) -> if d.AnswerType = Protocol.AnsLidarConf then Protocol.confPayload confType body else None)

    let scanModes (port: SerialPort) : Protocol.ScanMode list * int =
        let count = conf port Protocol.ConfScanModeCount None |> Option.bind Protocol.u16 |> Option.defaultValue 0
        let typical = conf port Protocol.ConfScanModeTypical None |> Option.bind Protocol.u16 |> Option.defaultValue -1

        [ for id in 0 .. count - 1 do
              let name = conf port Protocol.ConfScanModeName (Some id) |> Option.map Protocol.cString
              let answer = conf port Protocol.ConfScanModeAnsType (Some id) |> Option.bind (fun p -> if p.Length > 0 then Some p[0] else None)
              let us = conf port Protocol.ConfScanModeUsPerSample (Some id) |> Option.bind Protocol.q8
              let maxDistance = conf port Protocol.ConfScanModeMaxDistance (Some id) |> Option.bind Protocol.q8

              match name, answer, us with
              | Some n, Some a, Some u ->
                  yield
                      { Id = id
                        Name = n
                        AnswerType = a
                        UsPerSample = u
                        MaxDistanceM = defaultArg maxDistance 0.0 }
              | _ -> () ],
        typical

    let chooseMode (modes: Protocol.ScanMode list) (typical: int) =
        let supported = modes |> List.filter (fun m -> (Capsule.ofAnswerType m.AnswerType).IsSome)
        let byName = supported |> List.tryFind (fun m -> String.Equals(m.Name, scanMode, StringComparison.OrdinalIgnoreCase))
        let byTypical = supported |> List.tryFind (fun m -> m.Id = typical)

        match byName, byTypical with
        | Some m, _ -> Some m
        | None, Some m ->
            if not (String.Equals(scanMode, "typical", StringComparison.OrdinalIgnoreCase)) then
                Log.warn $"scan mode \"{scanMode}\" is not offered by this device: using its typical mode \"{m.Name}\""

            Some m
        | None, None -> List.tryHead supported

    /// Device info, health and the mode catalogue; raises LidarFault when the device stays silent
    let handshake (port: SerialPort) =
        port.Write(Protocol.request Protocol.CmdStop [||], 0, 2)
        Thread.Sleep 150
        port.DiscardInBuffer()

        let device =
            match ask port (Protocol.request Protocol.CmdGetInfo [||]) 1000 with
            | Some(d, body) when d.AnswerType = Protocol.AnsDevInfo -> Protocol.tryParseDeviceInfo body
            | _ -> None

        match device with
        | None -> raise (LidarFault "silent")
        | Some info ->
            let health =
                match ask port (Protocol.request Protocol.CmdGetHealth [||]) 1000 with
                | Some(d, body) when d.AnswerType = Protocol.AnsDevHealth -> Protocol.tryParseHealth body
                | _ -> None

            let modes, typical = scanModes port
            info, health, modes, typical

    let openPort (name: string) =
        let port = new SerialPort(name, baud, Parity.None, 8, StopBits.One)
        port.ReadTimeout <- 200
        port.WriteTimeout <- 500
        port.ReadBufferSize <- 1 <<< 20
        port.DtrEnable <- false
        port.RtsEnable <- false
        port.Open()
        port

    let session (onScan: Scan -> unit) =
        status.State <- Connecting

        let active =
            match resolvePort () with
            | Some name -> name
            | None ->
                status.State <- NoPort
                raise (LidarFault(if auto then "no lidar found on any serial port" else $"{portName} is not present and no lidar answers on another port"))

        status.Port <- active

        let port =
            try
                openPort active
            with ex ->
                status.State <- NoPort
                raise (LidarFault $"cannot open {active}: {ex.Message}")

        try
            let info, health, modes, typical =
                try
                    handshake port
                with LidarFault "silent" ->
                    status.State <- Silent
                    raise (LidarFault $"{active} opens but nothing answers at {baud} baud (power? the right port?)")

            status.Device <- Some info
            let healthText = health |> Option.map Protocol.healthName |> Option.defaultValue "unknown"
            Log.info $"{active}: {info.ModelName} fw {info.FirmwareMajor}.{info.FirmwareMinor:D2} hw {info.Hardware} serial {info.Serial}, health {healthText}"

            for m in modes do
                let mark = if m.Id = typical then " (typical)" else ""
                Log.info $"  scan mode {m.Id} {m.Name}: answer 0x{m.AnswerType:X2}, {m.SamplesPerSecond:F0} samples/s, {m.MaxDistanceM:F0} m{mark}"

            match health with
            | Some h when h.Status = 2 ->
                // the SDK's advice for a protection stop: reset and come back
                port.Write(Protocol.request Protocol.CmdReset [||], 0, 2)
                Thread.Sleep 2000
                raise (LidarFault $"device reports an error (code 0x{h.ErrorCode:X4}); reset sent")
            | _ -> ()

            let mode =
                match chooseMode modes typical with
                | Some m -> m
                | None -> raise (LidarFault "the device offers no scan mode this service can decode (dense 0x85 or ultra dense 0x86)")

            let kind = (Capsule.ofAnswerType mode.AnswerType).Value
            status.Mode <- Some mode

            port.DiscardInBuffer()
            let start = Protocol.expressScanRequest mode.Id
            port.Write(start, 0, start.Length)

            let descriptor =
                match readExact port Protocol.descriptorLength 2000 with
                | Some bytes ->
                    recorder |> Option.iter (fun r -> r.Write(bytes, 0, bytes.Length))
                    Protocol.tryParseDescriptor bytes
                | None -> None

            match descriptor with
            | Some d when d.AnswerType = mode.AnswerType && d.Size = Capsule.size kind -> ()
            | Some d -> raise (LidarFault $"unexpected scan answer: type 0x{d.AnswerType:X2}, size {d.Size}")
            | None -> raise (LidarFault "no answer to the scan request")

            // Measured on an S3 (fw 1.02): starting a scan puts the motor back at its default
            // speed, so a speed command only holds when it comes AFTER the scan start.
            if rpm > 0 then
                let request = Protocol.motorSpeedRequest rpm
                port.Write(request, 0, request.Length)

            Log.info $"streaming {mode.Name}"
            status.State <- Streaming
            let mutable rateChecked = false
            let sessionScans = ref 0
            let reader = ScanReader(kind, mode.SamplesPerSecond)
            let buffer = Array.zeroCreate<byte> 16384
            let quiet = Stopwatch.StartNew()
            let mutable lastCapsules = 0L

            while not stopping do
                let n =
                    try
                        port.Read(buffer, 0, buffer.Length)
                    with :? TimeoutException ->
                        0

                if n > 0 then
                    recorder |> Option.iter (fun r -> r.Write(buffer, 0, n))

                    reader.Feed(
                        buffer,
                        0,
                        n,
                        fun scan ->
                            status.Scans <- status.Scans + 1L
                            status.MeasuredHz <- scan.RateHz
                            sessionScans.Value <- sessionScans.Value + 1
                            onScan scan
                    )

                    // what the motor really does, once it has settled: a configured speed is a
                    // request, the measurement is the fact
                    if not rateChecked && sessionScans.Value >= 30 then
                        rateChecked <- true
                        let wanted = float rpm / 60.0

                        if rpm > 0 && abs (status.MeasuredHz - wanted) > 0.1 * wanted then
                            Log.warn $"the lidar turns at {status.MeasuredHz:F1} Hz, not the configured {wanted:F1} Hz ({rpm} rpm)"
                        else
                            Log.info $"the lidar turns at {status.MeasuredHz:F1} Hz ({mode.SamplesPerSecond / max 0.1 status.MeasuredHz:F0} samples per turn)"

                    status.ChecksumErrors <- reader.ChecksumErrors
                    status.SkippedBytes <- reader.SkippedBytes
                    status.Discarded <- reader.Discarded

                if reader.Capsules > lastCapsules then
                    lastCapsules <- reader.Capsules
                    quiet.Restart()
                elif quiet.ElapsedMilliseconds > 2000L then
                    raise (LidarFault "the stream stalled: no valid data for 2 s")
        finally
            try
                if port.IsOpen then
                    port.Write(Protocol.request Protocol.CmdStop [||], 0, 2)

                    if stopping then
                        // going down on purpose: let the motor rest
                        Thread.Sleep 50
                        let rest = Protocol.motorSpeedRequest 0
                        port.Write(rest, 0, rest.Length)
            with _ ->
                ()

            try
                port.Dispose()
            with _ ->
                ()

    let run (onScan: Scan -> unit) =
        let mutable backoffMs = 2000

        while not stopping do
            let began = Stopwatch.StartNew()

            try
                session onScan
            with
            | LidarFault message ->
                if message <> status.LastError then Log.warn message
                status.LastError <- message
            | ex ->
                Log.error $"lidar source: {ex.GetType().Name}: {ex.Message}"
                status.LastError <- ex.Message

            if not stopping then
                if status.State = Streaming then status.State <- Connecting
                status.Reconnects <- status.Reconnects + 1
                // a session that ran for a while earns a quick retry; repeated failures back off.
                // Never below 2 s: a port that was just closed is not free at once.
                backoffMs <- if began.ElapsedMilliseconds > 30_000L then 2000 else min 15_000 (backoffMs * 3 / 2)
                let wait = Stopwatch.StartNew()

                while not stopping && wait.ElapsedMilliseconds < int64 backoffMs do
                    Thread.Sleep 100

        status.State <- Stopped

    /// Device info, health and modes without starting a scan (the --probe command)
    member _.Probe() : Result<Protocol.DeviceInfo * Protocol.Health option * Protocol.ScanMode list * int, string> =
        match resolvePort () with
        | None -> Error(if auto then $"no lidar found on any serial port (present: {Ports.names (Ports.present ())})" else $"{portName} is not present and no lidar answers on another port")
        | Some active ->
            status.Port <- active

            try
                use port = openPort active

                try
                    Ok(handshake port)
                with LidarFault _ ->
                    Error $"{active} opens but nothing answers (power? the right port?)"
            with ex ->
                Error $"cannot open {active}: {ex.Message}"

    /// the port in use (or tried last): empty before the first attempt
    member _.Port = status.Port

    interface ISource with
        member _.Status = status

        member _.Start(onScan) =
            worker <- Thread((fun () -> run onScan), IsBackground = true, Name = "lidar-serial")
            worker.Start()

        member _.Dispose() =
            stopping <- true

            if not (isNull worker) && not (worker.Join 3000) then
                Log.warn "the lidar thread did not stop within 3 s"

/// A recording as the source: the real decoder runs on real bytes, paced like the device
/// (speed 1) or as fast as it goes (speed 0). For development without the lidar, and for tests.
type ReplaySource(path: string, loop: bool, speed: float) =
    let status = SourceStatus()
    let mutable stopping = false
    let mutable worker: Thread = null

    let run (onScan: Scan -> unit) =
        try
            let bytes = File.ReadAllBytes path

            match Protocol.tryParseDescriptor bytes |> Option.bind (fun d -> Capsule.ofAnswerType d.AnswerType) with
            | None ->
                status.LastError <- $"{path} does not start with a scan descriptor"
                Log.error status.LastError
            | Some kind ->
                let samplesPerSecond = 1e6 / 31.0 // the S3; a recording does not carry it
                let bytesPerSecond = samplesPerSecond / float (Capsule.points kind) * float (Capsule.size kind)
                let reader = ScanReader(kind, samplesPerSecond)
                status.State <- Streaming
                let looping = if loop then ", looping" else ""
                Log.info $"replaying {Path.GetFileName path} ({kind}, {bytes.Length / 1000} kB){looping}"
                let chunk = 2048
                let mutable again = true

                while again && not stopping do
                    let clock = Stopwatch.StartNew()
                    let mutable pos = Protocol.descriptorLength

                    while pos < bytes.Length && not stopping do
                        let n = min chunk (bytes.Length - pos)

                        reader.Feed(
                            bytes,
                            pos,
                            n,
                            fun scan ->
                                status.Scans <- status.Scans + 1L
                                onScan scan
                        )

                        pos <- pos + n

                        if speed > 0.0 then
                            let due = float (pos - Protocol.descriptorLength) / bytesPerSecond / speed * 1000.0
                            let ahead = due - float clock.ElapsedMilliseconds
                            if ahead > 1.0 then Thread.Sleep(int ahead)

                    status.ChecksumErrors <- reader.ChecksumErrors
                    status.SkippedBytes <- reader.SkippedBytes
                    again <- loop
                    reader.Reset()
        with ex ->
            status.LastError <- ex.Message
            Log.error $"replay: {ex.Message}"

        status.State <- Stopped

    interface ISource with
        member _.Status = status

        member _.Start(onScan) =
            worker <- Thread((fun () -> run onScan), IsBackground = true, Name = "lidar-replay")
            worker.Start()

        member _.Dispose() =
            stopping <- true
            if not (isNull worker) then worker.Join 2000 |> ignore

    /// Blocks until the recording has played out (tests, --replay without --loop)
    member _.Wait() =
        if not (isNull worker) then worker.Join()
