namespace CollectionKit.Lidar

open System
open System.IO
open System.Text.Json

/// Console log with a timestamp; the kiosk watchdog redirects it to a file
module Log =
    let private gate = obj ()

    let private write (level: string) (message: string) =
        lock gate (fun () -> Console.WriteLine($"""{DateTime.Now.ToString "yyyy-MM-dd HH:mm:ss"} {level} {message}"""))

    let info (message: string) = write "INFO " message
    let warn (message: string) = write "WARN " message
    let error (message: string) = write "ERROR" message

/// Local-first telemetry in the monitoring contract (docs/monitoring-contract.md): append-only
/// JSONL rows in the ingest envelope, tailed by tools/monitor/uploader.py. The same writer as the
/// Explorer's (that one lives in a WinForms exe, so it is repeated here). Never throws.
type TelemetryWriter(dir: string, instance: string) =
    let gate = obj ()
    let enabled = not (String.IsNullOrWhiteSpace dir)
    let options = JsonSerializerOptions(Encoder = Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping)

    do
        if enabled then
            try
                Directory.CreateDirectory dir |> ignore
            with _ ->
                ()

    member _.Enabled = enabled

    member private _.Write(kind: string, file: string, event: string, data: (string * obj) list) =
        if enabled then
            try
                let row = Collections.Generic.Dictionary<string, obj>()
                row["schema"] <- 1
                row["ts"] <- DateTimeOffset.Now.ToString "yyyy-MM-dd'T'HH:mm:sszzz"
                row["instance"] <- instance
                row["kind"] <- kind
                row["event"] <- event
                let payload = Collections.Generic.Dictionary<string, obj>()

                for k, v in data do
                    payload[k] <- v

                row["data"] <- payload
                let line = JsonSerializer.Serialize(row, options) + "\n"

                lock gate (fun () ->
                    use stream = new FileStream(Path.Combine(dir, file), FileMode.Append, FileAccess.Write, FileShare.ReadWrite)
                    use writer = new StreamWriter(stream, Text.UTF8Encoding false)
                    writer.Write line)
            with _ ->
                ()

    member this.Heartbeat(data: (string * obj) list) =
        this.Write("ops", $"""telemetry-{instance}-{DateTime.Now.ToString "yyyyMMdd"}.jsonl""", "heartbeat", data)

    member this.Alarm(event: string, data: (string * obj) list) =
        this.Write("alarm", $"""alarms-{DateTime.Now.ToString "yyyyMMdd"}.jsonl""", event, data)
