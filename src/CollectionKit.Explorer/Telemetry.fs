/// Local-first telemetry (docs/monitoring-contract.md): the Explorer writes append-only JSONL
/// rows in the ingest envelope — usage events, an ops heartbeat every minute, alarms — into a
/// directory the monitor uploader tails. Never blocks the UI: one lock, one append per row,
/// every failure swallowed. No visitor data: ids, counters and durations only.
module CollectionKit.Explorer.Telemetry

open System
open System.IO
open System.Text.Json

type Kind =
    | Usage
    | Ops
    | Alarm

/// Readable rows: no escaping of "+" or accented letters (still valid JSON)
let private jsonOptions = JsonSerializerOptions(Encoder = Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping)

/// One producer ("instance" in the envelope) writing into `dir`.
type Writer(dir: string, instance: string) =
    let gate = obj ()
    let started = DateTime.UtcNow
    do (try Directory.CreateDirectory dir |> ignore with _ -> ())

    let fileFor (kind: Kind) =
        let day = DateTime.Now.ToString "yyyyMMdd"
        match kind with
        | Usage -> Path.Combine(dir, $"usage-{instance}-{day}.jsonl")
        | Ops -> Path.Combine(dir, $"telemetry-{instance}-{day}.jsonl")
        | Alarm -> Path.Combine(dir, $"alarms-{day}.jsonl")

    let kindName = function Usage -> "usage" | Ops -> "ops" | Alarm -> "alarm"

    member _.Instance = instance
    member _.Directory = dir
    member _.UptimeSeconds = int (DateTime.UtcNow - started).TotalSeconds

    /// Appends one envelope row. `data` values: strings, numbers, bools.
    member _.Write(kind: Kind, event: string, data: (string * obj) list) =
        try
            let row = Collections.Generic.Dictionary<string, obj>()
            row["schema"] <- 1
            row["ts"] <- DateTimeOffset.Now.ToString "yyyy-MM-dd'T'HH:mm:sszzz"
            row["instance"] <- instance
            row["kind"] <- kindName kind
            row["event"] <- event
            let payload = Collections.Generic.Dictionary<string, obj>()
            for (k, v) in data do payload[k] <- v
            row["data"] <- payload
            let line = JsonSerializer.Serialize(row, jsonOptions) + "\n"
            lock gate (fun () ->
                use stream = new FileStream(fileFor kind, FileMode.Append, FileAccess.Write, FileShare.ReadWrite)
                use writer = new StreamWriter(stream, Text.UTF8Encoding false)
                writer.Write line)
        with _ -> () // telemetry never takes the wall down

    member this.Event(event: string, data: (string * obj) list) = this.Write(Usage, event, data)
    member this.Heartbeat(data: (string * obj) list) = this.Write(Ops, "heartbeat", data)
    member this.Alarm(event: string, data: (string * obj) list) = this.Write(Alarm, event, data)

/// A writer that does nothing (telemetry off) keeps every call site unconditional.
let none = Writer(Path.Combine(Path.GetTempPath(), "collectionkit-telemetry-off"), "off")
