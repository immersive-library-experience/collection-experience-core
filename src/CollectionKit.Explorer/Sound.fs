namespace CollectionKit.Explorer

open System
open System.IO
open CollectionKit.Explorer.Theme

/// Sound through the glass (docs/beeldengeluid-human-joystick.md §3.7): short synthesised tones
/// for the moments the wall answers a visitor - a guide tile, a selection, the hand-over at the
/// glass. Meant for an exciter on the window pane, plays on whatever the machine has. No sample
/// files: every tone is a sine with a soft envelope and a quiet fifth, rendered once to a WAV
/// in memory and played with the plain Windows sound player. Volume 0 = silent.
module Sound =

    let private rate = 44100
    let private cache = Collections.Generic.Dictionary<struct (int * int * int * int), byte[]>()

    let private wav (samples: int16[]) =
        use ms = new MemoryStream()
        use w = new BinaryWriter(ms)
        let dataBytes = samples.Length * 2
        w.Write("RIFF"B); w.Write(36 + dataBytes); w.Write("WAVE"B)
        w.Write("fmt "B); w.Write(16); w.Write(1s); w.Write(1s); w.Write(rate); w.Write(rate * 2); w.Write(2s); w.Write(16s)
        w.Write("data"B); w.Write(dataBytes)
        for s in samples do w.Write s
        w.Flush()
        ms.ToArray()

    /// The bloob (the default): a soft drop - the pitch slides down from 1.9x to `hz` in the first
    /// 60 ms, a rounded envelope, a touch of second harmonic. Reads as "the wall answered", not as
    /// a note, so it never clashes with the music that may be playing
    let renderBloob (hz: float) (seconds: float) (volume: float) : byte[] =
        let n = int (float rate * max 0.05 seconds)
        let samples = Array.zeroCreate<int16> n
        let amp = 32000.0 * max 0.0 (min 1.0 volume)
        let mutable phase = 0.0
        for i in 0 .. n - 1 do
            let t = float i / float rate
            let f = hz * (1.0 + 0.9 * Math.Exp(-t / 0.06))
            phase <- phase + 2.0 * Math.PI * f / float rate
            let attack = min 1.0 (t / 0.006)
            let decay = Math.Exp(-t * 5.5 / max 0.08 seconds)
            let env = attack * decay
            let v = Math.Sin phase + 0.15 * Math.Sin(2.0 * phase)
            samples[i] <- int16 (amp * env * v / 1.15)
        wav samples

    /// the pitch for a year: 220 Hz for 1950, an octave per 35 years (2020 = 880 Hz)
    let pitchOfYear (year: int) = 220.0 * Math.Pow(2.0, float (year - 1950) / 35.0)

    /// a WAV (PCM 16 bit mono) of a tone: `hz`, `seconds` long, `volume` 0..1, with a 15 ms
    /// attack, an exponential decay and a fifth at a quarter of the amplitude
    let render (hz: float) (seconds: float) (volume: float) : byte[] =
        let n = int (float rate * max 0.02 seconds)
        let samples = Array.zeroCreate<int16> n
        let amp = 32000.0 * max 0.0 (min 1.0 volume)
        for i in 0 .. n - 1 do
            let t = float i / float rate
            let attack = min 1.0 (t / 0.015)
            let decay = Math.Exp(-t * 4.0 / max 0.05 seconds)
            let env = attack * decay
            let v = Math.Sin(2.0 * Math.PI * hz * t) + 0.25 * Math.Sin(2.0 * Math.PI * hz * 1.5 * t)
            samples[i] <- int16 (amp * env * v / 1.25)
        wav samples

    /// which voice: 0 = the low hum, 1 = the tones in the pitch of the year, 2 = the bloob (theme `soundStyle`)
    let private style () = max 0 (min 2 (int (Math.Round soundStyle)))

    let private wavFor (hz: float) (seconds: float) (volume: float) =
        let st = style ()
        let key = struct (int (Math.Round hz), int (seconds * 1000.0), int (volume * 100.0), st)
        match cache.TryGetValue key with
        | true, bytes -> bytes
        | _ ->
            let bytes = if st = 2 then renderBloob hz seconds volume else render hz seconds volume
            cache[key] <- bytes
            bytes

    let mutable private player: Media.SoundPlayer option = None

    /// plays a tone (asynchronously; a new tone replaces one still sounding). Silent at volume 0
    /// or when the machine has no sound device - the wall must never fail on a tone
    let play (hz: float) (seconds: float) (volume: float) =
        if volume > 0.001 then
            try
                let bytes = wavFor hz seconds volume
                let p = new Media.SoundPlayer(new MemoryStream(bytes))
                player |> Option.iter (fun old -> try old.Dispose() with _ -> ())
                player <- Some p
                p.Play()
            with _ -> ()

    /// a moment of the wall's own (guide tile, attract lift): only with soundAuto
    let tile (year: int option) (volume: float) =
        if soundAuto >= 0.5 then
            match style () with
            | 1 -> play (pitchOfYear (defaultArg year 1985)) 0.45 volume
            | 2 -> play 300.0 0.32 volume
            | _ -> play 110.0 0.5 volume
    /// a visitor's selection (a click, a dwell): the default voice is the low hum
    let select (year: int option) (volume: float) =
        match style () with
        | 1 -> play (pitchOfYear (defaultArg year 1985) * 1.5) 0.3 volume
        | 2 -> play 240.0 0.45 volume
        | _ -> play 110.0 0.7 volume
    /// the hand-over at the glass: only with soundAuto
    let arrive (volume: float) =
        if soundAuto >= 0.5 then
            match style () with
            | 1 -> play 110.0 0.7 volume
            | 2 -> play 150.0 0.6 volume
            | _ -> play 82.0 0.9 volume
