module SoundTests

open System
open Xunit
open CollectionKit.Explorer

[<Fact>]
let ``a tone renders as a PCM 16 bit mono WAV of the right length`` () =
    let bytes = Sound.render 440.0 0.2 0.5
    Assert.Equal("RIFF", Text.Encoding.ASCII.GetString(bytes, 0, 4))
    Assert.Equal("WAVE", Text.Encoding.ASCII.GetString(bytes, 8, 4))
    let samples = int (44100.0 * 0.2)
    Assert.Equal(44 + samples * 2, bytes.Length)
    // the envelope: quiet at the very start, loud early, quiet at the end
    let sample k = BitConverter.ToInt16(bytes, 44 + k * 2)
    let peak = seq { 0 .. samples - 1 } |> Seq.map (fun k -> abs (int (sample k))) |> Seq.max
    Assert.True(peak > 8000 && peak < 32001, $"peak {peak}")
    Assert.True(abs (int (sample (samples - 1))) < 400)

[<Fact>]
let ``the pitch follows the year, an octave per 35 years from 220 Hz in 1950`` () =
    Assert.Equal(220.0, Sound.pitchOfYear 1950, 6)
    Assert.Equal(440.0, Sound.pitchOfYear 1985, 6)
    Assert.Equal(880.0, Sound.pitchOfYear 2020, 6)

[<Fact>]
let ``the bloob slides down in pitch: more zero crossings in its first 40 ms than in its last`` () =
    let bytes = Sound.renderBloob 300.0 0.4 0.5
    let samples = (bytes.Length - 44) / 2
    let sample k = int (BitConverter.ToInt16(bytes, 44 + k * 2))
    let crossings a b = seq { a .. b - 2 } |> Seq.filter (fun k -> (sample k < 0) <> (sample (k + 1) < 0)) |> Seq.length
    let window = 44100 * 40 / 1000
    Assert.True(crossings 0 window > crossings (samples - window) samples, "the pitch should fall")
    Assert.Equal("RIFF", Text.Encoding.ASCII.GetString(bytes, 0, 4))

[<Fact>]
let ``volume zero plays nothing and never throws`` () =
    Sound.play 440.0 0.1 0.0
    Sound.tile (Some 1969) 0.0
    Sound.arrive 0.0
