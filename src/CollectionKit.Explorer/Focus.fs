namespace CollectionKit.Explorer

/// The focus line: the wall answers where a visitor stands, before anything is touched.
/// Field research on public displays (docs/beeldengeluid-gebaren-onderzoek.md) says passers-by
/// discover two things without instruction: that where they stand controls something, and that
/// standing still is rewarded. So the work hanging in front of the visitor lights up while they
/// walk, and gets its caption once they stand still. Pure functions; the form does the drawing.
module Focus =

    /// A work on screen: its index and screen rectangle (centre and size, logical pixels).
    type Candidate =
        { Index: int
          CenterX: float32
          CenterY: float32
          Width: float32
          Height: float32 }

    /// Works smaller than this are background, not something to point out
    let minHeight = 44f

    /// How much better another work must score before the line lets go of the one it holds:
    /// a radar position wobbles and the view leans, and a caption that keeps changing is unreadable
    let stickiness = 0.35f

    /// The work that hangs in front of a visitor whose place along the window maps to screen x
    /// `lineX`: near the line first, then rather large and near the middle height than small and
    /// at an edge; the work already held (`current`) stays unless another is clearly better.
    /// None when nothing worth pointing out hangs within reach of the line.
    let pick (current: int option) (lineX: float32) (viewW: float32) (viewH: float32) (candidates: Candidate seq) : int option =
        let reach = viewW * 0.11f
        candidates
        |> Seq.filter (fun c ->
            c.Height >= minHeight
            && c.CenterY > viewH * 0.08f && c.CenterY < viewH * 0.92f
            && abs (c.CenterX - lineX) <= max reach (c.Width / 2f))
        |> Seq.map (fun c ->
            let dx = abs (c.CenterX - lineX) / reach
            let dy = abs (c.CenterY - viewH * 0.5f) / viewH
            let size = min 1f (c.Height / (viewH * 0.4f))
            let held = if current = Some c.Index then stickiness else 0f
            c.Index, dx + 0.6f * dy - 0.45f * size - held)
        |> Seq.sortBy snd
        |> Seq.tryHead
        |> Option.map fst

    /// Standing still: the place along the window (0..1) has stayed within `tolerance` of where
    /// the visitor came to rest. Radar positions jitter, so the anchor only moves when they leave it.
    type Still =
        { Anchor: float32
          Since: float }

    let tolerance = 0.045f

    let start (now: float) (lateral: float32) = { Anchor = lateral; Since = now }

    let step (now: float) (lateral: float32) (still: Still) : Still =
        if abs (lateral - still.Anchor) <= tolerance then still
        else { Anchor = lateral; Since = now }

    /// Seconds the visitor has been standing at the anchor
    let heldFor (now: float) (still: Still) = now - still.Since

    /// Greedy wrap into at most `maxLines` lines of at most `maxWidth` (as measured by `measure`);
    /// what does not fit ends in an ellipsis.
    let wrap (measure: string -> float32) (maxWidth: float32) (maxLines: int) (text: string) : string list =
        let words = text.Split([| ' ' |], System.StringSplitOptions.RemoveEmptyEntries) |> List.ofArray
        let rec fill (lines: string list) (current: string) (rest: string list) =
            match rest with
            | [] -> List.rev (if current = "" then lines else current :: lines)
            | word :: tail ->
                let candidate = if current = "" then word else current + " " + word
                if measure candidate <= maxWidth || current = "" then fill lines candidate tail
                elif List.length lines + 1 >= maxLines then
                    // last allowed line is full: close it with an ellipsis
                    let mutable last = current
                    while last.Length > 1 && measure (last + "…") > maxWidth do
                        last <- last.Substring(0, last.Length - 1)
                    List.rev ((last.TrimEnd() + "…") :: lines)
                else fill (current :: lines) word tail
        fill [] "" words
