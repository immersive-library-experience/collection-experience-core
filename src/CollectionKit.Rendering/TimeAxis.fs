module CollectionKit.Explorer.TimeAxis

open System
open System.Globalization

/// The time axis of a time-pinned wall: world x as a function of the year.
///
/// The renderer reads the axis off the wall itself. Unless the stream model bends it (Streams.fs),
/// that was ONE straight line, x = a + b·year, by least squares through the dated items (`fit`).
/// A wall of the Tijdbeeld importer may run its axis in pieces instead (Woord & beeld: 5 units a
/// year from 950 and 14 from 1500, because the Middle Ages have few works to show), and one
/// straight line through such a wall puts a decade marker years away from the works of that
/// decade.
///
/// Such a bundle states its axis: the importer writes it on every item (field "tijdas", `parse`)
/// in the form the theme gives it to the web page and the importer. A bundle without that field
/// still gives every dated item its true-year x (field "x_jaar") and every period band the x of
/// its first year, and the pieces are read back from those points (`pieces`): the runs of years
/// that lie on one line, and the bend where the lines of two runs cross - which is where the axis
/// bends even when nothing hangs there (Woord & beeld has nothing between 1477 and 1511, and its
/// lines cross at 1500). A piece shows its line by two years of its own. Of a piece with one year,
/// or none, nothing says where it begins: there the axis runs straight from year to year.

/// x = a + b·year by least squares through (year, x) points: the straight axis, as every
/// time-pinned wall has had it
let fit (pts: (float * float)[]) : float * float =
    let n = float pts.Length
    let years = pts |> Array.sumBy fst
    let xs = pts |> Array.sumBy snd
    let yearsSquared = pts |> Array.sumBy (fun (year, _) -> year * year)
    let yearsTimesX = pts |> Array.sumBy (fun (year, x) -> year * x)
    let b = (n * yearsTimesX - years * xs) / (n * yearsSquared - years * years)
    let a = (xs - b * years) / n
    a, b

/// Whether a line describes these points: each within one layout unit of it. x_jaar is written in
/// whole units, so a point is at most half a unit from its true place and a line fitted through
/// such points at most as much again
let private onLine ((a, b): float * float) (pts: (float * float)[]) =
    pts |> Array.forall (fun (year, x) -> abs (x - (a + b * year)) <= 1.0)

/// An axis in straight pieces, as a theme states it (AS in the theme file, "tijdas" in the
/// bundle): the x where the first piece begins, and per piece the year it begins and its units a
/// year. Before the first piece the first one runs on, and the last one runs on after its start.
type Pieces =
    { /// world x of the year the first piece begins
      X0: float
      /// the year each piece begins, rising
      From: float[]
      /// world units a year in each piece: all of one sign, never 0 (an axis runs one way)
      PerYear: float[] }

/// world x of a year: the sum of the web page and the importer (X in template.html and in
/// CollectionKit.Import.Tijdbeeld), term for term, so a decade lands where they hang its year
let xOf (axis: Pieces) (year: float) : float =
    let mutable x = axis.X0 + min 0.0 (year - axis.From[0]) * axis.PerYear[0]
    for k in 0 .. axis.From.Length - 1 do
        if year > axis.From[k] then
            let until = if k + 1 < axis.From.Length then axis.From[k + 1] else infinity
            x <- x + (min year until - axis.From[k]) * axis.PerYear[k]
    x

/// the piece a year lies in: the last one that begins at or before it, else the first
let private pieceOf (axis: Pieces) (year: float) =
    let mutable k = 0
    while k + 1 < axis.From.Length && year >= axis.From[k + 1] do k <- k + 1
    k

/// world units per year at a year; a bend belongs to the piece that begins there
let unitsPerYear (axis: Pieces) (year: float) : float = axis.PerYear[pieceOf axis year]

/// the year at a world x: the inverse of xOf
let yearAt (axis: Pieces) (x: float) : float =
    // the last piece whose first year lies at or before x along the axis (which may run leftwards)
    let along = float (sign axis.PerYear[0])
    let mutable k = 0
    while k + 1 < axis.From.Length && along * (x - xOf axis axis.From[k + 1]) >= 0.0 do k <- k + 1
    axis.From[k] + (x - xOf axis axis.From[k]) / axis.PerYear[k]

/// The axis a bundle states in its field "tijdas": X0, then per piece the year it begins and its
/// units a year - "120|950:5|1500:14", numbers in invariant culture as the Tijdbeeld importer
/// writes them (whole years, "0.###" for the rest). Strict: a value that is not exactly that, or
/// that is no axis (pieces that do not begin in rising years, a piece without units), is refused
/// with the reason, and the wall goes on as if the field were not there.
let parse (text: string) : Result<Pieces, string> =
    // a sign, digits and a decimal point: no exponent, no thousands, no comma for a point
    let number (s: string) =
        match Double.TryParse(s, NumberStyles.AllowLeadingSign ||| NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture) with
        | true, v when Double.IsFinite v -> Some v
        | _ -> None
    let wholeYear (s: string) =
        match Int32.TryParse(s, NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture) with
        | true, year -> Some(float year)
        | _ -> None
    if String.IsNullOrEmpty text then Error "empty"
    else
        let parts = text.Split '|'
        let piece (part: string) =
            match part.Split ':' with
            | [| from; perYear |] ->
                match wholeYear from, number perYear with
                | Some from, Some perYear -> Some(from, perYear)
                | _ -> None
            | _ -> None
        match number parts[0] with
        | None -> Error $"X0 '{parts[0]}' is not a number"
        | Some _ when parts.Length < 2 -> Error "no pieces"
        | Some x0 ->
            let pieces = parts[1..] |> Array.map piece
            match pieces |> Array.tryFindIndex Option.isNone with
            | Some k -> Error $"'{parts[k + 1]}' is not year:units"
            | None ->
                let from = pieces |> Array.map (fun p -> fst p.Value)
                let perYear = pieces |> Array.map (fun p -> snd p.Value)
                if perYear |> Array.exists (fun p -> p <= 0.0) then Error "a piece without units a year"
                elif from |> Array.pairwise |> Array.exists (fun (a, b) -> b <= a) then Error "the pieces do not begin in rising years"
                else Ok { X0 = x0; From = from; PerYear = perYear }

/// The axis through the true-year points (year, x) of a wall, when one straight line does not
/// describe them. None = it does (the fit through these points is the axis, as it always was),
/// or the points are no axis at all: one that turns back, or fewer than three years.
let pieces (pts: (float * float)[]) : Pieces option =
    // one knot a year: the items of a year share its x
    let knots =
        pts
        |> Array.groupBy fst
        |> Array.map (fun (year, ofYear) -> year, Array.averageBy snd ofYear)
        |> Array.sortBy fst
    if knots.Length < 3 || onLine (fit pts) knots then None
    else
        // The runs of years: the fewest that each lie on one line, and of those the split with the
        // least misfit. (Taking each run as long as it gets from the first year on is not the same:
        // where two pieces differ little, the first year past the bend still fits the run before it,
        // and the next piece is left a year short to show its line by.)
        let n = knots.Length
        // knots i..j as a run: its line and its misfit, when one line describes them
        let run (i: int) (j: int) =
            if i = j then Some(None, 0.0) // a year by itself has no line: the axis passes through it
            else
                let part = knots[i..j]
                let a, b = fit part
                if onLine (a, b) part then Some(Some(a, b), part |> Array.sumBy (fun (year, x) -> (x - (a + b * year)) * (x - (a + b * year))))
                else None
        // best[j]: the best split of the first j knots, as (runs, misfit, first knot of its last run)
        let best = Array.create (n + 1) (Int32.MaxValue, infinity, 0)
        best[0] <- (0, 0.0, 0)
        for j in 1..n do
            let mutable i = j - 1
            let mutable fits = true
            while fits && i >= 0 do
                match run i (j - 1) with
                | Some(_, misfit) ->
                    let runsBefore, misfitBefore, _ = best[i]
                    let runsNow, misfitNow, _ = best[j]
                    // the misfit to a millionth: what an exact fit leaves is rounding, not a preference
                    let total = Math.Round(misfitBefore + misfit, 6)
                    if (runsBefore + 1, total) < (runsNow, misfitNow) then best[j] <- (runsBefore + 1, total, i)
                    i <- i - 1
                | None -> fits <- false // a run that does not fit will not fit by starting earlier
        let runs =
            let rec back (j: int) (found: (int * int) list) =
                if j = 0 then found
                else
                    let _, _, i = best[j]
                    back i ((i, j - 1) :: found)
            back n [] |> Array.ofList
        let lines = runs |> Array.map (fun (first, last) -> run first last |> Option.bind fst)
        let onRun (r: int) (k: int) =
            match lines[r] with
            | Some(a, b) -> fst knots[k], a + b * fst knots[k]
            | None -> knots[k]
        // where run r and the next one meet: the year their lines cross, when that lies between the two
        let bend (r: int) =
            match lines[r], lines[r + 1] with
            | Some(a1, b1), Some(a2, b2) when b1 <> b2 ->
                let year = (a2 - a1) / (b1 - b2)
                if year >= fst knots[snd runs[r]] && year <= fst knots[fst runs[r + 1]] then Some(year, a1 + b1 * year) else None
            | _ -> None
        // the knots of the axis: the first year, every bend, the last year
        let nodes = ResizeArray<float * float>()
        for r in 0 .. runs.Length - 1 do
            let first, last = runs[r]
            if r = 0 || (bend (r - 1)).IsNone then nodes.Add(onRun r first)
            // lines that do not cross between their runs are joined end to end
            match (if r < runs.Length - 1 then bend r else None) with
            | Some crossing -> nodes.Add crossing
            | None -> if last > first then nodes.Add(onRun r last)
        // a piece from every knot but the last, which only ends the last piece
        let years = nodes |> Seq.map fst |> Array.ofSeq
        let xs = nodes |> Seq.map snd |> Array.ofSeq
        let perYear = Array.init (years.Length - 1) (fun k -> (xs[k + 1] - xs[k]) / (years[k + 1] - years[k]))
        // an axis runs one way: a later year is further along, all the way
        let oneWay =
            perYear.Length > 0
            && years |> Array.pairwise |> Array.forall (fun (a, b) -> b > a)
            && perYear |> Array.forall (fun p -> Double.IsFinite p && p <> 0.0 && sign p = sign perYear[0])
        if oneWay then Some { X0 = xs[0]; From = years[.. years.Length - 2]; PerYear = perYear } else None

/// The decades a wall marks, the first and the last: from the decade before its first dated item
/// to the decade after its last one, so the markers never end mid-screen; and on to the ends of
/// the period bands where the wall begins before its first item or goes on after its last
/// (`bandYears`: the first and the last year of every band, empty on a wall without bands)
let decades (firstYear: float) (lastYear: float) (bandYears: float[]) : int * int =
    let first = int (floor (firstYear / 10.0)) * 10 - 10
    let last = int (ceil (lastYear / 10.0)) * 10 + 10
    let bandsFrom = int (floor (Array.fold min firstYear bandYears / 10.0)) * 10
    let bandsTo = int (ceil (Array.fold max lastYear bandYears / 10.0)) * 10
    min first bandsFrom, max last bandsTo
