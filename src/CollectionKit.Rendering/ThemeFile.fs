/// Edits a theme.json in place, one value at a time, without touching anything else: the
/// comments, the order, the formatting and the trailing commas a hand-edited file carries. The
/// styling room writes through here and the wall picks the change up through its file watcher,
/// so the file stays the single source of the styling and stays readable by hand.
module CollectionKit.Explorer.ThemeFile

open System
open System.IO

/// a `"key": value` pair as the scanner found it
type Entry = { Key: string; Depth: int; Section: string; ValueStart: int; ValueEnd: int }

let private isWs (c: char) = Char.IsWhiteSpace c

/// end (exclusive) of the string that opens at `i`
let private stringEnd (text: string) (i: int) =
    let n = text.Length
    let mutable j = i + 1
    while j < n && text[j] <> '"' do
        if text[j] = '\\' then j <- j + 1
        j <- j + 1
    min n (j + 1)

/// end (exclusive) of a comment that opens at `i`, or `i` when there is none
let private commentEnd (text: string) (i: int) =
    let n = text.Length
    if i + 1 < n && text[i] = '/' && text[i + 1] = '/' then
        let mutable j = i + 2
        while j < n && text[j] <> '\n' do j <- j + 1
        j
    elif i + 1 < n && text[i] = '/' && text[i + 1] = '*' then
        let mutable j = i + 2
        while j + 1 < n && not (text[j] = '*' && text[j + 1] = '/') do j <- j + 1
        min n (j + 2)
    else i

/// end (exclusive) of the value that starts at `i`: a string, a bracketed array or object
/// (strings and comments inside honoured), or a bare number or literal
let private valueEnd (text: string) (i: int) =
    let n = text.Length
    let c = text[i]
    if c = '"' then stringEnd text i
    elif c = '[' || c = '{' then
        let mutable depth = 0
        let mutable j = i
        let mutable fin = false
        while j < n && not fin do
            let ch = text[j]
            if ch = '"' then j <- stringEnd text j
            elif ch = '/' && commentEnd text j > j then j <- commentEnd text j
            else
                if ch = '[' || ch = '{' then depth <- depth + 1
                elif ch = ']' || ch = '}' then
                    depth <- depth - 1
                    if depth = 0 then fin <- true
                j <- j + 1
        j
    else
        let mutable j = i
        while j < n && not (text[j] = ',' || text[j] = '}' || text[j] = ']' || isWs text[j] || commentEnd text j > j) do
            j <- j + 1
        j

/// Every `"key": value` pair in the text with its depth (1 = a top-level section, 2 = an entry
/// of a section) and the section it sits in. Comments and strings are stepped over.
let entries (text: string) : Entry list =
    let n = text.Length
    let found = ResizeArray<Entry>()
    let mutable i = 0
    let mutable depth = 0
    let mutable section = ""
    while i < n do
        let c = text[i]
        if c = '"' then
            let close = stringEnd text i
            let key = text.Substring(i + 1, max 0 (close - i - 2))
            // a key when a colon follows (past whitespace and comments)
            let mutable j = close
            let mutable moved = true
            while moved do
                moved <- false
                while j < n && isWs text[j] do j <- j + 1; moved <- true
                let after = commentEnd text j
                if after > j then j <- after; moved <- true
            if j < n && text[j] = ':' then
                let mutable v = j + 1
                let mutable moved = true
                while moved do
                    moved <- false
                    while v < n && isWs text[v] do v <- v + 1; moved <- true
                    let after = commentEnd text v
                    if after > v then v <- after; moved <- true
                let entryDepth = depth // braces open around us: 1 = a section, 2 = an entry of one
                if entryDepth = 1 then section <- key
                found.Add { Key = key; Depth = entryDepth; Section = (if entryDepth = 1 then "" else section); ValueStart = v; ValueEnd = (if v < n then valueEnd text v else v) }
                i <- j + 1 // scan on into the value, so nested entries are found too
            else i <- close
        elif c = '/' && commentEnd text i > i then i <- commentEnd text i
        else
            if c = '{' || c = '[' then depth <- depth + 1
            elif c = '}' || c = ']' then depth <- depth - 1
            i <- i + 1
    List.ofSeq found

/// A number the way the file writes them: up to four decimals, no trailing zeros, a dot
let formatNumber (v: float) =
    let s = Math.Round(v, 4).ToString("0.####", Globalization.CultureInfo.InvariantCulture)
    if s = "-0" then "0" else s

/// `text` with `section.key` set to `value` (the value as it should appear in the file: a
/// number, or a string with its quotes). An existing entry keeps its place and its comment; a
/// new one goes in as the first entry of the section; a missing section is added to the root.
let setValue (text: string) (section: string) (key: string) (value: string) : string =
    let all = entries text
    match all |> List.tryFind (fun e -> e.Depth = 2 && e.Section = section && e.Key = key) with
    | Some e -> text.Substring(0, e.ValueStart) + value + text.Substring e.ValueEnd
    | None ->
        let newline = if text.Contains "\r\n" then "\r\n" else "\n"
        match all |> List.tryFind (fun e -> e.Depth = 1 && e.Key = section && e.ValueStart < text.Length && text[e.ValueStart] = '{') with
        | Some s ->
            let brace = s.ValueStart
            text.Substring(0, brace + 1) + newline + "    \"" + key + "\": " + value + "," + text.Substring(brace + 1)
        | None ->
            let close = text.LastIndexOf '}'
            if close < 0 then text
            else
                // a comma after the previous entry unless the root is empty or already ends in one
                let mutable k = close - 1
                while k >= 0 && (isWs text[k]) do k <- k - 1
                let comma = if k >= 0 && (text[k] = ',' || text[k] = '{') then "" else ","
                text.Substring(0, close) + comma + newline + "  \"" + section + "\": {" + newline + "    \"" + key + "\": " + value + newline + "  }" + newline + text.Substring close

/// Rewrites one value in the theme file on disk (UTF-8, the file's own line endings kept)
let writeValue (path: string) (section: string) (key: string) (value: string) =
    let text = File.ReadAllText path
    let updated = setValue text section key value
    if updated <> text then File.WriteAllText(path, updated, Text.UTF8Encoding false)
