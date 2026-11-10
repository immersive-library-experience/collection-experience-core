module CollectionKit.Explorer.Density

open System
open CollectionKit.Core

/// How full the wall is. The albums are what the wall is about; the newspaper cards are context,
/// and 240 of them next to 200 covers made the covers the smallest thing on screen. So the cards
/// are ranked by how much they matter, and only the top share is shown: a little at the home
/// zoom, more as the visitor zooms in. Era markers ("movement") always show.
///
/// The share and the album scale live in theme.json under "layout" (Theme.fs), so that a styling
/// session can tune them by saving the file.

/// A bundle may say how much an item matters itself: field "belang", 0..1. Without it the rank
/// is read off what the item is and where it comes from.
let private ownWeight (item: CollectionItem) : float option =
    match item.Fields.TryGetValue "belang" with
    | true, text ->
        match Double.TryParse(text, Globalization.NumberStyles.Float, Globalization.CultureInfo.InvariantCulture) with
        | true, v -> Some(max 0.0 (min 1.0 v))
        | _ -> None
    | _ -> None

/// The national dailies, as Delpher names their publishers. Anything else with a Delpher source
/// is regional or a publisher name we do not know.
let private nationalPapers =
    [ "telegraaf"; "volkskrant"; "parool"; "trouw"; "algemeen dagblad"; "vrije volk"; "vrĳe volk"
      "nieuwe rotterdamse courant"; "nrc"; "algemeen handelsblad"; "de tijd"; "de tĳd"; "de waarheid"; "vaderland" ]

let private lower (s: string) = s.ToLowerInvariant()

/// Editorial event summaries carry an emoji tag ("🎶 Muziek"); Delpher event articles carry the
/// event's key ("watersnood", "live aid"); the per-album Delpher clippings carry "muziek" or none.
let private isEmojiTag (tag: string) = tag.Length > 0 && (Char.IsSurrogate(tag, 0) || int tag[0] > 0x2000)

/// 0..1: how much a newspaper card matters on the wall. Ties are broken by a stable hash of the
/// id, so the same cards show every time.
let newsWeight (item: CollectionItem) : float =
    match ownWeight item with
    | Some w -> w
    | None ->
        let source = lower (match item.Fields.TryGetValue "bron" with | true, s -> s | _ -> "")
        let tag = match item.Fields.TryGetValue "tag" with | true, t -> t.Trim() | _ -> ""
        let linksAlbum = item.Links |> Seq.exists (fun l -> l.TargetId.StartsWith "album:")
        let national = nationalPapers |> List.exists (fun p -> source.Contains p)

        let base_ =
            if source.Contains "publieke gebeurtenis" then 0.95      // the big public events
            elif tag <> "" && not (isEmojiTag tag) && lower tag <> "muziek" then 0.85 // an event quoted from Delpher
            elif source.Contains "redactionele samenvatting" then 0.75 // music history, editorial
            elif national then 0.55
            elif source.Contains "delpher" then 0.30
            else 0.40

        let bonus = (if linksAlbum then 0.05 else 0.0) + (if national && base_ >= 0.85 then 0.04 else 0.0)
        // a stable tiebreaker well below every step above
        let hash = item.Id |> Seq.fold (fun h c -> (h * 31 + int c) &&& 0x7fffffff) 17
        min 1.0 (base_ + bonus + float (hash % 1000) / 100000.0)

/// The share of the newspaper cards to show at this zoom: `homeShare` at the home zoom and
/// below, rising to `zoomedShare` at `zoomForAll` times the home zoom (in log-zoom, so each
/// doubling adds the same). Nothing above `zoomedShare`: the rest is parked.
/// how much of the news the thinning would hide is shown anyway, 0..1: the host raises it while
/// someone stands near the wall (detail with the distance, docs/beeldengeluid-human-joystick.md)
let mutable detailBoost = 0.0

let shareAt (homeShare: float) (zoomedShare: float) (zoomForAll: float) (zoomRatio: float) : float =
    let lo, hi = min homeShare zoomedShare, max homeShare zoomedShare
    if zoomRatio <= 1.0 || zoomForAll <= 1.0 then lo
    else
        let t = min 1.0 (log zoomRatio / log zoomForAll)
        lo + (hi - lo) * t

/// The decade an item belongs to, for balancing: the top share of EVERY decade shows, so a wall
/// whose big events cluster after 1988 still has cards in the fifties and sixties.
let private decadeOf (item: CollectionItem) = if item.Date.HasValue then item.Date.Value.Year / 10 else -1

/// For every item: its place among the newspaper cards of its decade, 0 = matters least … 1 =
/// matters most; items that are not cards get 1 (always shown). Of the articles that quote the
/// same event (same "tag"), only the best keeps its weight: one card per event on the wall, the
/// rest of the clippings are for the zoom. Computed once per bundle.
let quantiles (items: Collections.Generic.IReadOnlyList<CollectionItem>) : float[] =
    let result = Array.create items.Count 1.0
    let news = [| for i in 0 .. items.Count - 1 do if items[i].Kind = "news" then i |]
    let weight = Collections.Generic.Dictionary<int, float>()
    for i in news do weight[i] <- newsWeight items[i]

    // the second and third clipping of one event step down below the editorial cards
    news
    |> Array.groupBy (fun i -> match items[i].Fields.TryGetValue "tag" with | true, t when t.Trim() <> "" -> t.Trim().ToLowerInvariant() | _ -> "#" + items[i].Id)
    |> Array.iter (fun (_, group) ->
        group
        |> Array.sortByDescending (fun i -> weight[i])
        |> Array.iteri (fun rank i -> if rank > 0 then weight[i] <- weight[i] - 0.25))

    news
    |> Array.groupBy (fun i -> decadeOf items[i])
    |> Array.iter (fun (_, group) ->
        let ranked = group |> Array.sortBy (fun i -> weight[i])
        ranked |> Array.iteri (fun rank i -> result[i] <- (if ranked.Length = 1 then 1.0 else float rank / float (ranked.Length - 1))))

    result

/// Is item `i` on the wall at this zoom? A card is, when its place among the cards falls in the
/// top `share`; everything else always is.
let shown (quantile: float[]) (share: float) (i: int) : bool =
    i >= quantile.Length || quantile[i] >= 1.0 - share

/// 0..1: how much an album matters when the wall is thinned (albumShare): the bundle's "belang"
/// when it says so, else a story to tell and context around it, with the same stable tiebreak
let albumWeight (item: CollectionItem) : float =
    match ownWeight item with
    | Some w -> w
    | None ->
        let story = min 1.0 (float (if isNull item.Summary then 0 else item.Summary.Length) / 240.0)
        let hash = item.Id |> Seq.fold (fun h c -> (h * 31 + int c) &&& 0x7fffffff) 17
        min 1.0 (0.4 + 0.35 * story + (if item.Links.Count > 0 then 0.1 else 0.0) + float (hash % 1000) / 100000.0)

/// the big public events among the cards (the editorial summaries and the Delpher articles that
/// quote an event), as against music news and the clippings around an album
let isEvent (item: CollectionItem) : bool =
    let source = lower (match item.Fields.TryGetValue "bron" with | true, s -> s | _ -> "")
    let tag = match item.Fields.TryGetValue "tag" with | true, t -> t.Trim() | _ -> ""
    source.Contains "publieke gebeurtenis" || (tag <> "" && not (isEmojiTag tag) && lower tag <> "muziek")

/// For every item: its place among the albums of its decade, 0 = matters least … 1 = most;
/// anything that is not an album gets 1. Computed once per bundle, like `quantiles`.
let albumQuantiles (items: Collections.Generic.IReadOnlyList<CollectionItem>) : float[] =
    let result = Array.create items.Count 1.0
    let albums = [| for i in 0 .. items.Count - 1 do if items[i].Kind = "album" then i |]
    albums
    |> Array.groupBy (fun i -> decadeOf items[i])
    |> Array.iter (fun (_, group) ->
        let ranked = group |> Array.sortBy (fun i -> albumWeight items[i])
        ranked |> Array.iteri (fun rank i -> result[i] <- (if ranked.Length = 1 then 1.0 else float rank / float (ranked.Length - 1))))
    result

/// Is item `i` on the wall with these settings? A card by its rank among the cards and the
/// events toggle, an album by its rank among the albums, an era marker by its toggle; anything
/// else always.
let shownWith (items: Collections.Generic.IReadOnlyList<CollectionItem>) (newsQuantile: float[]) (albumQuantile: float[])
              (newsShare: float) (albumShare: float) (events: bool) (movements: bool) (i: int) : bool =
    if i >= items.Count then true
    else
        match items[i].Kind with
        | "news" -> (events || not (isEvent items[i])) && (i >= newsQuantile.Length || newsQuantile[i] >= 1.0 - newsShare)
        | "album" -> i >= albumQuantile.Length || albumQuantile[i] >= 1.0 - albumShare
        | "movement" -> movements
        | _ -> true
