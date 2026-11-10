module CollectionKit.Explorer.NetworkAnimation

open CollectionKit.Core
open CollectionKit.Explorer.Scene

/// The accurate second stage of similarity at scale, and the original installation's signature
/// look in one: the network cloud opens on the rank-based sunflower arrangement, then — when an
/// animated layout provider (the Sammon plugin) is available — the ≤300-work subset animates
/// live into its true pairwise-distance arrangement. Exact cosine on a 300-work subset is
/// trivial no matter how large the collection is; the global bake never needs an n² matrix.

/// Sammon has free rigid-motion degrees of freedom, and its sequential per-axis updates put a
/// slow, steady spin on the whole cloud while it converges — visitors watched the collection
/// turn anticlockwise. Kabsch-style 2D alignment: find the rotation that best maps the current
/// positions onto the reference (both centred), rotate back, and put the centroid where the
/// reference's centroid is. The animation then only shows RELATIVE motion — items finding
/// their distances — never a spinning or drifting frame.
let derotate (reference: float32[][]) (positions: float32[][]) =
    let n = min reference.Length positions.Length
    if n > 1 then
        let mutable refX = 0f
        let mutable refY = 0f
        let mutable curX = 0f
        let mutable curY = 0f
        for i in 0 .. n - 1 do
            refX <- refX + reference[i][0]
            refY <- refY + reference[i][1]
            curX <- curX + positions[i][0]
            curY <- curY + positions[i][1]
        let count = float32 n
        refX <- refX / count
        refY <- refY / count
        curX <- curX / count
        curY <- curY / count

        let mutable cross = 0.0 // Σ ref × cur   (sin component)
        let mutable dot = 0.0   // Σ ref · cur   (cos component)
        for i in 0 .. n - 1 do
            let rx, ry = float (reference[i][0] - refX), float (reference[i][1] - refY)
            let px, py = float (positions[i][0] - curX), float (positions[i][1] - curY)
            cross <- cross + (rx * py - ry * px)
            dot <- dot + (rx * px + ry * py)
        let theta = atan2 cross dot // rotation FROM reference TO current
        let cos = float32 (cos -theta)
        let sin = float32 (sin -theta)
        for i in 0 .. n - 1 do
            let px, py = positions[i][0] - curX, positions[i][1] - curY
            positions[i][0] <- refX + cos * px - sin * py
            positions[i][1] <- refY + sin * px + cos * py

/// Builds a steppable session for the neighbourhood of `item`, initialised from the current
/// network layout. Returns (session, subset, networkLayout, reference) — stepping the session
/// and calling writeBack animates the on-screen cloud. None = no animated provider plugged in
/// or no vectors in the bundle.
let sessionFor (registry: ProviderRegistry) (scene: Scene) (layoutName: string) (item: int) =
    match scene.Bundle.Vectors with
    | null -> None
    | vectors ->
        registry.Names<ILayoutProvider>()
        |> Seq.tryPick (fun name ->
            match registry.Get<ILayoutProvider> name with
            | :? IAnimatedLayoutProvider as animated -> Some animated
            | _ -> None)
        |> Option.map (fun provider ->
            let subset = Array.append [| item |] (relatedOf scene item)
            let count = subset.Length
            // Exact distances on the subset (same near-duplicate snap as the cosine provider)
            let distances = Array.init count (fun _ -> Array.zeroCreate<float32> count)
            for a in 0 .. count - 1 do
                let va = vectors[subset[a]]
                for b in a + 1 .. count - 1 do
                    let vb = vectors[subset[b]]
                    let mutable dot = 0f
                    for k in 0 .. va.Length - 1 do
                        dot <- dot + va[k] * vb[k]
                    let d = if 1f - dot < 1e-4f then 0f else 1f - dot
                    distances[a][b] <- d
                    distances[b][a] <- d
            // Rank-normalise like the global landmark-Sammon map (docs/layout-choices.md):
            // e5 distances bunch in a narrow band, and ordinal spreading both articulates the
            // subset's structure and keeps the tapped work among its closest kin instead of
            // letting the band's floor push it to the rim
            CollectionKit.Processing.LandmarkLayout.RankNormalize distances

            let network = networkPositionsFor scene layoutName item
            let initial = subset |> Array.map (fun i -> [| network[i][0]; network[i][1] |])

            // Sammon matches ABSOLUTE distances. Raw cosine targets (≤ ~0.35) would collapse
            // the subset to a dot inside a camera fitted to the sunflower opening — scale the
            // targets so their mean equals the current mean pairwise screen-space distance,
            // and the animation rearranges within the visitor's view instead of imploding.
            let mutable targetSum = 0.0
            let mutable targetCount = 0
            let mutable currentSum = 0.0
            for a in 0 .. count - 1 do
                for b in a + 1 .. count - 1 do
                    if distances[a][b] > 0f then
                        targetSum <- targetSum + float (distances[a][b])
                        targetCount <- targetCount + 1
                    let dx = float (initial[a][0] - initial[b][0])
                    let dy = float (initial[a][1] - initial[b][1])
                    currentSum <- currentSum + sqrt (dx * dx + dy * dy)
            if targetCount > 0 && targetSum > 0.0 then
                let pairs = float (count * (count - 1) / 2)
                let scale = float32 ((currentSum / pairs) / (targetSum / float targetCount))
                for a in 0 .. count - 1 do
                    for b in 0 .. count - 1 do
                        distances[a][b] <- distances[a][b] * scale

            let session = provider.StartSession(LayoutInput(Distances = distances), initial)
            // Alignment reference = the sunflower start (deep copy — `initial` rows are read
            // by the session)
            let reference = initial |> Array.map Array.copy
            session, subset, network, reference)

/// Aligns the session's current positions with the sunflower reference (derotate: kills the
/// spin AND anchors the centroid — Sammon output is rigid-motion-invariant; anchoring the
/// focus work itself would swing the mass off screen whenever it honestly belongs at the edge
/// of its own neighbourhood) and copies them into the network layout's subset rows (which
/// networkPositionsFor allocates fresh, so nothing global is touched).
let writeBack (session: ILayoutSession) (subset: int[]) (network: float32[][])
              (reference: float32[][]) =
    let positions = session.Positions
    derotate reference positions
    for s in 0 .. subset.Length - 1 do
        network[subset[s]][0] <- positions[s][0]
        network[subset[s]][1] <- positions[s][1]
