namespace CollectionKit.Lidar

open System
open System.IO
open System.Text.Json
open System.Text.Json.Nodes

/// What returns by itself on or right beside a surface: the foot of a monitor 25 mm under the
/// picture, the cap of a mullion, a cable. The hands-off phase of a tap calibration measures it
/// anyway; the cells it found are kept beside lidar.json and left out of the touch pipeline from
/// then on, so such a thing is not a finger every time its returns wander onto the picture.
/// Deliberately not learnt on the fly: a mask that grows by itself hides a sensor that slowly sags
/// into the glass. It is made when somebody stands there and says "hands off", it is drawn in the
/// live view, and a new calibration replaces it.
type SurfaceMask =
    { CellMm: float
      /// cell = floor(x / CellMm), floor(y / CellMm) in plane millimetres, neighbours included
      Cells: Set<int * int>
      Learnt: string }

module Masks =
    let cellOf (cellMm: float) (x: float) (y: float) = int (Math.Floor(x / cellMm)), int (Math.Floor(y / cellMm))

    let covers (mask: SurfaceMask) (x: float) (y: float) = mask.Cells.Contains(cellOf mask.CellMm x y)

    /// (what the pipeline may see, what the masks took out). `skip` = the surface under calibration:
    /// its session is measuring a fresh mask and wants to see everything.
    let split (masks: Map<string, SurfaceMask>) (surfaces: Surface list) (skip: string option) (points: PlanePoint[]) : PlanePoint[] * PlanePoint[] =
        if masks.IsEmpty then
            points, [||]
        else
            let active = surfaces |> List.choose (fun s -> if Some s.Name = skip then None else masks.TryFind s.Name |> Option.map (fun m -> s, m))
            let masked (p: PlanePoint) = active |> List.exists (fun (s, m) -> covers m p.X p.Y && Geometry.covers s p.X p.Y)
            points |> Array.partition (masked >> not)

    /// share of a surface's picture (its roi when it has no calibration) that the mask covers
    let share (surface: Surface) (mask: SurfaceMask) : float =
        let r = surface.Roi
        let (c0, r0), (c1, r1) = cellOf mask.CellMm r.XMin r.YMin, cellOf mask.CellMm r.XMax r.YMax
        let mutable total = 0
        let mutable hit = 0

        for c in c0..c1 do
            for row in r0..r1 do
                let x, y = (float c + 0.5) * mask.CellMm, (float row + 0.5) * mask.CellMm

                if Geometry.covers surface x y then
                    total <- total + 1
                    if mask.Cells.Contains(c, row) then hit <- hit + 1

        if total = 0 then 0.0 else float hit / float total

/// lidar.mask.json next to lidar.json
module MaskStore =
    let pathFor (configPath: string) = Path.ChangeExtension(configPath, ".mask.json")

    let save (path: string) (masks: Map<string, SurfaceMask>) : Result<unit, string> =
        try
            let root = JsonObject()
            root["_doc"] <- JsonValue.Create "What returns by itself on the surfaces, learnt in the hands-off phase of the tap calibration (cells of cellMm in plane millimetres: floor(x / cellMm), floor(y / cellMm)). The touch pipeline leaves these cells out. A new calibration replaces it; delete the file to start without."
            root["schema"] <- JsonValue.Create 1
            let surfaces = JsonObject()

            for KeyValue(name, mask) in masks do
                let node = JsonObject()
                node["learnt"] <- JsonValue.Create mask.Learnt
                node["cellMm"] <- JsonValue.Create mask.CellMm
                let cells = JsonArray()

                for c, r in mask.Cells do
                    cells.Add(JsonArray(JsonValue.Create c, JsonValue.Create r))

                node["cells"] <- cells
                surfaces[name] <- node

            root["surfaces"] <- surfaces
            File.WriteAllText(path, root.ToJsonString(JsonSerializerOptions(WriteIndented = false)) + "\n")
            Ok()
        with ex ->
            Error $"could not write {path}: {ex.Message}"

    /// no file = no masks; a file that does not read is an error (the service says so and runs without)
    let load (path: string) : Result<Map<string, SurfaceMask>, string> =
        if not (File.Exists path) then
            Ok Map.empty
        else
            try
                use doc = JsonDocument.Parse(File.ReadAllText path)
                let root = doc.RootElement

                if root.GetProperty("schema").GetInt32() <> 1 then
                    Error $"{path}: schema is not 1"
                else
                    let masks =
                        [ for surface in root.GetProperty("surfaces").EnumerateObject() ->
                              let cells = [ for cell in surface.Value.GetProperty("cells").EnumerateArray() -> cell[0].GetInt32(), cell[1].GetInt32() ]

                              surface.Name,
                              { CellMm = surface.Value.GetProperty("cellMm").GetDouble()
                                Cells = Set.ofList cells
                                Learnt = surface.Value.GetProperty("learnt").GetString() } ]

                    if masks |> List.exists (fun (_, m) -> m.CellMm <= 0.0) then Error $"{path}: cellMm must be positive" else Ok(Map.ofList masks)
            with ex ->
                Error $"{path} does not read: {ex.Message}"
