namespace CollectionKit.Lidar

open System
open System.Runtime.InteropServices
open System.Threading

/// The lidar sees a finger once per revolution: 10 to 20 times a second. A consumer that draws at
/// 60 Hz gets a staircase out of that, and a drag stutters. Between the measurements the stream
/// keeps the pointer moving along the line through the last two of them, and sends moves at its
/// own, steady rate. Down and up pass through as they come.
type StreamSettings =
    { /// moves per second between the revolutions; 0 = off: one move per revolution, as measured
      RateHz: float
      /// how far behind the clock the line is read, in revolutions. 1 = glide between the last two
      /// measurements (smooth, never overshoots, one revolution behind the finger); 0 = run ahead of
      /// the last measurement (on the finger while it moves steadily, overshoots when it stops)
      DelayScans: float
      /// a new measurement rarely lies on the old line: what the pointer is off by fades out over
      /// this time instead of jumping
      BlendMs: float }

module StreamSettings =
    let defaults =
        { RateHz = 60.0
          DelayScans = 0.5
          BlendMs = 60.0 }

/// Pure: measurements in (the tracker's events, once per revolution), a position for any moment out.
module Glide =
    type Pointer =
        { Id: int
          Surface: string
          /// the last measurement (plane mm) and when
          X: float
          Y: float
          Time: float
          /// mm/s over the last two measurements
          Vx: float
          Vy: float
          /// the revolution time, seconds
          Interval: float
          /// what the pointer was off the new line by when the last measurement came in; fades
          Ex: float
          Ey: float
          /// what the consumer saw last
          SentX: float
          SentY: float }

    type State = { Pointers: Map<int, Pointer> }

    let empty = { Pointers = Map.empty }

    /// a lifted finger is only reported after the tracker has missed it `releaseScans` times: that
    /// long the pointer keeps its course, so that the up follows the last move at once. A consumer
    /// takes its flick from the moves just before the up; without this there are none.
    let coastScans (tracker: TrackerSettings) = float (tracker.ReleaseScans + 1) + 0.5

    let private line (settings: StreamSettings) (coast: float) (p: Pointer) (time: float) =
        let ahead = time - p.Time - settings.DelayScans * p.Interval
        let ahead = ahead |> min (coast * p.Interval) |> max -p.Interval
        p.X + p.Vx * ahead, p.Y + p.Vy * ahead

    /// where the pointer is at `time`
    let position (settings: StreamSettings) (coast: float) (p: Pointer) (time: float) : float * float =
        let lx, ly = line settings coast p time

        let fade =
            if settings.BlendMs <= 0.0 then 0.0
            else exp (-(max 0.0 (time - p.Time)) / (settings.BlendMs / 1000.0))

        lx + p.Ex * fade, ly + p.Ey * fade

    let private toEvent (surfaces: Surface list) (phase: Phase) (p: Pointer) (x: float) (y: float) : PointerEvent option =
        surfaces
        |> List.tryFind (fun s -> s.Name = p.Surface)
        |> Option.map (fun surface ->
            let u, v = Geometry.toSurface surface x y

            { Phase = phase
              Id = p.Id
              Surface = p.Surface
              X = x
              Y = y
              U = u
              V = v })

    /// One revolution's events. Down and up come out at once (the up where the consumer saw the
    /// pointer last, so nothing jumps at the release); a move only updates the line.
    let measure (settings: StreamSettings) (coast: float) (surfaces: Surface list) (time: float) (interval: float) (events: PointerEvent list) (state: State) : State * PointerEvent list =
        let interval = interval |> max 0.02 |> min 0.5
        let out = ResizeArray<PointerEvent>()
        let mutable pointers = state.Pointers

        for e in events do
            match e.Phase with
            | Down ->
                pointers <-
                    pointers.Add(
                        e.Id,
                        { Id = e.Id
                          Surface = e.Surface
                          X = e.X
                          Y = e.Y
                          Time = time
                          Vx = 0.0
                          Vy = 0.0
                          Interval = interval
                          Ex = 0.0
                          Ey = 0.0
                          SentX = e.X
                          SentY = e.Y }
                    )

                out.Add e
            | Move ->
                match pointers.TryFind e.Id with
                | None -> ()
                | Some p ->
                    let shownX, shownY = position settings coast p time
                    let dt = max 0.02 (time - p.Time)

                    let next =
                        { p with
                            Surface = e.Surface
                            X = e.X
                            Y = e.Y
                            Time = time
                            Vx = (e.X - p.X) / dt
                            Vy = (e.Y - p.Y) / dt
                            Interval = interval
                            Ex = 0.0
                            Ey = 0.0 }

                    let lx, ly = position settings coast next time
                    pointers <- pointers.Add(e.Id, { next with Ex = shownX - lx; Ey = shownY - ly })
            | Up ->
                match pointers.TryFind e.Id with
                | None -> out.Add e
                | Some p ->
                    pointers <- pointers.Remove e.Id
                    out.Add(toEvent surfaces Up p p.SentX p.SentY |> Option.defaultValue e)

        { Pointers = pointers }, List.ofSeq out

    /// smaller steps than this are not worth a datagram (plane mm)
    let minStepMm = 0.25

    /// The moves for this moment. A pointer nobody has measured for a long time (its surface went
    /// quiet for a calibration, say) is let go: nobody stays pressed forever.
    let tick (settings: StreamSettings) (coast: float) (surfaces: Surface list) (time: float) (state: State) : State * PointerEvent list =
        let out = ResizeArray<PointerEvent>()
        let mutable pointers = state.Pointers

        for KeyValue(id, p) in state.Pointers do
            if time - p.Time > max 1.0 (coast * p.Interval + 0.5) then
                pointers <- pointers.Remove id
                toEvent surfaces Up p p.SentX p.SentY |> Option.iter out.Add
            else
                let x, y = position settings coast p time

                if abs (x - p.SentX) + abs (y - p.SentY) >= minStepMm then
                    match toEvent surfaces Move p x y with
                    | Some e ->
                        pointers <- pointers.Add(id, { p with SentX = x; SentY = y })
                        out.Add e
                    | None -> ()

        { Pointers = pointers }, List.ofSeq out

module private TimerResolution =
    [<DllImport("winmm.dll")>]
    extern uint32 timeBeginPeriod(uint32 period)

    [<DllImport("winmm.dll")>]
    extern uint32 timeEndPeriod(uint32 period)

/// The thread around Glide: the scan thread hands in each revolution's events, a second thread
/// sends the moves in between. One lock around state and socket keeps down, moves and up in order.
type PointerStream(osc: OscSender, clock: unit -> float) =
    let gate = obj ()
    let wake = new AutoResetEvent(false)
    let mutable state = Glide.empty
    let mutable settings = StreamSettings.defaults
    let mutable coast = 3.5
    let mutable surfaces: Surface list = []
    let mutable running = true
    let mutable moves = 0L

    let sendAll (events: PointerEvent list) =
        for e in events do
            match surfaces |> List.tryFind (fun s -> s.Name = e.Surface) with
            | Some s -> osc.Pointer(s.OscTargets, e)
            | None -> ()

    let loop () =
        let mutable fine = false

        let resolution (on: bool) =
            if on <> fine then
                try
                    (if on then TimerResolution.timeBeginPeriod 1u else TimerResolution.timeEndPeriod 1u) |> ignore
                with _ ->
                    ()

                fine <- on

        while running do
            let busy, rate = lock gate (fun () -> not state.Pointers.IsEmpty && settings.RateHz > 0.0, settings.RateHz)

            if not busy then
                resolution false
                wake.WaitOne 250 |> ignore
            else
                // Windows sleeps in steps of 15.6 ms unless asked otherwise: only while a finger is down
                resolution true
                let started = clock ()

                lock gate (fun () ->
                    let next, events = Glide.tick settings coast surfaces started state
                    state <- next
                    moves <- moves + int64 events.Length
                    sendAll events)

                let rest = 1.0 / rate - (clock () - started)
                if rest > 0.0005 then Thread.Sleep(max 1 (int (rest * 1000.0)))

        resolution false

    let thread = Thread(loop, IsBackground = true, Name = "pointer stream")
    do thread.Start()

    /// moves sent between the revolutions since the start
    member _.Moves = Interlocked.Read &moves

    /// One revolution's events (or the ups of a source that stopped), with the settings of this moment
    member _.Measure(streamSettings: StreamSettings, tracker: TrackerSettings, current: Surface list, interval: float, events: PointerEvent list) =
        lock gate (fun () ->
            settings <- streamSettings
            coast <- Glide.coastScans tracker
            surfaces <- current

            if streamSettings.RateHz <= 0.0 then
                // off: exactly what the tracker reports
                state <- Glide.empty
                sendAll events
            else
                let next, out = Glide.measure settings coast surfaces (clock ()) interval events state
                state <- next
                sendAll out)

        if not events.IsEmpty then wake.Set() |> ignore

    interface IDisposable with
        member _.Dispose() =
            running <- false
            wake.Set() |> ignore
            thread.Join 500 |> ignore
            wake.Dispose()
