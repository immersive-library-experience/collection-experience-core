namespace CollectionKit.Explorer

open System
open System.Drawing
open System.IO
open System.Runtime.InteropServices
open System.Threading.Tasks
open System.Windows.Forms
open Microsoft.Web.WebView2.Core
open Microsoft.Web.WebView2.WinForms

/// The whole article, read on Delpher itself. The KB's rules (its jurist, 19-10-2026) allow a
/// protected article on the wall only as a 200 px page thumbnail and a 150-character snippet —
/// and ask that whoever selects it is led through to Delpher. On a kiosk without a browser that
/// link-through is this window: Delpher's own article view, full screen over the wall, locked to
/// the KB's domains, no downloads, closed by a tap on its bar or by itself when nobody reads any
/// more. Lidar fingers reach it as Windows touch (InjectTouchInput), so it works through the glass.
/// Renderer "articleBrowser": "true" switches it on; off, the link opens in the system browser.
module ArticleBrowser =

    let mutable enabled = false
    /// seconds without a touch or a page change before the window closes itself
    let mutable idleSeconds = 120.0
    /// Only the KB's own pages are shown: Delpher itself, and resolver.kb.nl — the permanent link
    /// every article opens with, which sends on to Delpher. Delpher is shown whole: the KB does not
    /// allow it reduced to its article viewer (overleg 12-11-2026), more than 150 characters only
    /// in Delpher's own context.
    let isAllowed (url: string) =
        match Uri.TryCreate(url, UriKind.Absolute) with
        | true, u when u.Scheme = "https" || u.Scheme = "http" ->
            u.Host = "delpher.nl" || u.Host.EndsWith ".delpher.nl" || u.Host = "resolver.kb.nl"
        | _ -> false

    /// seconds a page may take before the window says Delpher cannot be reached
    let mutable loadTimeoutSeconds = 20.0
    /// seconds the "not reachable" message stays before the window closes itself
    let mutable unreachableSeconds = 8.0

    // ── Windows touch injection, for the lidar's fingers ─────────────────────
    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type private POINT = { X: int; Y: int }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type private RECT = { Left: int; Top: int; Right: int; Bottom: int }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type private POINTER_INFO =
        { pointerType: uint32; pointerId: uint32; frameId: uint32; pointerFlags: uint32
          sourceDevice: nativeint; hwndTarget: nativeint
          ptPixelLocation: POINT; ptHimetricLocation: POINT; ptPixelLocationRaw: POINT; ptHimetricLocationRaw: POINT
          dwTime: uint32; historyCount: uint32; InputData: int; dwKeyStates: uint32; PerformanceCount: uint64; ButtonChangeType: int }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type private POINTER_TOUCH_INFO =
        { pointerInfo: POINTER_INFO; touchFlags: uint32; touchMask: uint32; rcContact: RECT; rcContactRaw: RECT; orientation: uint32; pressure: uint32 }

    module private Native =
        [<DllImport("user32.dll", SetLastError = true)>]
        extern bool InitializeTouchInjection(uint32 maxCount, uint32 dwMode)
        [<DllImport("user32.dll", SetLastError = true)>]
        extern bool InjectTouchInput(uint32 count, POINTER_TOUCH_INFO[] contacts)

    let private PT_TOUCH = 2u
    let private FLAG_INRANGE, FLAG_INCONTACT = 0x2u, 0x4u
    let private FLAG_DOWN, FLAG_UPDATE, FLAG_UP = 0x10000u, 0x20000u, 0x40000u
    let mutable private injectionReady = false

    /// One lidar contact as a Windows touch at screen pixel (x, y); ids are folded into the
    /// range the injection accepts
    let injectTouch (phase: Touch.Phase) (id: uint32) (x: int) (y: int) =
        if not injectionReady then
            injectionReady <- Native.InitializeTouchInjection(10u, 3u) // 3 = no visual feedback
        if injectionReady then
            let flags =
                match phase with
                | Touch.Down -> FLAG_INRANGE ||| FLAG_INCONTACT ||| FLAG_DOWN
                | Touch.Move -> FLAG_INRANGE ||| FLAG_INCONTACT ||| FLAG_UPDATE
                | Touch.Up -> FLAG_UP
            let info =
                { pointerInfo =
                    { pointerType = PT_TOUCH; pointerId = (id % 8u) + 1u; frameId = 0u; pointerFlags = flags
                      sourceDevice = 0n; hwndTarget = 0n
                      ptPixelLocation = { X = x; Y = y }; ptHimetricLocation = { X = 0; Y = 0 }
                      ptPixelLocationRaw = { X = x; Y = y }; ptHimetricLocationRaw = { X = 0; Y = 0 }
                      dwTime = 0u; historyCount = 1u; InputData = 0; dwKeyStates = 0u; PerformanceCount = 0UL; ButtonChangeType = 0 }
                  touchFlags = 0u; touchMask = 1u ||| 2u ||| 4u
                  rcContact = { Left = x - 2; Top = y - 2; Right = x + 2; Bottom = y + 2 }
                  rcContactRaw = { Left = x - 2; Top = y - 2; Right = x + 2; Bottom = y + 2 }
                  orientation = 90u; pressure = 32000u }
            Native.InjectTouchInput(1u, [| info |]) |> ignore

    // ── The window ───────────────────────────────────────────────────────────
    let mutable private current : Form option = None
    let mutable private lastActivity = DateTime.UtcNow

    let isOpen () = current |> Option.exists (fun f -> not f.IsDisposed && f.Visible)

    /// something happened in the window: the idle clock starts over
    let touched () = lastActivity <- DateTime.UtcNow

    let close () =
        match current with
        | Some f when not f.IsDisposed -> f.Close()
        | _ -> ()
        current <- None

    /// Delpher's article view over the wall; `onClosed` lets the host log and repaint
    let show (owner: Form) (url: string) (onClosed: unit -> unit) =
        close ()
        let f = new Form(FormBorderStyle = FormBorderStyle.None, StartPosition = FormStartPosition.Manual,
                         Bounds = owner.Bounds, TopMost = owner.TopMost, ShowInTaskbar = false, BackColor = Color.Black,
                         Text = "Delpher")
        let bar = new Panel(Dock = DockStyle.Top, Height = 84, BackColor = Color.FromArgb(18, 18, 26))
        let back = new Button(Text = "✕   Terug naar de tijdlijn", Dock = DockStyle.Right, Width = 420,
                              FlatStyle = FlatStyle.Flat, ForeColor = Color.White, BackColor = Color.FromArgb(40, 40, 56),
                              Font = new Font("Segoe UI", 18f, FontStyle.Bold), Cursor = Cursors.Hand)
        back.FlatAppearance.BorderSize <- 0
        back.Click.Add(fun _ -> f.Close())
        let title = new Label(Dock = DockStyle.Fill, Text = "Het hele artikel op Delpher — Koninklijke Bibliotheek",
                              ForeColor = Color.FromArgb(220, 220, 230), Font = new Font("Segoe UI", 15f),
                              TextAlign = ContentAlignment.MiddleLeft, Padding = Padding(24, 0, 0, 0))
        bar.Controls.Add(back)
        bar.Controls.Add(title)
        title.BringToFront()
        let web = new WebView2(Dock = DockStyle.Fill)
        // the KB cannot promise Delpher is always there, and nothing may be cached (yet): when it
        // does not answer, say so plainly and point at the QR code the story behind shows
        let unreachable = new Label(Dock = DockStyle.Fill, Visible = false, BackColor = Color.Black,
                                    ForeColor = Color.White, TextAlign = ContentAlignment.MiddleCenter,
                                    Font = new Font("Segoe UI", 34f, FontStyle.Bold),
                                    Text = "Delpher is even niet bereikbaar.\n\nScan de QR-code om het artikel op je telefoon te lezen.")
        unreachable.Click.Add(fun _ -> f.Close())
        f.Controls.Add(web)
        f.Controls.Add(unreachable)
        f.Controls.Add(bar)
        bar.BringToFront()
        let mutable loaded = false
        let mutable failedAt : DateTime option = None
        let opened = DateTime.UtcNow
        let fail (why: string) =
            if failedAt.IsNone then
                failedAt <- Some DateTime.UtcNow
                eprintfn $"article browser: Delpher not reachable ({why})"
                unreachable.Visible <- true
                unreachable.BringToFront()
                bar.BringToFront()

        let idle = new Timer(Interval = 1000)
        idle.Tick.Add(fun _ ->
            if not loaded && (DateTime.UtcNow - opened).TotalSeconds > loadTimeoutSeconds then fail "no page in time"
            match failedAt with
            | Some at when (DateTime.UtcNow - at).TotalSeconds > unreachableSeconds -> f.Close()
            | _ -> if (DateTime.UtcNow - lastActivity).TotalSeconds > idleSeconds then f.Close())
        f.FormClosed.Add(fun _ ->
            idle.Stop()
            idle.Dispose()
            (try web.Dispose() with _ -> ())
            if current = Some f then current <- None
            onClosed ())

        web.CoreWebView2InitializationCompleted.Add(fun e ->
            if e.IsSuccess then
                let core = web.CoreWebView2
                core.Settings.AreDefaultContextMenusEnabled <- false
                core.Settings.AreDevToolsEnabled <- false
                core.Settings.IsStatusBarEnabled <- false
                core.Settings.IsZoomControlEnabled <- true
                // the KB's pages only; a link elsewhere does nothing
                core.NavigationStarting.Add(fun n ->
                    touched ()
                    if not (isAllowed n.Uri) then n.Cancel <- true)
                core.NewWindowRequested.Add(fun n ->
                    n.Handled <- true
                    if isAllowed n.Uri then core.Navigate n.Uri)
                // nothing leaves the kiosk
                core.DownloadStarting.Add(fun d -> d.Cancel <- true)
                core.ContentLoading.Add(fun _ -> touched ())
                core.NavigationCompleted.Add(fun n ->
                    if n.IsSuccess && n.HttpStatusCode < 500 then loaded <- true
                    elif not n.IsSuccess && n.WebErrorStatus = CoreWebView2WebErrorStatus.OperationCanceled then ()   // our own refusal of another site
                    elif not loaded then fail (if n.IsSuccess then $"HTTP {n.HttpStatusCode}" else string n.WebErrorStatus))
                core.Navigate url
            else
                fail $"WebView2: {e.InitializationException.Message}")

        // cookie consent and the like survive between visitors: one data folder per machine
        let dataFolder = Path.Combine(Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData, "CollectionExplorer", "webview2")
        Directory.CreateDirectory dataFolder |> ignore
        f.Shown.Add(fun _ ->
            touched ()
            idle.Start()
            CoreWebView2Environment.CreateAsync(null, dataFolder)
                .ContinueWith((fun (t: Task<CoreWebView2Environment>) ->
                    if t.IsCompletedSuccessfully then
                        f.BeginInvoke(fun () -> web.EnsureCoreWebView2Async(t.Result) |> ignore) |> ignore
                    else
                        f.BeginInvoke(fun () -> fail "WebView2 runtime missing") |> ignore),
                              TaskScheduler.Default) |> ignore)
        current <- Some f
        f.Show owner
