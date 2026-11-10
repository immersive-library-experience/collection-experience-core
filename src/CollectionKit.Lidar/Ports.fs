namespace CollectionKit.Lidar

open System
open System.IO.Ports
open System.Text.RegularExpressions
open Microsoft.Win32

/// A serial port that exists right now, with what the USB stack knows about the adapter behind it
type PortInfo =
    { Name: string
      /// USB vendor and product id, upper-case hex, empty when the port is not a USB adapter
      Vid: string
      Pid: string
      Description: string }

/// Which serial ports are there, and which of them can be a lidar. The radar service does the same
/// with its CH340 adapters; here the Slamtec adapter is a Silicon Labs CP210x, so that one is tried
/// first, other adapters after it, and the radars' CH340 never.
module Ports =
    /// Slamtec's USB adapter (CP2102)
    let cp210x = "10C4", "EA60"
    /// the LD2450 radars hang on CH340 adapters: never a lidar
    let ch340 = "1A86", "7523"

    let private isCp210x (p: PortInfo) = (p.Vid, p.Pid) = cp210x
    let private isCh340 (p: PortInfo) = (p.Vid, p.Pid) = ch340

    /// port name -> (vid, pid, friendly name) from the registry: every USB device that ever got a
    /// COM port, present or not (the caller intersects with the ports that exist now)
    let private usbTable () : Map<string, string * string * string> =
        if not (OperatingSystem.IsWindows()) then
            Map.empty
        else
            try
                use usb = Registry.LocalMachine.OpenSubKey @"SYSTEM\CurrentControlSet\Enum\USB"

                if isNull usb then
                    Map.empty
                else
                    [ for dev in usb.GetSubKeyNames() do
                          let m = Regex.Match(dev, @"^VID_([0-9A-Fa-f]{4})&PID_([0-9A-Fa-f]{4})")

                          if m.Success then
                              use devKey = usb.OpenSubKey dev

                              if not (isNull devKey) then
                                  for inst in devKey.GetSubKeyNames() do
                                      use instKey = devKey.OpenSubKey inst

                                      if not (isNull instKey) then
                                          use pars = instKey.OpenSubKey "Device Parameters"
                                          let port = if isNull pars then null else pars.GetValue "PortName" :?> string

                                          if not (String.IsNullOrEmpty port) then
                                              let desc = instKey.GetValue "FriendlyName" :?> string |> Option.ofObj |> Option.defaultValue ""
                                              yield port.ToUpperInvariant(), (m.Groups[1].Value.ToUpperInvariant(), m.Groups[2].Value.ToUpperInvariant(), desc) ]
                    |> Map.ofList
            with _ ->
                Map.empty

    /// COM3 before COM10
    let private order (p: PortInfo) = p.Name.Length, p.Name

    /// every serial port that exists now
    let present () : PortInfo list =
        let table = usbTable ()

        SerialPort.GetPortNames()
        |> Array.map (fun n -> n.ToUpperInvariant())
        |> Array.distinct
        |> Array.map (fun n ->
            match Map.tryFind n table with
            | Some(vid, pid, desc) -> { Name = n; Vid = vid; Pid = pid; Description = desc }
            | None -> { Name = n; Vid = ""; Pid = ""; Description = "" })
        |> Array.sortBy order
        |> List.ofArray

    /// the order in which ports are worth a lidar probe: the CP210x adapter first, then the rest,
    /// and never a CH340 (that is a radar)
    let rank (ports: PortInfo list) : PortInfo list =
        ports |> List.filter (not << isCh340) |> List.sortBy (fun p -> (if isCp210x p then 0 else 1), order p)

    let isPresent (name: string) (ports: PortInfo list) =
        ports |> List.exists (fun p -> p.Name.Equals(name, StringComparison.OrdinalIgnoreCase))

    let describe (p: PortInfo) =
        if p.Description.Length > 0 then $"{p.Name} ({p.Description})"
        elif p.Vid.Length > 0 then $"{p.Name} (USB {p.Vid}:{p.Pid})"
        else p.Name

    let names (ports: PortInfo list) =
        if ports.IsEmpty then "none" else ports |> List.map (fun p -> p.Name) |> String.concat ", "
