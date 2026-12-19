# Capabilities API on AstroPixelsPlus

AstroPixelsPlus is the dome controller: there is no separate dome board. It drives the dome
panels, holoprojectors and lights itself and runs the `DM:` sequences, so `ASTRO` is the
only board a client finds in the dome.

AstroPixelsPlus answers the [Capabilities API](https://github.com/PunderWorks/CapabilitiesAPI)
(CAPI), protocol 1, from library v0.5.0. A controller such as Amidala uses it to find the
board, list its servos and commands, and move and calibrate the servos. The spec covers the
protocol; this page covers what is particular to this board.

## The board

| Field | Value |
|---|---|
| Board id | `ASTRO` (`CAPI_BOARD_ID` in `DomeCapi.h`) |
| Name | `AstroPixels Dome` |
| Board type | `ESP32` |
| Capabilities | `SERVO` (19 servos), `CMD` (the `DM:` commands), `WIFIAP` v2, `OTA` |
| Command prefixes | `DM:` `:` `*` `@` `#AP` `~RT`, so a client can route a typed command here. Not `$`: sound is off by default on this board, and another board usually plays it |
| `firmware` | Latest tag and commit, e.g. `22.10.07+g897e185`, plus `.dirty.HHMM` for a build with uncommitted changes. Written to `capi_build_version.h` by `scripts/build_version.py` on every PlatformIO build. An Arduino IDE or Makefile build reports `unknown` and no date, so use the client's manual re-read after flashing one |
| `firmware_date` | The build date |
| `config_rev` | Starts at a random value at each boot, and goes up on every SET and RESET |

## Paths

| Path | CAPI |
|---|---|
| Serial2 (`COMMAND_SERIAL`, normally through a WCB) | Read and answered. Replies go out Serial2 TX, and the WCB's routing decides whether they reach the controller |
| USB serial | Read and answered on USB, for testing from a serial monitor |
| WiFi Marcduino | Ignored. Reeltwo's receiver gives the handler no way to answer, and the spec says a board must ignore CAPI on a path it can't reply on |

By default, lines typed into USB or sent over WiFi Marcduino are also passed through out of
Serial2 (`MARC_SERIAL_PASS`, `MARC_WIFI_SERIAL_PASS`). A `CAPI,*,WHO?,1` typed there also
reaches the boards behind the WCB; they answer on their own paths, not on USB.

Serial2 runs at 9600 baud by default. A full `SERVO,LIST?` (about 1.7 KB) takes about 1.8 s and
`CMD,LIST?` (about 3.6 KB) about 3.8 s to send. The Serial2 transmit buffer holds a whole reply, so the lights don't
stall while it drains.

## Servos

The index is the `servoSettings[]` index in `AstroPixelsPlus.ino`. `channel` is Reeltwo's
PCA9685 pin number: `P1`–`P16` on the first board, `P17` and up on the second.

| n | Channel | Group | Label | Flags |
|---|---|---|---|---|
| 0 | P1 | Dome/Panels | Door 4 (P4) | P |
| 1 | P2 | Dome/Panels | Door 3 (P3) | P |
| 2 | P3 | Dome/Panels | Door 2 (P2) | P |
| 3 | P4 | Dome/Panels | Door 1 (P1) | P |
| 4 | P5 | Dome/Panels | Door 5 (P7) | P |
| 5 | P6 | Dome/Panels | Door 9 (P10) | P |
| 6 | P7 | Dome/Panels | Mini Door 2 (P11) | P |
| 7 | P8 | Dome/Panels | Mini PSI Door (P13) | P |
| 8 | P9 | Dome/Pie Panels | Pie Panel 1 (PP1) | P |
| 9 | P10 | Dome/Pie Panels | Pie Panel 2 (PP2) | P |
| 10 | P11 | Dome/Pie Panels | Pie Panel 3 (PP5) | P |
| 11 | P12 | Dome/Pie Panels | Pie Panel 4 (PP6) | P |
| 12 | P13 | Dome/Pie Panels | Dome Top Panel | P |
| 13–18 | P17–P22 | Dome/Holos | Front, top and rear holo, horizontal and vertical | M |

- **Closed and open:** `closed_us` is a servo's `servoSettings[]` start pulse and `open_us`
  its end pulse. The defaults come from `servoSettings[]`. Everything that moves a panel
  uses them: Reeltwo's `:OPnn`/`:CLnn`, the `DM:` sequences and `DM:PIEPCT`/`DM:WAVEPCT`,
  which give positions as percentages (0 % closed, 100 % open, 25/50/75 % between), and
  CAPI MOVE. A `DM:` sequence's 50 % and a CAPI MOVE to 50 % land on the same pulse. So
  calibrating a panel with SET changes how every sequence moves it.
- **`legacy_mask`:** the servo's `servoSettings[]` group bits, such as `PANEL_GROUP_4 |
  SMALL_PANEL`. `PANEL_GROUP_n` is the group `:OPnn` and `:CLnn` move.
- **`speed_ms`:** 150 ms by default, the `DM:` sequences' normal move time.
- **Holos (flag M):** the holo code animates them, so they are listed but CAPI never moves,
  sets or relaxes them.
- **SET:** `CLOSED` and `OPEN` take 500–2500 µs; `SPEED`, `LABEL` and `GROUP` are accepted;
  `ACCEL` is `readonly`, since PCA9685 moves are timed. A change goes straight into
  `servoDispatch`, so `:OPnn`, `:CLnn` and every later move use it.
- **SAVE** writes every servo's settings to NVS (key `capiservos`); they are loaded at boot.
  `#APZERO` clears them along with the other preferences.
- **MOVE, MOVES and HOME** follow the dome's "newest command wins" rule: they cancel a running `DM:`
  sequence or `DM:PIEPCT`/`DM:WAVEPCT` trigger, which closes the panels as usual, and the
  move starts once that is done. `MOVES` applies every masked servo in one tight loop with
  zero skew, converting percentages against each servo's own calibrated ends. Optional easing
  curves (`L`, `I`, `O`, `IO`, `B`) map to Reeltwo's linear, quadratic in/out/in-out, and
  bounce-out easing methods. After the longest CAPI move completes, the panels are
  automatically released after a 400 ms settle window. A panel at 0 % or 100 % just moves to
  its end: the dome has no lights or state tied to a single panel.
- **During an emergency stop** (`DM:ESTOP`, until `DM:RESET`) MOVE, MOVES and HOME get
  `ERR ... stopped`. RELAX and SET still work.
- **State** is `moving` during a move and `idle` otherwise. The PCA9685 driver turns a
  servo's pulse off when its move ends, so the dome never reports `held`.

## Wi-Fi AP (WIFIAP)

`ASTRO` implements `WIFIAP` v2 (and omits the v1 `WIFIAP` flag line).

- **Boot default:** The Wi-Fi AP starts **off** at boot (`WIFI_ENABLED false`) to reduce RF noise.
  Use `#APWIFI1` (or the web UI) to persist it on across reboots.
- **`STATUS?`:** Reports `STAT,<off|on>,<ssid>,<ip>` followed by `END`. `ssid` is the configured
  AP name (default `AstroPixels`, sanitized to printable ASCII without commas, max 32 chars).
  `ip` is the active SoftAP IP (e.g. `192.168.4.1`) when on and empty when off.
- **`ON` / `OFF`:** Runtime-only toggle. It does not persist to flash or change `config_rev` or
  `dirty`, so after a reboot (such as after a firmware update) the board returns to its boot
  default. `OFF` is refused with `ERR,OFF,-,readonly` while a web OTA upload is in progress.
  When Droid Remote (`SMQ`) is enabled, `OFF` stops only the SoftAP and keeps `WIFI_STA` active
  so ESP-NOW keeps working.

## Commands

`CMD,LIST?` lists the `DM:` commands (`capiCommandInfo[]` in `DomeCapiTables.h`). For
`DM:PIEPCT` and `DM:WAVEPCT` it lists the 0 % form and says the value runs to 100.

## Not yet

- The board id can only be changed in the firmware.
- The web Servo Tester shows the live ends but doesn't set them: copy its numbers into a
  CAPI SET, or into `servoSettings[]`.
- CAN: the dome is to move behind a Droid CAN Bridge, which will carry the same lines.

## Trying it

From a serial monitor on USB (115200 baud, newline or carriage return):

```
CAPI,*,WHO?,1
CAPI,ASTRO,CAPS?
CAPI,ASTRO,SERVO,LIST?
CAPI,ASTRO,SERVO,MOVE,8,50%
CAPI,ASTRO,SERVO,SET,8,OPEN,2050
CAPI,ASTRO,SERVO,SAVE
CAPI,ASTRO,WIFIAP,STATUS?
CAPI,ASTRO,WIFIAP,ON
CAPI,ASTRO,WIFIAP,OFF
CAPI,ASTRO,CMD,LIST?
```

A request typed by hand can leave off the `*HH` checksum. Every reply carries one.
