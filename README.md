# Reindeer Games

Outdoor reindeer cutouts outlined in addressable LED strip (WS2814 RGBW, or RGBCCT with separate warm and cool white), each driven by its own ESP32, all kept in sync over ESP-NOW and controlled from a Raspberry Pi touchscreen. The reindeer can be in different yards: boards relay for each other, so each one only has to reach a neighbour.

Status: in development. The firmware and dashboard work on real boards and test strips; the outdoor cutouts are still being built. Done work, work in progress and ideas are on the [roadmap board](https://github.com/users/ajhomem/projects/2).

| Folder | What |
| --- | --- |
| `firmware/reindeer_node` | ESP32 sketch, one per reindeer |
| `firmware/reindeer_bridge` | ESP32 sketch plugged into the Pi by USB |
| `pi/` | Python controller + touch dashboard (`python3 controller.py --demo` runs it with fake reindeer) |
| `docs/` | [Feature list](docs/FEATURES.md), [project guidelines](docs/GUIDELINES.md), [build plan](docs/build-plan.md), [cost sheet](docs/cost-sheet.md), wiring drawings (`outdoor-wiring.html`, open it in a browser) and screenshots |

![Home screen](docs/screenshots/home.png)

## Screenshots

All screenshots live in [`docs/screenshots`](docs/screenshots). To add one, drop a PNG in that folder (on GitHub: open the folder, **Add file > Upload files**) and add a line below. For work in progress, paste the image straight into a comment on its issue on the [roadmap board](https://github.com/users/ajhomem/projects/2).

| | |
| --- | --- |
| ![Home](docs/screenshots/home.png) Home | ![Reindeer detail](docs/screenshots/reindeer-detail.png) Reindeer controls |
| ![Setup](docs/screenshots/setup.png) Setup | ![Pixel map](docs/screenshots/pixel-map.png) Pixel map |
| ![Network](docs/screenshots/network.png) Network signal | ![Firmware](docs/screenshots/firmware.png) Firmware updates |
| ![Scene](docs/screenshots/scene.png) Scene chain with reins | ![Schedule](docs/screenshots/schedule.png) Schedule |
| ![New timer](docs/screenshots/schedule-timer.png) Timer with sweep-on start | ![RGBCCT strip](docs/screenshots/rgbcct.png) RGBCCT strip with white temperature slider |

## How it fits together

```
 Raspberry Pi + 7" touchscreen          ESP-NOW radio (no WiFi router)
 controller.py + dashboard   --USB-->  bridge ESP32  ~~~>  reindeer 1  ~~~>  reindeer 3 (next yard)
                                                      ~~~>  reindeer 2  ~~~>  reindeer 4 ...
```

The reindeer form a **relay mesh**: every node passes on what it hears, so a reindeer that can't hear the bridge is reached through the ones that can, and its status comes back the same way. Each reindeer only needs to be in range of one other board. There's nothing to set up; it works out the route by itself and switches route if a reindeer is unplugged.

- **firmware/reindeer_node**: one per reindeer. Drives the WS2814 RGBW strip on GPIO16, reports its status every second, obeys the Pi.
- **firmware/reindeer_bridge**: the ESP32 plugged into the Pi's USB port. Translates between USB serial and ESP-NOW.
- **pi/**: the dashboard. `controller.py` talks to the bridge and serves the touch screen page.

Every node is identified by its own MAC address, so all reindeer run the same firmware. Name them, set their pixel count and color order from the touchscreen (Setup button). Settings are saved on the ESP32 itself, so a reindeer comes back in its last state after a power cut, even if the Pi is off.

## 1. Flash the ESP32s

Uses the Arduino IDE or `arduino-cli` with the ESP32 core (tested with esp32 core 4.0.0, classic ESP32 boards) and the **Adafruit NeoPixel** library: `arduino-cli lib install "Adafruit NeoPixel"`.

```
arduino-cli compile --fqbn esp32:esp32:esp32 --upload -p COM3 firmware/reindeer_bridge   # the one that goes to the Pi
arduino-cli compile --fqbn esp32:esp32:esp32 --upload -p COM4 firmware/reindeer_node     # every reindeer
```

Optional but recommended: copy `firmware/ota_key.example.h` to `ota_key.h` in **both** sketch folders and put your own secret in it, and put the same text in `ota_key.txt` next to `controller.py` on the Pi (see "Update key" below). Both files are in `.gitignore`.

When a node boots it blinks its strip white for 1.5 s and shows red, green, blue, white on the first four pixels. If those come out in a different order, pick another **Color order** in Setup on the touchscreen. For an RGBCCT strip (two WS2811 chips per pixel), press **RGBCCT** there and set the chip order; the reindeer's screen then gets a 3000-6000 K white slider.

Node LEDs: the onboard blue LED is solid when it hears the bridge and blinks when it doesn't. GPIO18 follows on/off. BOOT toggles, GPIO19 to GND turns on, GPIO21 to GND turns off.

## 2. Set up the Raspberry Pi

Start from Raspberry Pi OS **with desktop** (Bookworm or newer). The dashboard is laid out for a 7" 800x480 DSI touchscreen.

1. Copy the `pi` folder to the Pi, for example to `/home/<you>/reindeer`. A USB stick works, or from the PC:
   `scp -r pi <you>@raspberrypi.local:~/reindeer`
2. On the Pi, open a terminal:
   ```
   cd ~/reindeer
   bash install.sh
   sudo reboot
   ```
3. Plug the bridge ESP32 into any USB port on the Pi.

After the reboot the dashboard opens full screen. Reindeer appear within a few seconds of being powered.

`install.sh` installs `python3-serial`, adds a `reindeer-controller` service that starts at boot and restarts itself, opens Chromium in kiosk mode at login, and turns off screen blanking.

You can also open the dashboard from a phone or PC on the same network at `http://raspberrypi.local:8080` (use your Pi's hostname).

### Handy commands on the Pi

| What | Command |
| --- | --- |
| Is it running? | `systemctl status reindeer-controller` |
| Live log | `journalctl -u reindeer-controller -f` |
| Restart it | `sudo systemctl restart reindeer-controller` |
| Try the screen with fake reindeer | `sudo systemctl stop reindeer-controller; python3 controller.py --demo` |
| Leave kiosk mode | plug in a keyboard and press Alt+F4 |

## The dashboard

- **Home**: one card per reindeer: color, effect, on/off switch, online or offline, signal strength (dBm, from the bridge's side), and when an offline one was last seen. A reindeer shows offline after 10 s without a check-in. The top bar shows whether the bridge is connected and how many are online. **All on / All off** switch everything at once.
- **Tap a card**: color presets, R G B W sliders, brightness, effect (solid, breathe, rainbow, chase, twinkle, candy cane) and speed. **Identify** blinks that reindeer white for 3 s so you know which is which. **Setup** sets name, pixel count and color order.
- **All…**: the same controls, applied to every reindeer.

Effects run in step across all reindeer: the bridge sends its clock twice a second and each node animates from it. Relays correct the clock for the time a beacon waits with them, so relayed reindeer stay in step too.

A reindeer that reaches the bridge through others shows **via <name>** on its card. Its signal bars then show the last hop (that neighbour to the bridge), not the reindeer itself.

### How the relay works

Every message is broadcast with the MAC of the board that sent it, who it's for, a message number and a hop budget of 5. A node that hears a message it hasn't seen yet acts on it if it's for it, then waits a random 3 to 28 ms and broadcasts it again with one hop less. Copies that arrive by a second path are dropped by sender + message number. Commands are sent twice by the bridge and by each relay, because broadcasts have no acknowledgement; the second copy is ignored if the first got through. Settings are in `firmware/*/protocol.h`, which must be identical in both sketch folders. All boards must run the same protocol version (now 3): an old node ignores new traffic and vice versa, so reflash the bridge and every reindeer together.

On a node's serial monitor, `s` shows whether it hears the bridge directly or through relays, how many messages it has passed on, and every board it hears directly with its signal.

### Firmware updates over the reindeer network

After the first USB flash, new firmware can go out from the Pi. On a computer, in Arduino use Sketch > Export Compiled Binary (or `arduino-cli compile --fqbn esp32:esp32:esp32 --export-binaries reindeer_node`), open the dashboard at http://<your-pi>.local:8080, go to Network > Firmware and upload `reindeer_node.ino.bin` (and/or `reindeer_bridge.ino.bin`). The Pi recognises which is which from a build stamp inside the file. Then tap Update on a board, or Update all (nodes first, bridge last). The Pi doesn't check the chip type: if your bridge is an ESP32-S3, don't use Update all, and update the bridge by USB with an S3 build.

The Pi sends the image through the bridge in 200-byte pieces, relayed like everything else. The board asks for 32 pieces at a time and asks again for any that got lost, writes them to its spare app slot, checks the SHA-256 and only then switches over and restarts. A reindeer keeps its lights running meanwhile. About 2 to 4 minutes per board for a 1 MB image, longer through several relays or with weak signal. The bridge updates itself the same way over USB. If new firmware doesn't hear the controller within 3 minutes of starting (node: bridge beacon; bridge: a line from the Pi, which pings every 20 s), it switches back to the previous firmware by itself.

Update key: the begin message is signed with HMAC-SHA256 using `RD_OTA_KEY` from `ota_key.h` in both sketch folders (`#define RD_OTA_KEY "..."`), and the Pi signs with `~/reindeer/ota_key.txt`. They must match. With neither file, the key is empty and anyone on the channel could start an update (fine for testing).

![Firmware screen](docs/screenshots/firmware.png)

### Pixel map (folded or overlapping strip)

Normally effects run along the strip, pixel 1 to the end. If the strip is folded back on itself or two parts overlap on the cutout, those parts would show different colors. The pixel map fixes that: tap a reindeer, then **Map**.

1. Pick a section size (10 px is a good start for a 70 px test strip). Fewer, bigger sections mean fewer taps.
2. **Start.** The reindeer goes dark except one section, lit white. Tap where that section is on the reindeer picture. The next section lights up by itself.
3. A part of the strip that lies on top of an earlier one: tap on that earlier dot (a tap close to a dot lands exactly on it). Both then always show the same color. **Not on the reindeer** keeps a section dark (a wire run, a part hidden behind the cutout). **Undo last tap** goes back one.
4. After the last section the map is sent to the reindeer and saved on it, so it stays after a power cut. Then pick which way effects move: **Along the strip** (follows your taps, folded parts matched), left to right, right to left, upward, downward, from the middle outward, or inward. Each choice is sent straight away; **Show rainbow** makes it easy to see. Dot colors on the screen show the order.

Rainbow, chase, twinkle and candy cane follow the map; solid and breathe look the same as before, apart from dark sections. **Remove map** goes back to running along the strip. The card on the home screen says "mapped" when the reindeer confirms it has the map. The map is kept in `nodes.json` on the Pi too, so **Map** reopens it, and **Send again** restores it to a replaced board.

How it works: the Pi turns each tap into a position along the chosen direction and sends the reindeer a short list of "pixel N is at position U" (one per section, up to 384, `MAP` command on the bridge). The node fills in the pixels between and runs the effects on those positions instead of pixel numbers, so pixels with the same position always match, on every reindeer in step. On the node's serial monitor, `m` prints its map. The map messages need the new firmware on the bridge and the node; boards on the older firmware just pass them on.

![Pixel map screen](docs/screenshots/pixel-map.png)

### Scene chain: animations flow from reindeer to reindeer

Tap **Scene** on the main screen. Add reindeer in order, from the first one to the
sleigh. The Pi lays them out as one long line: Deer 1, its reins, Deer 2, its
reins, ... sleigh. Each node gets its share of that line (SCN command, MSG_SCENE)
and runs the effect on it with the shared bridge clock, so a chase, candy cane,
rainbow or breathe travels from Deer 1 through the reins to the next reindeer.
Use **Same effect on all** so every reindeer in the chain runs the same effect.

- Reins: a second strip on **GPIO17** (pin marked 17 or TX2), through the second
  channel of the 74AHCT125 (tie that channel's OE pin to GND), ~330 ohm in the data
  line, powered from the reindeer's own 24 V supply. Set its pixel count on the Scene
  screen (tap the reindeer). Reins use the reindeer's color order.
- A reindeer's length on the line is its map's size (or its pixel count when
  unmapped), so stripes keep about the same size everywhere.
- "Reindeer: runs backward" and "Reins: start at the far end" flip a part.
- Reindeer not in the chain animate on their own, exactly as before. Boards on
  older firmware relay the scene messages and show "needs new firmware".
- Serial 'c' on a node prints its scene. The Pi re-sends a share by itself when a
  node reports the wrong one (reboot, new map, pixel count changed).

### Schedule (timers)

Tap the clock button on the main screen. Each timer runs at a time of day on the
Pi's clock (shown at the top of the screen), on chosen weekdays, all year or only
between two dates (a season can run over New Year, e.g. Nov 28 to Jan 6). It can
turn lights on with a look, change the look (lights that are off stay off), or
turn them off, for all reindeer, the scene chain or chosen reindeer. "Runs once"
switches the timer off after it runs. "Test now" runs the timer right away.

**Sweep on**: a "Turn on" timer can start "All at once", "Sweep →" (scene chain
order) or "Sweep ←" (backwards) over 3, 6, 10 or 20 s. The lights come on pixel
by pixel along the mapped scene line, straight into the chosen animation, reins
included. It needs node and bridge firmware built 2026-12-07 20:40 or later
(SET `on=` values of 128+ carry the sweep: bit 6 = backwards, bits 0-5 =
seconds); reindeer on older firmware come on deer by deer instead.
Timers live in ~/reindeer/schedule.json. A timer whose time passed while the Pi
was off is not run late (the reindeer keep their last state).

### Long Range mode

`RD_LONG_RANGE` in `protocol.h` (on by default) sends all ESP-NOW traffic at Espressif's 250 kbit/s Long Range rate, which reaches roughly twice as far as normal Wi-Fi rates, and every board transmits at full power (21 dBm). A board with it off can't hear a board with it on, so set it the same everywhere and reflash all boards together. The node prints ", long range" in its boot line, and the bridge reports `"lr":1`.

### Network signal screen

The network button (top right of the dashboard) shows every board and the signal between each pair that can hear each other, both directions: "Dancer hears Prancer -70 dBm, Prancer hears Dancer -69 dBm". Lines are green (stronger than -67 dBm), amber (-67 to -78) or red (weaker). The list puts the weakest links first. Tap a board to see only its links. A dashed line means only one of the two boards hears the other.

How it works: every board records the signal of each board it hears transmit (any message, including relayed copies), averaged over the last few. Every 3 s each node sends that list (strongest 5, heard in the last 10 s) as a `MSG_NEIGHBORS` message, which is relayed to the bridge like a status. The bridge adds its own list. A board still on the earlier firmware shows "no list": its links still appear from the other side, but its own direction reads "no report". This report fits through older relays, so boards can be updated one at a time.

![Network screen](docs/screenshots/network.png)

### Connection log

The controller keeps a history of what came and went in `~/reindeer/logs/reindeer.log` on the Pi. The file rotates at 1 MB and keeps 5 old files, so it survives restarts and reboots. It records the bridge port opening, being lost and reopening (with how long it was gone), a new bridge MAC or firmware, each reindeer going online or offline (with its signal, hops and uptime), reindeer and bridge restarts, firmware updates, timers that ran, the Pi's own Wi-Fi or Ethernet link dropping, crashes, and controller starts and stops. Every 30 minutes it adds a status line (bridge OK or not, how many reindeer online, their signal). That way a problem overnight can be traced the next morning.

On the dashboard: Network > **Log** shows the newest lines first, and **Problems only** hides the routine ones. The whole file is at `http://<your-pi>.local:8080/log.txt`. The same lines also go to the systemd journal.
## Safety limits built into the node

- Software current cap of about 12 A per reindeer (`MAX_MILLIAMPS` in `reindeer_node.ino`). Bright frames are scaled down so a bug or an all-white setting can't overload the power supply (LRS-350-24 in the build plan).
- Pixel count is limited to 1000 per node.

## Serial protocol (for testing without the Pi)

Open the bridge's COM port at 115200 baud and type:

```
PING
SET * on=1 r=255 g=0 b=0 w=0 bri=160 fx=0 spd=128
SET 24:6F:28:AA:BB:CC fx=2
CFG 24:6F:28:AA:BB:CC px=200 ord=1 name=Rudolph
ID  24:6F:28:AA:BB:CC
```

The bridge prints one JSON line per node status, for example
`{"t":"st","mac":"24:6F:28:AA:BB:CC","name":"Rudolph","rssi":-52,"on":1,...,"hops":1,"via":"24:6F:28:11:22:33","bhops":1}`. `hops` is how many relays the status came through (0 = heard directly), `via` the last relay, `bhops` how many relays the bridge's beacon took to reach that reindeer.

Every 3 s per board: `{"t":"nb","mac":"24:6F:28:AA:BB:CC","hops":1,"n":[{"mac":"24:6F:28:11:22:33","rssi":-70},...]}` lists the boards that one hears directly. The bridge's own list has `"bridge":1`.

Pixel map: `TST <mac> start=10 n=10 hold=60` lights pixels 10-19 only (n=0 stops). `MAP <mac> s=<session> p=<part> of=<parts> span=<px> d=<base64>` sends one part of a map (anchors of 2-byte pixel + 2-byte position, little-endian; of=0 removes it). Nodes report `{"t":"map","mac":"..","s":1234,"n":8,"span":30,"crc":28266}` every 10 s.

Effects: 0 solid, 1 breathe, 2 rainbow, 3 chase, 4 twinkle, 5 candy cane. Color orders: 0 GRBW, 1 RGBW, 2 WRGB, 3 RBGW, 4 GRB (plain RGB strips for bench tests). 32-79 are RGBCCT strips and 224-255 set their white temperature; `reindeer_node.ino` explains the numbering.

## License

MIT, see [LICENSE](LICENSE).
