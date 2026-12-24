# Feature list

What the reindeer lights can do today, what still has to reach every board, and what comes next. Compliance keeps this list. The rules for changing it are in [GUIDELINES.md](GUIDELINES.md).

Last updated: 2026-12-24

**What the status words mean**

- **Verified:** Albert has seen it work on the real lights or the real touchscreen.
- **Installed, not confirmed:** it is running, but nobody has confirmed that exact behavior yet.
- **Planned:** agreed as future work, not built.
- **Idea:** worth keeping, not agreed.

So far everything has been verified on test strips. The full-size outdoor reindeer are not built yet ([#14](https://github.com/ajhomem/reindeer-games/issues/14)).

## Verified

| Feature | What it does | Runs on | Issue |
| --- | --- | --- | --- |
| Touchscreen dashboard | On/off, color, brightness, effect and speed for one reindeer or all of them. Also opens in a browser on the same network. | Pi | [#3](https://github.com/ajhomem/reindeer-games/issues/3) |
| Touch layout | Every screen fits the 7" 800x480 display, and lists scroll by dragging. | Pi | |
| Synced effects | Solid, breathe, rainbow, chase, twinkle and candy cane, in step on every reindeer. | Nodes, bridge | [#2](https://github.com/ajhomem/reindeer-games/issues/2) |
| Network signal view | Shows which boards hear each other, and how well. | All | [#4](https://github.com/ajhomem/reindeer-games/issues/4) |
| Long Range radio | Uses the slower, longer-reaching ESP-NOW rate. Every board must have it on. | Nodes, bridge | [#5](https://github.com/ajhomem/reindeer-games/issues/5) |
| Firmware updates over the network | Sends new firmware from the dashboard. A board goes back to its old firmware if the new one can't reach the controller. See the known issue about the bridge below. | All | [#6](https://github.com/ajhomem/reindeer-games/issues/6) |
| Pixel map | Tap where each section of strip sits, so folded or overlapping strip shows matching colors. | All | [#7](https://github.com/ajhomem/reindeer-games/issues/7) |
| Camera mapping | A USB webcam on the Pi finds the sections by itself. | Pi | [#20](https://github.com/ajhomem/reindeer-games/issues/20) |
| Scene chain and reins | Effects travel from reindeer to reindeer through a second strip, the reins. Reins can run to the next or the previous reindeer. | All | [#8](https://github.com/ajhomem/reindeer-games/issues/8), [#16](https://github.com/ajhomem/reindeer-games/issues/16) |
| Schedule | Timers by time, weekday and season that turn lights on, change the look or turn them off. | Pi | [#9](https://github.com/ajhomem/reindeer-games/issues/9) |
| Sweep on | A "Turn on" timer can light the scene pixel by pixel, forward or backward. | All | |
| RGBCCT strips | Supports strips with separate color and warm/cool white chips, a mode that lights only one chip per pixel to draw less power, and a 3000-6000 K white slider. | Nodes, Pi | |

## Installed, not confirmed

| Feature | What is still open |
| --- | --- |
| Relay between yards ([#1](https://github.com/ajhomem/reindeer-games/issues/1)) | Reindeer pass messages on for each other. Not yet tried at the real distances between yards. |
| Finer pixel map ([#15](https://github.com/ajhomem/reindeer-games/issues/15)) | 1 to 3 pixel sections, up to 384 per reindeer, with zoom. Needs a confirmation on the lights. |
| Radio self-repair | A reindeer that hears nothing for 20 seconds restarts its radio, then the whole board if that doesn't help. Not yet seen to fix a real dropout. |
| Connection log and health reports | The log works and has been used to trace dropouts. Crash snapshots have not been captured from a real crash yet. |
| ESP32-S3 bridge | Runs the same code as the earlier bridge, compiled for the S3 chip. |

## Not on every board yet

| Board | Firmware build | What it is missing |
| --- | --- | --- |
| RGBCCT test reindeer (ESP32-WROOM-32U) | node 2026-12-14_2027 | Nothing, this is the current build |
| Bridge (ESP32-S3) | bridge S3 2026-12-11_1825 | Nothing, the bridge code hasn't changed since |
| Spare reindeer board (the previous bridge) | node 2026-12-11_1835 | RGBCCT strips |
| Dancer and Rudolph | Older than 2026-12-06 | Finer map, health reports, radio self-repair, pixel-by-pixel sweep, RGBCCT strips |

Until they are updated, Dancer and Rudolph still work with the rest. During a sweep they come on one whole reindeer at a time.

## Known issues

- **"Update all" can send the wrong firmware to the bridge.** The dashboard does not check the chip type, so it can try to send firmware built for the classic ESP32 to the ESP32-S3 bridge. Update reindeer one at a time, and update the bridge by USB.
- **Short radio dropouts.** One test reindeer had many 2 to 6 second gaps and two longer outages indoors on 2026-12-06 and 2026-12-07. Nearby Wi-Fi is the suspected cause, not a proven one. The lights keep running during a short gap. To be checked again outdoors.
- **The dashboard shows an old build tag.** The page installed on 2026-12-14 still calls itself `dash_2026-12-07_2055`.
- **The power limit assumes a 12 V strip.** The node estimates 16 mA per color channel, and the 24 V RGBW strip's listed power works out to about 15 mA. This errs on the safe side: the lights may dim a little earlier than they need to.

## Planned

| Work | Type | Issue |
| --- | --- | --- |
| 24 V outdoor build of the four reindeer | Hardware | [#14](https://github.com/ajhomem/reindeer-games/issues/14) |
| Second reindeer proof of concept | Hardware | [#17](https://github.com/ajhomem/reindeer-games/issues/17) |
| Test build with reins | Hardware | [#19](https://github.com/ajhomem/reindeer-games/issues/19) |
| Portable battery-powered controller | Hardware and software | [#22](https://github.com/ajhomem/reindeer-games/issues/22) |
| Approve new boards on the Pi before they can join | Software | [#10](https://github.com/ajhomem/reindeer-games/issues/10) |
| Signed control messages | Software | [#11](https://github.com/ajhomem/reindeer-games/issues/11) |

## Ideas

| Idea | Type | Issue |
| --- | --- | --- |
| Sleigh at the end of the scene chain | Hardware, setup | [#12](https://github.com/ajhomem/reindeer-games/issues/12) |
| Phone app for invited people | Software | [#18](https://github.com/ajhomem/reindeer-games/issues/18) |
| Map with the phone's camera | Software | [#21](https://github.com/ajhomem/reindeer-games/issues/21) |
| Another connection method, if dropouts continue outdoors | Hardware and software | |
