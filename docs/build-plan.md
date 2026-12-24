# Reindeer Games build plan

Approved Dec 24, 2026.

Hardware plan for the outdoor reindeer: strip, power, control boards, boxes and build order. Costs are in [cost-sheet.md](cost-sheet.md). Pin-by-pin drawings are in [outdoor-wiring.html](outdoor-wiring.html).

## Where things stand

| Part | Status |
| --- | --- |
| Node control board (ESP32-32U, 74AHCT125, buck) | First one soldered, powered and running a strip with no flicker (Dec 11, 2026). Three more to build |
| Bridge | ESP32-S3 board, plugged into the Pi by USB |
| 24 V RGBW strip (WS2814) | Bench tested, works |
| 24 V RGBCCT strip (two WS2811 chips per pixel) | Bench tested on a 3 m reel, works (Dec 14, 2026) |
| Outdoor supply, fuse block and box | Designed, not built |
| Reins and sleigh | Supported by the firmware; lengths not set, not priced |
| Battery-powered Pi controller | Planned only |

## Design at a glance

- Four reindeer, each outlined in 50 to 75 ft of 24 V addressable strip, usually in different yards.
- Each reindeer has its own box: one Mean Well LRS-350-24 supply, a 6-way fuse block and a control board.
- The boards stay in sync by radio and relay for each other. The Pi and bridge stay indoors.
- The firmware caps each reindeer at 12 A, below the supply's 14.6 A.

## Strip

The base plan is **BTF-LIGHTING FCOB WS2814 24 V RGBW, warm white, IP66, 5 m reels**. RGBCCT is a tested alternative. The final choice has not been made.

| | RGBW (base plan) | RGBCCT (option) |
| --- | --- | --- |
| Chips | One WS2814 per pixel | Two WS2811 per pixel |
| White | Warm white only | Adjustable, 3000 to 6000 K |
| Pixels per metre | 14 | 14 |
| Cut marks | Every 71 mm | Every 71 mm |
| Listed maximum power | 20 W/m | 18 W/m |
| 5 m IP66 reel | $42.99 | $53.99 |
| Dashboard setting | WRGB | RGBCCT |
| Pixel limit per strip | 1,000 | 666 |

Either strip uses the same supply, fuses, feeds, control board and wiring, so the choice doesn't hold up building the boxes. Use one type per node: the deer and its reins share one color setting.

- The IP66 version is 12 mm wide, not 10 mm. Buy clips to match.
- Both test reels are IP30. Keep them indoors.
- IP66 suits a vertical cutout. Don't leave it lying in standing water or snow.
- Listed operating temperature is -20 to +45 C.

## Power

Worst case is every channel at full, using the listed 20 W/m for RGBW.

| Outline | Pixels | Worst case, no cap | Brightness at a 12 A cap | Feeds |
| --- | ---: | ---: | ---: | --- |
| 50 ft (15.2 m) | 213 | 12.7 A | 94% | 3: start, 10 m, end |
| 75 ft (22.9 m) | 320 | 19.1 A | 63% | 4: start, 10 m, 20 m, end |

- Only full white gets dimmed. Colors and animations usually stay well under the cap.
- Any reins strip shares the same 12 A.
- The firmware estimates 16 mA per channel, which is higher than the listed RGBW power implies (about 15 mA). The cap therefore engages slightly early, on the safe side. No firmware change is needed for the hardware.

### Wall power

Each LRS-350-24 draws up to **6.8 A from a 120 V outlet at full load**, or about 5.6 A at the 12 A cap (calculated). It has no power factor correction, so it draws more current than its watts suggest.

- Plan on no more than two reindeer per 15 A circuit, with nothing else large on it.
- Four reindeer together can draw about 22 A, so they can't share one circuit.
- Each supply also pulls a brief 60 A surge when plugged in. Plug them in one at a time.

### Set the voltage switch first

The LRS-350-24 has a manual **115/230 V input switch**. Set it to **115 V** before plugging in. The wrong setting can damage the supply.

### Feeds and fuses

| Fuse | Rating | Feeds |
| --- | --- | --- |
| F1 | 7.5 A | Deer strip, start |
| F2 | 7.5 A | Deer strip, 10 m |
| F3 | 7.5 A | Deer strip, 20 m (the far end on a 50 ft outline) |
| F4 | 7.5 A | Deer strip, far end (spare on a 50 ft outline) |
| F5 | 7.5 A | Reins strip |
| F6 | 2 A | Control board |

- Use a 6-way ATC fuse block with a negative bus, rated 32 V DC or more, inside the box.
- Use 14 AWG for feeds up to about 8 m. That keeps the drop under 1 V at 7.5 A. Use 12 AWG for longer runs.
- Mount the box behind the middle of the cutout to keep feeds short.
- Put a 1000 uF 35 V capacitor across +24 V and ground at each strip input, stripe to ground.
- Never join the +24 V of two supplies.

## Control board

Build the remaining boards like the first one, which works.

| Part | Connection |
| --- | --- |
| Buck, 5 V 3 A out | Input from F6 and the negative bus; output to the ESP32 5V pin and buffer pin 14 |
| ESP32 GPIO16 | Buffer pin 2; pin 3 goes to the deer strip data |
| ESP32 GPIO17 | Buffer pin 5; pin 6 goes to the reins strip data |
| Buffer pins 1, 4, 7, 9, 10, 12, 13 | Ground |
| Buffer pins 8, 11 | Nothing |
| 100 nF ceramic | Across buffer pins 14 and 7, close to the chip |
| 100 uF electrolytic | Across 5 V and ground beside the ESP32, stripe to ground (recommended) |
| 330 ohm resistor | In series with each data line |
| GPIO18, 19, 21 | Optional state LED, On button, Off button |

- **Resistor position:** the first board has the 330 ohm resistors on the board, which is fine for data runs up to about 1 m. For longer runs, put them at the strip input. Keep data runs under about 3 m, with a ground wire alongside.
- **Buck limit:** the buck in use accepts 30 V at most. Leave the supply's V ADJ at **24.0 V**; it can go as high as 28.8 V. Don't use an MP1584 or Mini-360 module.
- **Which ESP32:** use the ESP32-32U with an external antenna in yards with weak signal. The older 30-pin boards run the same firmware; their 5 V pin is marked VIN. Avoid WROVER boards.
- **Antenna:** never power a 32U board without its antenna fitted.
- **USB:** don't connect USB while the buck is powering the board. Update over the air instead.
- **Spare capacity:** two buffer channels are free. Using them would need new firmware and another fuse.

## Bridge

The bridge is an **ESP32-S3 board** powered and connected by one USB cable to the Pi. It replaces the earlier classic ESP32 bridges. Never run two bridges at once.

- Build its firmware for the ESP32-S3. The classic ESP32 build does not run on it.
- Update it by USB. The dashboard's over-the-air bridge update would send the classic build.
- Place it near a window facing the yard. A USB extension lets it sit away from the Pi.

## Box

- IP65 or better, plastic, about 300 x 200 x 150 mm, shaded and off the ground.
- Bring all cables in from the bottom through glands, with a drip loop on each.
- Leave 3 cm around the supply and keep its fan side clear. It is an indoor supply and runs warm in a sealed box.
- Add a breather vent and a desiccant pack.
- Plug into an outdoor GFCI outlet with an in-use cover. Keep the AC cord away from the data wires.
- If a box runs hot, use a Mean Well HLG-320H-24A mounted outside it instead. That supply is IP65 and gives 13.3 A.

## Build order

1. Measure each outline, plus the reins and sleigh if they are in this build. Update the cost sheet.
2. Choose RGBW or RGBCCT.
3. Finish **one** complete reindeer first: box, supply, fuse block, control board and strip.
4. Run it outdoors for several evenings. Check the dashboard's connection log for restarts or dropouts. An earlier breadboard node froze, and electrical noise on its 5 V supply was the suspected cause.
5. Build the other three to match.

## First power-up for each box

1. Unplugged, confirm the supply's input switch is on **115 V**.
2. Remove all fuses, the ESP32 and the buffer. Power on and check for 24.0 V at the fuse block.
3. Fit F6 only. Check for 4.9 to 5.2 V at the ESP32's 5V pin.
4. Power off, fit the buffer and ESP32 with its antenna attached, and power on. The dashboard should show the node.
5. Power off, fit F1 to F5 as needed, and power on. Set the pixel count and strip type, then press Identify.
6. Run full white for several minutes. Measure the supply's 24 V current, which should stay at or under 12 A, and feel every joint for heat.

## Still open

| Question | Why it matters |
| --- | --- |
| RGBW or RGBCCT for the final build? | $220 more for RGBCCT on four 75 ft reindeer |
| Measured length of each outline | Sets reel count, feeds and most of the cost |
| Are reins and a sleigh in this build, and how long? | Not priced yet; the sleigh needs a fifth node |
| Which outlets and circuits feed each yard? | No more than two reindeer per 15 A circuit |

## Sources

[LRS-350 datasheet](https://www.meanwellaustralia.com.au/sites/default/files/2025-05/MEAN%20WELL%20LRS-350%20DATA%20SHEET.pdf), [LRS-350-24 input switch and adjust range](https://www.jameco.com/z/LRS-350-24-MEAN-WELL-350-4W-24VDC-14-6A-Single-Output-Enclosed-Power-Supply_2219823.html?CID=MERCH), [BTF RGBW strip](https://www.btf-lighting.com/products/fcob-ws2814-rgbw-addressable-led-strip-784leds), [BTF RGBCCT strip](https://www.btf-lighting.com/products/fcob-ws2811-dual-ic-rgbcct-addressable-led-strip), [HLG-320H-24A](https://www.trcelectronics.com/products/mean-well-hlg-320h-24a). Checked Dec 24, 2026. The RGBCCT listing matches the test reel's chips, LED count, length and cut marks, but the reel itself was not confirmed as BTF.
