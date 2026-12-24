# Reindeer Games cost sheet

Approved Dec 24, 2026.

Cost to finish four reindeer at 75 ft each: about **$1,661**, before tax and shipping. $1,122.04 of that uses prices checked on Dec 24, 2026. The other $539.00 is estimates that have not been checked.

This covers deer outlines only. **Reins strips and the sleigh are not in the total** because their lengths haven't been set. See "Not in the total".

## Parts for four reindeer

"On hand" lists only parts confirmed as owned. If you already have more, the total drops.

| Item | Needed | On hand | To buy | Each | Cost | Price status and notes |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| **Strip** | | | | | | |
| BTF-LIGHTING FCOB WS2814 24 V RGBW warm white, 5 m, IP66 (12 mm wide) | 20 | - | 20 | $42.99 | $859.80 | checked Dec 24, 2026. [BTF](https://www.btf-lighting.com/products/fcob-ws2814-rgbw-addressable-led-strip-784leds). 5 reels per 75 ft reindeer. The page doesn't state 3000 K for the IP66 reel; confirm before ordering |
| Mounting clips for 12 mm strip, 100-pack | 5 | - | 5 | $10.00 | $50.00 | estimate |
| 3-pin waterproof connector pigtails, 10 pairs | 2 | - | 2 | $14.00 | $28.00 | estimate |
| **Power** | | | | | | |
| Mean Well LRS-350-24 | 4 | - | 4 | $34.81 | $139.24 | checked Dec 24, 2026. [TRC](https://trcelectronics.com/products/mean-well-lrs-350-24) |
| 6-way ATC fuse block with negative bus, 32 V DC | 4 | - | 4 | $20.00 | $80.00 | estimate. Generic. A Blue Sea 5025 is [$43.69](https://powerwerx.com/blue-sea-5025-6circuit-fuse-block) (checked Dec 24, 2026) |
| ATC fuses, 7.5 A and 2 A, with spares (lot) | 1 | - | 1 | $15.00 | $15.00 | estimate. 20 x 7.5 A and 4 x 2 A in use |
| 14 AWG 2-conductor outdoor wire, 100 ft | 3 | - | 3 | $39.50 | $118.50 | checked Dec 24, 2026. [Powerwerx](https://powerwerx.com/landscape-lighting-wire-14-awg-100-ft), copper. Length depends on the real layout |
| 12, 18 and 22 AWG hookup wire (lot) | 1 | - | 1 | $20.00 | $20.00 | estimate |
| Outdoor 3-prong AC cord, 14 or 16 AWG | 4 | - | 4 | $12.00 | $48.00 | estimate. Assumes a GFCI outlet already exists at each reindeer |
| **Control boards** | | | | | | |
| ESP32 board | 4 | 4 | - | - | - | on hand. 1 soldered into the first node board, 3 more on hand (at least one is the older 30-pin type) |
| 24 V to 5 V 3 A buck, 30 V or higher input | 4 | 1 | 3 | $5.00 | $15.00 | estimate. First board uses an AKEYSRC 5-30 V module |
| SN74AHCT125N | 4 | 1 | 3 | $1.50 | $4.50 | checked Dec 24, 2026. [Adafruit 1787](https://www.adafruit.com/products/1787), out of stock there on Dec 24; other sellers carry it |
| Perfboard, 14-pin sockets, headers, screw terminals, standoffs (lot) | 1 | - | 1 | $20.00 | $20.00 | estimate. For the 3 boards still to build |
| 330 ohm resistors, 100 nF, 100 uF and 1000 uF 35 V capacitors (lot) | 1 | - | 1 | $15.00 | $15.00 | estimate |
| Outdoor Cat5e for data runs, 50 ft | 1 | - | 1 | $12.00 | $12.00 | estimate |
| **Enclosure and sealing** | | | | | | |
| IP65 plastic enclosure, about 300 x 200 x 150 mm | 4 | - | 4 | $40.00 | $160.00 | estimate. Non-metal, so the radio gets out |
| Cable glands and breather vents (lot) | 1 | - | 1 | $20.00 | $20.00 | estimate |
| Lever connector assortment | 1 | - | 1 | $20.00 | $20.00 | estimate |
| Adhesive heat shrink plus neutral-cure silicone | 2 | - | 2 | $18.00 | $36.00 | estimate |
| **Total to buy** | | | | | **$1,661.04** | |

| Section | Cost |
| --- | ---: |
| Strip | $937.80 |
| Power | $420.74 |
| Control boards | $66.50 |
| Enclosure and sealing | $236.00 |

## If the outlines are shorter

| Outline, all four | Reels | Total |
| --- | ---: | ---: |
| 75 ft (23 m) | 20 | $1,661.04 |
| 50 ft (15.2 m) | 16 | $1,489.08 |
| 49 ft (15 m) | 12 | $1,317.12 |

Three reels are exactly 15 m, so a 50 ft outline needs a fourth reel for its last 25 cm. Trimming an outline to 49 ft saves a reel. These totals change only the reel count.

## Choices that would change the total

| Choice | Change | Status |
| --- | ---: | --- |
| RGBCCT strip instead of RGBW ([$53.99](https://www.btf-lighting.com/products/fcob-ws2811-dual-ic-rgbcct-addressable-led-strip) per 5 m IP66 reel) | +$220.00 for 20 reels | checked Dec 24, 2026; not decided |
| Mean Well HLG-320H-24A ([$106.43](https://www.trcelectronics.com/products/mean-well-hlg-320h-24a)), weatherproof and mounted outside the box | +$71.62 per reindeer | checked Dec 24, 2026 |
| Blue Sea 5025 fuse blocks instead of generic | +$94.76 for four | checked Dec 24, 2026, against an estimate |

## Not in the total

| Item | Cost | What's needed to price it |
| --- | ---: | --- |
| Reins strips | $42.99 per 5 m RGBW reel, plus connectors and clips | Length of each reins run |
| Sleigh (fifth node) | about $146 for its power, control board and box, plus strip | Outline length, and a fifth ESP32 board if the spare isn't used |
| Extra ESP32-32U board with external antenna | about $12 (estimate) | Only for a yard with weak signal |
| Battery-powered Pi controller | $115 to $145, plus $20 to $30 for a charger | Planned, not approved. Prices from Dec 7, 2026 |
| Tax and shipping | not estimated | |

## Already owned

Raspberry Pi 4, 7 inch touchscreen, USB webcam, ESP32-S3 bridge, four ESP32 node boards, one spare ESP32 (the original bridge), one finished node control board, one 5 m RGBW test reel (IP30), one 3 m RGBCCT test reel, and a small 24 V bench supply. What these cost was never recorded.
