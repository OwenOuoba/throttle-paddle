# Throttle Paddle

> **Start here → [Interactive 3D model and build guide](https://claude.ai/artifact/M2abZmhTX5bF4JSK4ufabN)**
>
> Click **Next step** to watch it go together part by part, tick **Cut in half** to see inside, and drag **Pull** to see what moves. The **Parts** and **Numbers** tabs have the full parts list and key dimensions.

A 3D-printed hand throttle that mounts behind the steering wheel of our Shell Eco-marathon car. The driver pulls the paddle with their fingers while both hands stay on the wheel. A magnetic angle sensor (AS5600) turns the paddle angle into a voltage for the motor controller.

- 22° of travel, about 27 mm of finger stroke
- Spring return: about 1.8 N at rest, 3.1 N at full pull (middle preload setting)
- 4 printed parts (PETG), off-the-shelf hardware, about CAD 30 in parts
- Swappable blade: a trigger lever can bolt onto the same 2 holes later

**Status:** designed and checked in CAD (no part overlaps, stops and spring contacts verified). **Not printed or tested yet.**

## How it works

The base bolts to the back of the wheel. It has three floors: the sensor board at the bottom, a shelf holding bearing B, and a top shelf.

| Turns with the paddle | Never moves |
|---|---|
| Paddle hub + blade | Base |
| Short M5 bolt going **down** from the hub through bearing B, locked by a nyloc nut in the hub | Long M5 bolt coming **down** from the top shelf into bearing A (in the hub) |
| Magnet, in a cap pressed onto that bolt's head, 1.5 mm above the sensor chip | AS5600 sensor board |
| Spring lower leg (pushed by a screw on the hub) | Spring upper leg (held by a screw in the top shelf) |

Pulling the paddle winds the spring. Letting go, the spring pushes it back. A tail on the back of the hub swings inside a pocket in the side wall, and the pocket's two faces stop it at 0° and 22°. The paddle is held at both ends (two bearings), because at the stops the pivot takes about 3× the finger force.

## Parts

### Printed (PETG)

| Part | File | Print orientation |
|---|---|---|
| Base | [`cad/stl/base.stl`](cad/stl/base.stl) | Lying on the side wall, no supports |
| Paddle hub | [`cad/stl/paddle_hub.stl`](cad/stl/paddle_hub.stl) | Upside down, top face on the bed |
| Paddle blade | [`cad/stl/paddle_blade.stl`](cad/stl/paddle_blade.stl) | Flat, finger lip up |
| Magnet cap | [`cad/stl/magnet_cap.stl`](cad/stl/magnet_cap.stl) | Hex socket down |

The STLs are already rotated for printing. The bearing pockets are 16.1 mm for a press fit. If the bearings are loose or won't go in, change `BRG_POCKET_R` in `cad/paddle.py` and regenerate.

### Bought

| Qty | Part | Notes |
|---|---|---|
| 1 | [Adafruit AS5600 board, 6357](https://www.digikey.ca/en/products/detail/adafruit-industries-llc/6357/26832926) | Magnetic angle sensor, analog OUT + I²C (0x36) |
| 2 | [Radial Magnets 8995](https://www.digikey.ca/en/products/detail/radial-magnets-inc/8995/5126077) | 6 × 2.5 mm, **diametric**. One spare |
| 2 | [Century Spring TO-1122CS](https://www.digikey.ca/en/products/detail/century-spring-corp/TO-1122CS/11666800) | Stainless torsion spring, right-hand. **Cut both legs to about 15 mm.** One spare |
| 2 | [625-2RS bearing](https://3dprintingcanada.com/products/625-2rs-5-x-16-x-5-mm-ball-bearing) | 5 × 16 × 5 mm |
| 1 | M5 × 25 hex bolt, DIN 933, stainless A2 | Fixed top pin |
| 1 | M5 × 16 hex bolt, DIN 933, stainless A2 | Bottom pin (turns with the paddle) |
| 1 | M5 nut, DIN 934, A2 | Pressed into the top shelf |
| 1 | M5 nyloc nut, DIN 985, A2 | Sits in the hub slot |
| 1 | M5 small washer, 9 mm OD (DIN 433) | Under the spring |
| 2 | M3 × 12 screw, A2 | Spring peg (hub) and preload anchor (top shelf) |
| 2 | M3 × 16 screw + nut | Blade to hub |
| 4 | M2.5 × 10 screw + nut | Sensor board |
| 4 | M4 screw + nut | Base to wheel, length = wheel plate thickness + 6 mm |
| 1 | [STEMMA QT cable, Adafruit 4209](https://www.digikey.ca/en/products/detail/adafruit-industries-llc/4209/10230003) | Bench only, to program the sensor |

Use stainless (A2) bolts near the magnet: plain steel pulls the magnetic field off-centre.

## Assembly

The [3D guide](https://claude.ai/artifact/M2abZmhTX5bF4JSK4ufabN) animates each step.

1. Print the parts.
2. Press bearing B into the bottom shelf from underneath. Press the M5 nut into the hex trap under the top shelf.
3. Press bearing A into the top of the hub. Screw the M3 peg into the small hole beside it.
4. Slide the hub into the base from the open side, tail first into the stop pocket. Let its round boss drop into the hole over bearing B.
5. Drop the M5 nyloc into the slot at the back of the hub.
6. Push the M5 × 16 bolt up through bearing B and screw it into the nyloc. Tighten with an 8 mm wrench while holding the paddle.
7. Put the small washer on bearing A. Slide the spring in on top, with the lower leg behind the peg.
8. Push the M5 × 25 bolt down through the shelf nut, the spring and bearing A, then tighten.
9. Wind the upper leg about 30° with pliers and screw the M3 anchor into the middle hole in front of it. The other holes give 20° (lighter) and 40° (stiffer).
10. Glue the magnet into the cap, centred. Press the cap onto the head of the bottom bolt.
11. Screw the AS5600 board onto the 4 standoffs, chip up, header pins toward the back.
12. Bolt the blade to the hub arm (2 × M3 × 16).
13. Bolt the base to the back of the steering wheel (4 × M4).

For a left-hand paddle, mount the same parts upside down.

## Wiring and sensor setup

In the car, 3 wires go **straight to the motor controller**, not through the dashboard:

| AS5600 pin | Goes to |
|---|---|
| VIN | 3.3 V or 5 V logic supply of the motor controller |
| GND | Motor controller GND |
| OUT | Motor controller ADC, through 10 kΩ in series, with 100 nF and 1 MΩ to GND at the ADC |

On the bench, use the STEMMA QT cable (I²C) to set the sensor once:
- **Start and stop angles** (ZPOS/MPOS): record them with the paddle at rest and at full pull, so the full output covers the 22°.
- **Output mode:** analog, 10–90 %. OUT then stays between about 0.33 V and 2.97 V, so a reading near 0 V or 3.3 V means a fault: set throttle to 0.

Pulling the paddle turns the magnet clockwise seen from above, so the angle goes up with the default DIR setting. Settings can be burned permanently once the mechanism is final (see the [AS5600 datasheet](https://look.ams-osram.com/m/3ac60b27c91075b5/original/AS5600_FS000133_2-00.pdf)).

## Files

```
cad/
  stl/       print-ready STLs
  step/      throttle_paddle_assembly.step (all parts, coloured) + one STEP per printed part
  paddle.py  parametric model: regenerates everything
third_party/
  adafruit_6357/ AS5600 board model (MIT, Adafruit Industries)
```

### Changing the design

Every dimension is a named parameter at the top of `cad/paddle.py` (pivot position, travel, preload, bearing fit, magnet gap...).

```
pip install -r cad/requirements.txt
python cad/paddle.py
```

It writes new STL/STEP files to `cad/build/` and prints an interference check (part overlaps, stop contact, spring contact, magnet gap).

## Credits

AS5600 board model from [Adafruit CAD Parts](https://github.com/adafruit/Adafruit_CAD_Parts), MIT licence, see [`third_party/adafruit_6357/LICENSE`](third_party/adafruit_6357/LICENSE). Model built with [build123d](https://github.com/gumyr/build123d).
