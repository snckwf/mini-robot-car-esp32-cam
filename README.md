# Mini robot car with ESP32 and ESP32-CAM: drive it from your phone with live video, or let it roam on its own

> 📖 **Full article with step-by-step explanations (in Italian):**  
> **[Mini robot car with ESP32 and ESP32-CAM - www.emgi.it](https://www.emgi.it/2026/12/08/mini-robot-car-esp32-cam-video-autonomo/)**
>
> More electronics, Arduino, ESP32, Home Assistant and 3D printing projects at **[www.emgi.it](https://www.emgi.it)**

![Mini robot car with ESP32 and live video](images/cover.png)

> 🚧 **Work in progress.** The shell is designed and checked in CAD (no collisions with the parts, screws and inserts checked one by one) and both firmwares compile without errors, but the robot **has not been printed or tested on real hardware yet**. Images are FreeCAD renders. The STL files will still change before the final version. Photos, a video and the fixes found on the bench will follow.

A small **two-wheel robot** with a **roller-shaped body** as wide as its wheels and a **turning head** carrying an **HC-SR04** ultrasonic sensor and an **ESP32-CAM**. You drive it from the phone browser with an on-screen joystick while watching the **live video**, or switch to **autonomous mode**: when it finds an obstacle it stops, looks left and right and takes the clearer way. An **ESP32 DevKit** is the brain (motors, sensor, servo, battery, web page); the ESP32-CAM only streams video. The robot creates its own WiFi network: no router, no Internet, no app.

## What it does

- **MANUAL**: joystick on the phone page with the ESP32-CAM video on top; differential drive with soft ramps, curves and spin in place
- **collision guard** in manual mode too: with the head centred, forward is blocked under 20 cm
- **AUTONOMOUS**: drives forward; under 25 cm it stops, backs up, looks left and right and turns to the clearer side
- **turning head** on an MG90S servo, 3 positions (left, centre, right), three buttons on the page: the video turns with it
- **failsafe**: motors stop half a second after the phone loses the link or the page is closed
- **battery** shown on the page; stops under 6.4 V at rest and 6.2 V under load to protect the 18650 cells
- **single driver**: with two phones open, the first one moving the joystick drives, the other shows "ALTRO PILOTA"; STOP works from all
- CAM flash light, **"Riavvia video"** (restart video) button and automatic restart of a frozen stream
- **calibration** from the page (straight-line trim, speeds, minimum PWM, head angles), saved in the ESP32 flash

## Hardware

| Part | Qty | Notes |
|---|---|---|
| ESP32 DevKit 30 pin (WROOM-32) | 1 | brain: motors, sensor, servo, battery, web page |
| ESP32-CAM AI-Thinker (OV2640) | 1 | video only; the MB board is only for programming |
| TT gear motor 3–6 V 1:48 | 2 | the yellow kit ones |
| 65 mm wheel rims for TT motors | 2 | without the original rubber: TPU tyres are printed |
| L298N driver | 1 | 5V, ENA and ENB jumpers removed |
| HC-SR04 | 1 | on the head, ECHO through a 1k/2k divider |
| MG90S servo | 1 | turns the head |
| 18650 cells + 2×18650 holder with switch | 2 + 1 | 2S pack, 6.4–8.4 V; matched cells at the same charge |
| USB-C 2S 4A charger module | 1 | charges only: no discharge or short protection |
| Waterproof USB-C panel socket, 2 wires | 1 | at the back, for the charging cable |
| LM2596 step-down set to 5.0 V | 1 | DevKit, CAM, sensor, servo, L298N logic |
| Ø15 mm balls | 2 | rear casters, in printed cages |
| Capacitors 470 µF, 100 µF, 100 nF ×2; resistors 1k, 2k, 100k, 33k, 10k ×2 | – | CAM, servo, motors; ECHO, battery reading, ENA/ENB pull-downs |
| M3 heat-set inserts, M3×20 and M2×6 screws | 4 + 4 + 2 | shell and head |
| PLA or PETG + TPU 95A | ~200 g + 20 g | shell, head, plate; tyres in TPU |

## Wiring

| Signal | ESP32 DevKit | Notes |
|---|---|---|
| L298N ENA / IN1 / IN2 (left motor) | GPIO25 / 26 / 27 | 20 kHz PWM; 10 kΩ ENA → GND |
| L298N ENB / IN3 / IN4 (right motor) | GPIO33 / 14 / 13 | 10 kΩ ENB → GND |
| HC-SR04 TRIG / ECHO | GPIO5 / GPIO18 | ECHO through a 1k/2k divider (5 V → 3.3 V) |
| MG90S servo signal | GPIO19 | powered from the LM2596 5 V, 100 µF at the connector |
| Battery | GPIO34 | divider 100k to pack +, 33k to GND |
| Status LED | GPIO23 | 330 Ω |
| 5 V | VIN | from the LM2596; star ground near the pack |

```
2x18650 (6.4-8.4 V) -> switch -+-> L298N +12V -> left TT (OUT1/2), right TT (OUT3/4)
                               +-> LM2596 5.0 V -> DevKit VIN, ESP32-CAM 5V (+470 uF), HC-SR04, servo (+100 uF), L298N +5V logic
                               +-> 100k/33k divider -> GPIO34
USB-C socket (5 V) -> 2S 4A charger -> pack (before the switch)
```

The ESP32-CAM has no data wires to the DevKit: only 5 V and GND, it talks over WiFi.
⚠️ Remove the L298N **5V jumper** (its regulator overheats and drops out under 7 V). With ENA/ENB jumpers removed, the 10 kΩ pull-downs keep the motors still while the ESP32 resets.
🔋 The 2S charger **does not protect** the cells: the firmware stops at 6.4 V; add a fuse on the pack + and use matched cells.

## Shell

Hand-drawn shape, modelled in FreeCAD with a parametric macro: a **Ø65 mm roller** (same as the wheels), 164 mm long, with the wheels on its end faces. The back of each TT motor sits in a **tail**; the two tails are joined by a concave back, with a **ball caster** under each tail (4-point stance). No right angles: the side profile is a **teardrop**. About 117 × 222 × 138 mm. Diamond vents on the front (all 45° edges, no supports), open head tilted 12° up with a mount for an external SMA antenna, waterproof USB-C charging socket in the middle of the back. The shell splits at the wheel axis into base and top, joined by 4 M3×20 screws from below into heat-set inserts.

| File | Part | Print |
|---|---|---|
| `mini_robot_car_01_base.stl` | base | upside down, supports "from build plate" inside only |
| `mini_robot_car_02_coperchio.stl` | top | split plane on the bed, supports "from build plate" inside only |
| `mini_robot_car_03_testa.stl` | head bracket | flat, no supports |
| `mini_robot_car_04_prolunga_albero.stl` | servo shaft extension | standing, no supports |
| `mini_robot_car_05_tappo_sfera_x2.stl` | ball cage cap ×2 | standing, no supports |
| `mini_robot_car_06_piano_elettronica.stl` | electronics plate | flat, no supports |
| `07_pneumatico_tpu.stl` | TPU tyre ×2 (65 × 26 mm, herringbone) | axis vertical, TPU 95A, 3 perimeters, 15 % gyroid |
| `08_anello_prova_tpu.stl` | TPU fit test ring (3 g) | print it first to check the fit on your rims |

STEP files of every part are in [`step/`](step/).

![Side view, teardrop profile](images/side.png)
![Electronics inside the shell](images/electronics.png)
![Cutaway](images/cutaway.png)
![Charging socket](images/charging-socket.png)
![TPU tyre and test ring](images/tpu-tyre.png)

## Firmware

Two sketches in [`firmware/`](firmware/), ESP32 Arduino core 3.3.x, library **WebSockets** (Links2004).

- `mini_robot_car/` (*ESP32 Dev Module*): access point, web page, WebSocket commands (~20 Hz joystick, status 5 times per second), state machine FERMO / MANUALE / AUTONOMO / BATTERIA SCARICA, all with `millis()`, no `delay()`. Motors and servo on the core LEDC PWM.
- `mini_robot_car_cam/` (*AI Thinker ESP32-CAM*): joins the robot network and streams MJPEG (640×480, up to 15 fps) to one phone at a time, non-blocking send, WiFi power 11 dBm.

Copy `secrets.example.h` to `secrets.h` in **both** sketch folders and set the same network name and password (at least 8 characters).
Serial 115200 (same commands as the page): `T left right ms` motor test, `M 0/1/2` mode, `H 1/0/-1` head, `C name value` + `W` calibration, `?` status.

> Code comments, file names and on-screen texts are in Italian (e.g. `testa` = head, `pagina` = page, `taratura` = calibration).

💡 **You don't need to know how to program: ask Claude.** Attach the firmware to a chat with Claude and ask for help preparing `secrets.h`, compiling, uploading and running the bench tests, one step at a time.

## Status

- ✅ design, wiring and parts
- ✅ FreeCAD shell checked in CAD, first errors found and fixed
- ✅ DevKit and CAM firmware written, reviewed and compiled
- ⏳ caliper measurements of the real parts and last shell tweaks
- ⏳ bench tests, printing, assembly and floor test

Last modified: 08/12/2026

## License

- Code: [MIT](LICENSE)
- 3D models, diagrams and images: [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)

---

**Author:** Massimiliano Sandrin - **[eMGi.it](https://www.emgi.it)** · Questions and comments below the article on the website.
