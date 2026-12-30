# Car Traction Control on a Desk (CAN Bus & HIL Prototype)

A small desk-sized version of a car's **Traction Control (TC)** system. When a car's tires start spinning too fast on a wet or icy road, this hardware automatically dials back engine power so the tires can grip again.

![Test results showing wheel speeds, slip, and automatic power reduction](results/hil_results.png)

## What is this? (In plain English)

Think of trying to run on a wet bathroom floor. If you push off too hard, your shoes just slide in place instead of moving you forward. The moment you ease up slightly, your shoes grip the floor again and you actually speed up.

Modern cars do that automatically using **Traction Control**. Instead of risking a real car to test traction-control code, engineers plug the real car computer into a fake car running on a laptop. That setup is called **Hardware-in-the-Loop (HIL)**—real brain, real car wires, pretend road.

## How it works

Everything connects in a loop, just like inside a real car:

```text
Your Laptop (pretend car & road)
   |  USB cable
   v
Board 1 — Translator (turns laptop messages into car messages)
   |  2 twisted wires (the car's shared "group chat" cable)
   v
Board 2 — TC Brain (spots wheelspin & decides how much power is safe)
```

1. **The laptop sends wheel speeds:** For example, *"Front wheels: 80 km/h, rear wheels: 100 km/h, driver is flooring the gas (100%)."*
2. **Board 1 translates it** and sends it down two twisted wires (called a **CAN bus**—the same kind of shared network real cars use so dozens of parts don't need dozens of separate cables).
3. **Board 2 (the TC brain)** compares the front wheels (which just roll along the road) to the rear wheels (which are pushed by the engine). Since the back tires are spinning `25%` faster than the road, they are slipping—so Board 2 sends back a reply: *"Only give the wheels `48%` power!"*
4. **The laptop checks the reply**, measures how fast the round trip took, and plots the result.

## The rules inside the TC brain

Instead of slamming the engine straight off (which would violently jerk the car), it smoothly adjusts power:

- **Starting from a stop (under `5 km/h`):** Normal percentage math breaks near zero speed. In the current `ecu_node.ino` firmware, launch control protects against spinning off the line if the rear wheels jump more than `3 km/h` ahead of the front wheels.
- **Normal driving (under `12%` wheelspin):** Tires actually grip best with a tiny bit of stretch, so TC leaves power at `100%`.
- **Wheelspin (`12%` to `32%` slip):** The faster the rear wheels spin, the lower TC turns the power knob—smoothly stepping down to a **`20%` minimum** so the engine never stalls.
- **Back on dry road:** The moment wheelspin drops below `12%`, TC hands `100%` power right back.

## What the graph above shows

The graph records a **12-second fake skid test** run through the real hardware boards:

- **Gray area (`0–2 s`):** Slow takeoff under `5 km/h`. Power stays at `100%` during this gentle start.
- **White area (`2–5.7 s`):** Normal cruising with good grip (`80 km/h`). Power stays at `100%`.
- **Pink area (`5.7–10.5 s`):** Simulated wheelspin. The orange rear-wheel line pulls far ahead of the blue front-wheel line, and the green line (approved power) smoothly drops down to `20%`—then climbs right back to `100%` once the tires slow down.

**Test scorecard:**
- **Messages completed:** `120 out of 120` (nothing lost or timed out)
- **Wire / communication errors:** `0`
- **Speed:** `8.82 ms` average round trip (`6.17` to `10.30 ms`)—faster than one tenth of a blink of an eye.

## What's in this folder

- `firmware/ecu_node/` — Code for the **TC brain** board (decides when to cut power).
- `firmware/hil_bridge/` — Code for the **translator** board (connects the laptop to the car wires).
- `scripts/hil_test.py` — Runs the 12-second test, saves the log, and draws the graph above.
- `scripts/hil_closed_loop.py` — *(v2 upgrade)* A simple car + tire physics simulation so power cuts actually slow the rear wheels down (also works without hardware using `--sim-only`).
- `results/` — Saved spreadsheet data (`hil_log.csv`) and the plotted graph (`hil_results.png`).

## Try it yourself

Install the two Python packages needed:

```bash
pip install pyserial matplotlib
```

With the two ESP32 boards wired and plugged in (`COM9` bridge, `COM6` TC brain):

```bash
python scripts/hil_test.py
```

Running the closed-loop physics simulation **without** any hardware (once `scripts/hil_closed_loop.py` is in your repo):

```bash
python scripts/hil_closed_loop.py --sim-only
```

---

<details>
<summary><b>Technical Details (for engineers & reviewers)</b></summary>

### Hardware & Wiring

| Component | Details |
| :--- | :--- |
| Bridge Node (`COM9`) | 38-pin ESP32 (`V5->VCC`, `G5->CS`, `G18->SCK`, `G19<-SO` via divider, `G23->SI`) |
| ECU Node (`COM6`) | 30-pin ESP32 (`VIN->VCC`, `D5->CS`, `D18->SCK`, `D19<-SO` via divider, `D23->SI`) |
| CAN Transceivers | Two MCP2515 + TJA1050 modules (`8.000 MHz` crystal, 5 V supply) |
| Logic Level Shifting | Two 3x `1 kOhm` resistor dividers (`1 kOhm` top / `2 kOhm` bottom) on `SO` (`MISO`): `5 V -> ~3.33 V` |
| Ground & Bus Termination | Common `GND` rail; `J1` headers bridged on both modules (`63 Ohm` measured across `H`-`L`, `60 Ohm` nominal) |
| Firmware Library | `autowp-mcp2515` at `500 kbps` CAN, `1 MHz` SPI (`100 kHz` fallback if breadboard capacitance causes drops) |

### CAN Frame Protocol (500 kbps, Standard 11-bit IDs)

**`0x100` — Telemetry Command (`COM9 -> COM6`, 8 bytes)**
| Byte(s) | Signal | Type / Scale |
| :--- | :--- | :--- |
| `0-1` | `vFront` | `uint16` big-endian, `0.1 km/h` |
| `2-3` | `vRear` | `uint16` big-endian, `0.1 km/h` |
| `4` | `throttleReq` | `uint8`, `0-100%` |
| `5` | `seq` | `uint8` rolling counter for RTT tracking |
| `6-7` | Reserved | `0x00` |

**`0x200` — Torque Limiter Response (`COM6 -> COM9`, 8 bytes)**
| Byte(s) | Signal | Type / Scale |
| :--- | :--- | :--- |
| `0` | `torqueOut` | `uint8`, `0-100%` approved torque |
| `1-2` | `slip` | `int16` big-endian, `0.1%` |
| `3` | `flags` | `bit 0`: cut active, `bit 1`: low-speed mode (`<5.0 km/h`), `bit 2`: launch control cut (v2 firmware) |
| `4` | `seqEcho` | `uint8` echoed sequence counter |
| `5-7` | Reserved | `0x00` |

### Control Law (`COM6` ECU)

$$\text{slip} = \frac{v_{\text{rear}} - v_{\text{front}}}{v_{\text{front}}} \times 100\%$$

- **Low-speed / launch protection (`vFront < 5.0 km/h`):** v2 `ecu_node.ino` caps torque linearly when `vRear - vFront` exceeds `3.0 km/h`, reaching the `20%` torque floor at `12.0 km/h` excess (`flags |= 0x04`). *(Note: the v1 `hil_test.py` plot above kept `vRear - vFront = 1.0 km/h` at launch, so no launch cut occurred in that capture.)*
- **Traction control (`vFront >= 5.0 km/h`):** Linear torque cap from `100%` down to `20%` (`80%` max cut) across `12.0%` to `32.0%` slip.
- **Output clamp:** `torqueOut = min(throttleReq, torqueCap)`.

### Verified Test Checkpoints (`hil_test.py`, 12 s Synthetic Run)

- **Frames & timeouts:** `120/120` received, `0` timeouts.
- **Bus errors (`EFLG`):** `Max EFLG = 0` across all frames.
- **Round-trip latency (PC -> USB -> CAN -> ECU -> CAN -> PC):** `6.17 ms` min / `8.82 ms` avg / `10.30 ms` max.
- **Key rows:**
  - `0.0-1.9 s` (`<5 km/h`): `LOW SPD`, `torqueOut = 100%`.
  - `9.1-9.4 s` (`38.1% -> 32.5%` slip): clamped at `20%` floor.
  - `9.8 s` (`vF=80.0`, `vR=100.0`, `25.0%` slip): `torqueOut = 48%` (`TC CUT`).
  - `10.5 s` (`11.8%` slip): exits `TC CUT`, recovers to `100%` (`OK`).

### Debugging & Engineering Notes

- **5 V to 3.3 V `MISO` protection:** Added `1 kOhm / 2 kOhm` dividers (`~3.33 V`) on each module's `SO` line to protect ESP32 inputs.
- **Faulty spliced harness:** Intermittent `CANSTAT=0xB9/0xF6/0x0` and `reset=1` SPI failures traced back to loose mid-air spliced jumpers; solid wires stabilized `CANSTAT=0x80 CANCTRL=0x87` and `INIT 0 0 0`.
- **Missing `J1` terminator caps:** Bridged each module's `J1` pin pair with a jumper loop (`63 Ohm` measured across `H`-`L`).
- **SPI clock tuning:** Set `autowp-mcp2515` SPI clock to `1 MHz` for clean edges across the resistive dividers.
- **Upload mode fix:** Holding `BOOT` during `Connecting...` resolved `Wrong boot mode detected (0x13)`.

</details>

## What's next

- Run the full closed-loop car physics test (`scripts/hil_closed_loop.py`) on hardware so the ECU's torque cuts physically stop the rear wheels from spinning.
- Add CAN fail-safes (watchdog timeout if messages stop arriving, rolling counter checks, and a checksum byte).
- Connect live wheel-speed telemetry from **Assetto Corsa** over shared memory and feed the cut back into the game via `vJoy`.
