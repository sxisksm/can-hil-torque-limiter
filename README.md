# Dual-Node ESP32 CAN Bus & HIL Torque Limiter

A two-node 500 kbps CAN bus Hardware-in-the-Loop (HIL) traction-control prototype built with two ESP32 microcontrollers and MCP2515/TJA1050 transceivers. A Python host streams wheel-speed and throttle telemetry over USB to a bridge node (`COM9`), which forwards CAN frames to an independent ECU node (`COM6`). The ECU computes wheel slip in real time, applies a proportional torque cut, and returns the approved torque command over CAN.

![HIL Torque Limiter Test Results](results/hil_results.png)

## Architecture

```text
PC (Python / hil_test.py)
   |  USB Serial @ 115200 baud
   v
ESP32 Bridge Node (38-pin, COM9) -- MCP2515/TJA1050 (8 MHz, 5V)
   |  Twisted CAN_H / CAN_L @ 500 kbps (63 ohm measured termination)
   v
ESP32 ECU Node (30-pin, COM6)    -- MCP2515/TJA1050 (8 MHz, 5V)
```

## Hardware & Wiring

| Component | Details |
| :--- | :--- |
| Bridge Node (`COM9`) | 38-pin ESP32 (`V5`->`VCC`, `G5`->`CS`, `G18`->`SCK`, `G19`<-`SO` via divider, `G23`->`SI`) |
| ECU Node (`COM6`) | 30-pin ESP32 (`VIN`->`VCC`, `D5`->`CS`, `D18`->`SCK`, `D19`<-`SO` via divider, `D23`->`SI`) |
| CAN Transceivers | Two MCP2515 + TJA1050 modules (`8.000 MHz` crystal, 5 V supply) |
| Logic Level Shifting | Two 3x `1 kOhm` resistor dividers (`1 kOhm` top / `2 kOhm` bottom) on `SO` (`MISO`): `5 V -> ~3.33 V` |
| Ground & Bus Termination | Common `GND` rail; `J1` headers bridged on both modules (`63 Ohm` measured across `H`-`L`, `60 Ohm` nominal) |
| Firmware Library | `autowp-mcp2515` at `500 kbps` CAN, `1 MHz` SPI (`100 kHz` fallback if breadboard capacitance causes SPI drops) |

## CAN Frame Protocol (500 kbps, Standard 11-bit IDs)

### `0x100` — Telemetry Command (`COM9` -> `COM6`, 8 bytes)
| Byte(s) | Signal | Type / Scale |
| :--- | :--- | :--- |
| `0-1` | `vFront` | `uint16` big-endian, `0.1 km/h` |
| `2-3` | `vRear` | `uint16` big-endian, `0.1 km/h` |
| `4` | `throttleReq` | `uint8`, `0-100%` |
| `5` | `seq` | `uint8` rolling counter for RTT tracking |
| `6-7` | Reserved | `0x00` |

### `0x200` — Torque Limiter Response (`COM6` -> `COM9`, 8 bytes)
| Byte(s) | Signal | Type / Scale |
| :--- | :--- | :--- |
| `0` | `torqueOut` | `uint8`, `0-100%` approved torque |
| `1-2` | `slip` | `int16` big-endian, `0.1%` |
| `3` | `flags` | `bit 0`: TC cut active, `bit 1`: low-speed inhibit (`<5.0 km/h`) |
| `4` | `seqEcho` | `uint8` echoed sequence counter |
| `5-7` | Reserved | `0x00` |

## Control Law (`COM6` ECU)

$$\text{slip} = \frac{v_{\text{rear}} - v_{\text{front}}}{v_{\text{front}}} \times 100\%$$

- **Low-speed inhibit:** Disabled below `5.0 km/h` (`torqueOut = throttleReq`).
- **Threshold & proportional ramp:** From `12.0%` to `32.0%` slip, torque cap ramps linearly from `100%` down to `20%` (max `80%` cut floor).
- **Output clamp:** `torqueOut = min(throttleReq, torqueCap)`.

## Measured Verification (12 s Synthetic Wheel-Slip Run)

- **Frames & timeouts:** `120/120` received, `0` timeouts.
- **Bus errors (`EFLG`):** `Max EFLG = 0` across all frames (no bus-off, warning, or overflow flags).
- **Measured RTT (PC -> USB -> CAN -> ECU -> CAN -> PC):** `6.17 ms` min / `8.82 ms` avg / `10.30 ms` max.
- **Key checkpoints:**
  - `0.0-1.9 s` (`<5 km/h`): `LOW SPD` inhibit active, `torqueOut = 100%`.
  - `9.1-9.4 s` (`38.1% -> 32.5%` slip): clamped cleanly at `20%` torque floor.
  - `9.8 s` (`vF=80.0`, `vR=100.0`, `25.0%` slip): `torqueOut = 48%` (`TC CUT`).
  - `10.5 s` (`11.8%` slip): exits `TC CUT`, recovers cleanly to `100%` (`OK`).

## Debugging & Engineering Notes

- **5 V to 3.3 V `MISO` protection:** TJA1050/MCP2515 modules run at 5 V, so each `SO` line uses a `1 kOhm / 2 kOhm` voltage divider (`~3.33 V`) to stay within ESP32 GPIO limits.
- **Faulty spliced harness isolation:** Intermittent `CANSTAT=0xB9/0xF6/0x0` and `reset=1` SPI failures traced back to loose mid-air spliced jumper wires; replacing them with solid conductors stabilized `CANSTAT=0x80 CANCTRL=0x87` and `INIT 0 0 0`.
- **Missing `J1` terminator caps:** Modules shipped without jumper caps on `J1`; bridging each module's own `J1` pin pair with a single jumper loop brought measured `H`-`L` bus resistance to `63 Ohm`.
- **SPI speed tuning:** Lowering `autowp-mcp2515` SPI clock to `1 MHz` preserved clean edges across the resistive dividers.
- **ESP32 upload recovery:** Holding `BOOT` during `Connecting...` resolved `Wrong boot mode detected (0x13)` during flashing.

## Running the Test

```bash
pip install pyserial matplotlib
python scripts/hil_test.py
```

Outputs `results/hil_log.csv` and `results/hil_results.png`.

## Next Planned Upgrade

- Stream live wheel speeds from Assetto Corsa shared memory into `COM9` and feed `torqueOut` back via `vJoy` for full closed-loop vehicle physics HIL.
