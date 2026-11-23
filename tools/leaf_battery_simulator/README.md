# Nissan LEAF battery simulator

Turns a spare ESP32 CAN board into a fake Nissan LEAF battery controller (LBC). Connect it to a Battery-Emulator set to **Nissan LEAF battery** and you can test the whole setup on the bench, with no real pack connected: the web UI, the inverter side, events, DTC readout and the degradation (SOH) reset.

The pack behaves plausibly rather than exactly: the state of charge follows the current you set, cell voltages follow an open-circuit curve with a resistive drop, and power limits derate at the SOC and temperature extremes. Everything can be changed live from the serial console.

## What you need

A **second** ESP32 that can talk CAN, in one of two ways, chosen with `USE_MCP2515` at the top of the sketch:

- `USE_MCP2515 1` (the default): an **ESP32 DevKit with an MCP2515 CAN module** on SPI, wired as below.
- `USE_MCP2515 0`: the ESP32's built-in CAN controller with a 3.3 V transceiver. That means a LilyGo T-CAN485, a Stark CMR, or a DevKit with an SN65HVD230 module on GPIO 27 (TX) and 26 (RX).

The bus runs at 500 kbit/s, the LEAF EV-CAN rate. It needs 120 Ω of termination at each end, which here means on both boards.

## Wiring an ESP32 DevKit to an MCP2515 module

These are the pins the Battery-Emulator's own DevKit build uses for its MCP2515 add-on.

| MCP2515 module | ESP32 DevKit | Notes |
| --- | --- | --- |
| VCC | **5V / VIN** | The module's TJA1050 transceiver needs 5 V; it does not work reliably from 3.3 V |
| GND | GND | |
| CS | GPIO 18 | |
| SO | GPIO 19 | Through a voltage divider, see below |
| SI | GPIO 21 | |
| SCK | GPIO 22 | |
| INT | GPIO 23 | Through a voltage divider, see below |

On the CAN side:

| MCP2515 module | Battery-Emulator board |
| --- | --- |
| CAN H | CAN H |
| CAN L | CAN L |

- **Termination:** fit the 120 Ω termination jumper on the module, usually marked J1 next to the screw terminal. The two boards are the two ends of the bus, so the Battery-Emulator board needs its termination too.
- **Ground:** if the two boards are not powered from the same USB hub or supply, also connect GND between them.

**Why the dividers.** Powered from 5 V, the MCP2515 also drives its SO and INT outputs to 5 V, and the ESP32's pins are rated for 3.3 V. Bring each of those two lines down to 3.3 V with two resistors:

```
module SO  ──[ 1 kΩ ]──┬── GPIO 19          module INT ──[ 1 kΩ ]──┬── GPIO 23
                       │                                            │
                    [ 2 kΩ ]                                     [ 2 kΩ ]
                       │                                            │
                      GND                                          GND
```

(2.2 kΩ in place of 2 kΩ works as well.) The lines going the other way (CS, SI, SCK) can be wired directly. The ESP32's 3.3 V is slightly below what a 5 V MCP2515 is specified to read as high, but it is read correctly in practice. If you have level-shifter boards (for example two 4-channel BSS138 boards), putting all five SPI and INT lines through them avoids both concerns.

**Check the crystal.** The metal can on the module is printed with its frequency, usually 8.000 MHz and sometimes 16.000. The sketch measures it at startup and prints the result. If you know the value, you can set `MCP2515_QUARTZ_HZ` instead.

**Simplest alternative:** an SN65HVD230 module (3.3 V, a few euro) on the DevKit's built-in CAN avoids the level question entirely. Wire its CTX to GPIO 27, CRX to GPIO 26 and VCC to 3.3V, and set `USE_MCP2515 0`.

## Flashing

1. Open `leaf_battery_simulator.ino` in the Arduino IDE. The two `LeafBatterySimulator` files in the same folder are picked up automatically.
2. For the MCP2515, install the **ACAN2515** library by Pierre Molinaro: *Tools → Manage Libraries*, search for `ACAN2515`. It isn't needed with `USE_MCP2515 0`.
3. Check the settings at the top of the sketch: `USE_MCP2515`, then the pins for that option. For a LilyGo T-CAN485 the built-in CAN defaults fit as they are; for a Stark CMR set `CAN_SE_PIN` and `BOOST_EN_PIN` to `-1`.
4. Choose the board **ESP32 Dev Module** and upload.
5. Open the serial monitor at **115200 baud**, set to send a newline. At startup it should print `MCP2515 found` and the crystal frequency; then type `help`.

If it prints `No MCP2515 answering on SPI`, the chip did not reply over SPI at all. Check the SCK, SI, SO and CS wiring, the 5 V supply and the ground. Nothing on the CAN side can cause this message.

> **Don't build this with PlatformIO in the same core directory as the main firmware.** The main firmware's pioarduino platform shares one copy of the precompiled framework libraries between all projects, and it rebuilds that copy with its own settings. A second project in the same core either fails to link, or swaps out packages the main firmware then has to reinstall. The Arduino IDE keeps its own ESP32 core and avoids the problem.

## Setting up the Battery-Emulator

- Battery type: **Nissan LEAF battery**, on the native CAN interface.
- Any inverter protocol works. To see the battery values, watching the web UI is enough.

Within a second the simulator's `status` should show frames received from the VCM. That is the Battery-Emulator keeping the "pack" awake. Within about 20 s the battery info page should show every polled value, including the serial number `SIMULATOR0000001`, so a screenshot can't be mistaken for a real pack.

## Commands

| Command | Effect |
| --- | --- |
| `status` | Full state, CAN bus health and traffic counters |
| `watch <s>` | One-line summary every *s* seconds, `0` to stop |
| `pack <24\|24a\|30\|40\|62>` | 24 = ZE0, 24a = AZE0 24 kWh, 30 = AZE0, 40 and 62 = ZE1 |
| `soc <0-100>` | State of charge in % |
| `current <A>` | Positive charges, negative discharges. SOC follows unless held |
| `hold <on\|off>` | Freeze SOC whatever the current |
| `temp <C> [spread]` | Pack temperature, and the spread between the coldest and warmest sensor |
| `soh <pct> [published]` | Real SOH, and the SOH the LBC reports (defaults to the same) |
| `cell <1-96> <mV>` | Offset one cell from the rest |
| `spread <mV>` | Re-randomise every cell's offset within ±mV |
| `rint <mOhm>` | Resistance per series cell |
| `12v <V>` | 12 V battery voltage as the LBC measures it |
| `insulation <kOhm>` | HV isolation resistance |
| `failsafe <0-7>` | 0 normal, 4 caution lamp, 5-7 caution plus stop requests |
| `relaycut <0-3>` | Request that the contactors open |
| `interlock <on\|off>` | HVIL closed or open |
| `balance <off\|active\|hold>` | Balancing shunt behaviour |
| `silent <on\|off>` | Stop transmitting, as an LBC that has lost power |
| `badcrc <on\|off>` | Corrupt the CRC of 0x1DB, 0x1DC and 0x55B |
| `seckey <ok\|reject>` | Outcome of the security key check in the SOH reset |
| `dtc list` / `dtc clear` / `dtc add <hex> [status]` | Stored DTCs, e.g. `dtc add C10000` for U1000 |
| `defaults` | Restore every default, keeping the pack selection |

## Things worth trying

| Try | You should see |
| --- | --- |
| `current -100` | SOC dropping in the web UI, and pack voltage sagging under load |
| `soc 3` | Discharge power derating towards zero; at 0 % the battery-empty event |
| `soc 100` | Charge power limited to zero and the battery-full event |
| `temp -5` | Charge power cut hard, discharge reduced |
| `cell 17 -450` | The cell deviation event, and cell 17 standing out on the cell monitor page |
| `12v 10.5` | The 12 V low event |
| `failsafe 4` | The battery caution event |
| `interlock off` | The HVIL failure event, when *Interlock required* is ticked in the settings |
| `silent on` | The CAN battery missing event, after the alive timeout |
| `badcrc on` | The CAN error counter climbing, while values stay frozen |
| `dtc add C10000`, then *Read DTC* | U1000 listed on the battery info page; *Erase DTC* empties the list on both sides |
| `pack 30`, `soh 80`, then the SOH reset | The published SOH goes back to 100 %, while the SOH the firmware reports stays at 80 %, because it is derived from the measured capacity |
| `balance active` / `balance hold` | Balancing classified as active or blocked. This needs 16 polls of group 0x06, so allow about a quarter of an hour |

The Battery-Emulator only ever upgrades its idea of the pack generation (ZE0 → AZE0 → ZE1). After switching `pack` to an older generation, reboot it.

## What is simulated

- **Broadcasts:** 0x1DB (current, voltage, flags), 0x1DC (power limits), 0x55B (SOC), 0x5BC (GIDs, SOH, ZE0 temperature), 0x5C0 (AZE0 temperatures), and 0x59E / 0x1ED so the generation is detected.
- **Diagnostics on 0x79B → 0x7BB, with ISO-TP flow control:** groups 0x01, 0x02 (cells), 0x04 (temperatures), 0x06 (balancing), 0x61 (health), 0x62 (charge counters), 0x83 (part number) and 0x84 (serial number), DTC read (19 02) and clear (14), and the degradation reset sequence.

Not simulated: the usage histograms (sent empty), the battery heater, interaction with the LEAF charger (PDM), and ISO-TP separation time (frames go out back to back). The security key is not checked against the seed; `seckey reject` stands in for a wrong key.

## Tests

The simulator is plain C++ with no Arduino dependency. `test/battery/NissanLeafSimulatorTest.cpp` connects it straight to the firmware's `NissanLeafBattery` driver and checks that everything the simulator sends decodes to the expected values, on all five pack types. A change to either side that breaks the protocol fails those tests.
