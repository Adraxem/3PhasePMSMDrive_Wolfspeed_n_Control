# XM3 SiC Inverter — Field-Oriented Control Firmware (TI C2000 F28379D)

Closed-loop **field-oriented control (FOC)** firmware for a Wolfspeed **CRD300DA12E-XM3** 3-phase SiC inverter driving a PMSM, running on a **TI TMS320F28379D** (Delfino) DSP.

This project starts from Wolfspeed's open-loop XM3 evaluation example (V1.3, 2020) and extends it into a complete motor drive: dq-axis current regulation, an outer speed loop, DPWM-Min space-vector modulation, absolute rotor position acquisition from a TMR angle sensor over SPI + DMA, and an extended CAN command/telemetry protocol for a host-side GUI.

> ⚠️ **High-voltage hardware.** This firmware commands a 1200 V-class SiC inverter with a DC bus typically at 350 V. Incorrect gains, a misaligned rotor angle, or an inverted current-sensor sign can produce a shoot-through or an uncontrolled torque transient. Read [Commissioning](#commissioning) before applying bus voltage.

---

## Table of contents

- [Provenance and attribution](#provenance-and-attribution)
- [Hardware](#hardware)
- [What this adds over the upstream example](#what-this-adds-over-the-upstream-example)
- [Repository layout](#repository-layout)
- [Control architecture](#control-architecture)
- [Operating modes](#operating-modes)
- [CAN protocol](#can-protocol)
- [Rotor position pipeline (TMR + SPI + DMA)](#rotor-position-pipeline-tmr--spi--dma)
- [Machine parameters and tuning](#machine-parameters-and-tuning)
- [Building](#building)
- [Commissioning](#commissioning)
- [Known issues and limitations](#known-issues-and-limitations)
- [License](#license)

---

## Provenance and attribution

This repository contains two layers of authorship, kept deliberately visible:

| Layer | Author | Scope |
|---|---|---|
| Upstream V1.0 – V1.3 (2019–2020) | **Matthew Feurtado** (`mfeurtado`), Wolfspeed | XM3 evaluation example: gate-driver control, ADC front end, eCAP RTD temperature sensing, CAN status/feedback framing, open-loop sine PWM |
| Fork V2.1 – V3.0 (2026) | **Ardacan Yildiz** (`A.Y.`) | FOC current control, speed control, DPWM-Min SVPWM, TMR angle sensor over SPI/DMA, extended CAN command and telemetry channels |

The original Wolfspeed source is included unmodified where possible so the delta is auditable. Every line added or changed in the fork carries an inline `-A.Y` or `CAVES MOD` marker, and `main.c` (untouched upstream V1.3) is retained alongside the fork's mains for direct comparison.

Third-party components: TI **C2000Ware driverlib** and `device/` support files, © Texas Instruments, BSD-3-Clause.

---

## Hardware

| Item | Part |
|---|---|
| Power stage | Wolfspeed CRD300DA12E-XM3, 3-phase SiC inverter (XM3 module) |
| Controller | TI TMS320F28379D (LAUNCHXL-F28379D or on-board controller) |
| Rotor position | TAD4140-BAAA TMR absolute angle sensor, SPI |
| Phase currents | LEM LF 510-S Hall-effect transducers (on-board) |
| Module temperature | NTC → frequency-modulated signal, read by eCAP1–3 |
| Host link | CAN 2.0A @ 500 kbit/s, Vector CAN interface / Python GUI |
| Motor | 2-pole-pair interior PMSM (see [Machine parameters](#machine-parameters-and-tuning)) |

Pin assignment for the added SPI interface:

| Signal | GPIO | Note |
|---|---|---|
| SPISIMOA (MOSI) | 58 | |
| SPISOMIA (MISO) | 59 | |
| SPICLKA | 60 | 5 MHz, SPI mode 0 (CPOL=0, CPHA=0) |
| TMR chip select | 61 | **Manual GPIO**, not hardware `SPISTE` — raised by the DMA end-of-transfer ISR |

---

## What this adds over the upstream example

| Area | Upstream V1.3 | This fork |
|---|---|---|
| Modulation | Open-loop sinusoidal PWM, up-down count | **DPWM-Min SVPWM**: αβ → sector → `Dx`/`Dy` duty synthesis, one clamped phase per sector |
| Current control | None (voltage/modulation-index command only) | **dq PI current regulators** with cross-coupling decoupling (`ωL_q i_q`, `ωL_d i_d`), back-EMF feedforward (`ωλ_pm`), circular voltage-limit saturation at `0.55·V_dc` and back-calculation anti-windup |
| Speed control | None | Outer **speed PI** loop generating `i_q*`, with conditional-integration clamping against `Iq_max` |
| Rotor position | None | TAD4140 TMR sensor, **SPI FIFO + DMA CH5** non-blocking read, one-period latency compensated by `ω·T_s` |
| ADC triggering | Software-forced SOC | **EPWM1-SOCA hardware trigger** — current sampling locked to `TBCTR = 0`, coherent with the PWM carrier |
| Current sensor offsets | Not handled | Live-adjustable globals `Ia_offset` / `Ib_offset` / `Ic_offset` |
| CAN | Status + temperature/current/voltage feedback | Adds `0xFC` command frame (dq / speed references), `0xFB` RPM telemetry, `0xFA` dq feedback, and two mode bits in the control frame |
| ISR structure | PWM update only | TMR frame kick-off → current sampling → Clarke/Park → control → SVPWM → duty update, ordered so the SOCA conversions complete inside the ISR |

---

## Repository layout

```
Wolfspeed_Flash1.2/
├── main.c                                       # Upstream Wolfspeed V1.3, unmodified (reference)
├── main_prev.c                                  # Working snapshot, pre-FOC
├── main_DPWM_Min.c                              # DPWM-Min SVPWM, open loop
├── main_DPWM_Min_speed_control.c                # + speed loop, pre-GUI
├── main_DPWM_Min_speed_control_GUITEST.c        # V2.1 — CAN GUI, blocking TMR read (hardware-verified)
├── main_DPWM_Min_speed_control_GUITEST_v2.c     # V2.x iteration
├── main_DPWM_Min_speed_control_GUITEST_v3.c     # V3.0 — SPI FIFO + DMA TMR read  ← current
│
├── SPISetup.{c,h}                               # NEW — SPIA + DMA CH5 for the TMR sensor
├── CANSetup.{c,h}                               # Upstream + 3 added message objects
├── Analog.{c,h}                                 # Upstream + EPWM1-SOCA trigger change
├── Current.{c,h}   Voltage.{c,h}                # Upstream, unmodified
├── GATEDRIVER.{c,h}                             # Upstream, unmodified
├── TEMPERATURE.{c,h}                            # Upstream, unmodified
│
├── device/                                      # TI device support + driverlib (BSD-3-Clause)
├── 2837xD_FLASH_lnk_cpu1.cmd                    # Flash linker command file
├── 2837xD_RAM_lnk_cpu1.cmd                      # RAM linker command file
└── targetConfigs/TMS320F28379D.ccxml
```

**Only one `main_*.c` may be active per build configuration.** The others must be excluded from the build (right-click → *Exclude from Build* in CCS, or edit `excluding=` in `.cproject`). `main_DPWM_Min_speed_control_GUITEST_v3.c` is the current target.

---

## Control architecture

Everything time-critical runs in `epwm1ISR`, triggered once per PWM period (`T_s = 1/f_sw`, default 10 kHz → 100 µs):

```
epwm1ISR  (EPWM1 zero-match, every T_s)
│
├─ TMR_Read()                     kick off the next SPI frame; parse the previous one
│                                 (non-blocking, returns < 1 µs)
├─ T_s, K_iT_s, K_awT_s           recomputed from the CAN-adjustable f_sw
├─ i_a, i_b, i_c                  ADC results (EPWM1-SOCA triggered at TBCTR = 0), minus offsets
├─ ω                              differentiated mechanical angle, wrapped, → rad/s electrical
├─ θ = θ_TMR + ω·T_s              DMA angle is one period old; compensated
├─ Park transform                 (i_a,i_b,i_c) → i_d, i_q      [2/3 scaling]
│
├─ if speedControlMode:           speed PI → i_q*  (clamped to ±Iq_max, conditional integration)
├─ if closedLoopMode:             dq PI + decoupling + back-EMF feedforward → v_d*, v_q*
│                                 circular limit |v| ≤ 0.55·V_dc, anti-windup back-calculation
├─ else:                          v_d, v_q ← direct CAN commands (open loop), integrators held at 0
│
├─ Inverse Park → v_an,v_bn,v_cn  then Clarke → v_α, v_β
├─ V_ref, γ, sector 1–6           magnitude and angle in the αβ plane
├─ D_x, D_y                       m·sin(60° − γ_mod)·2/√3,  m·sin(γ_mod)·2/√3
├─ D_a, D_b, D_c                  DPWM-Min assignment per sector (one phase clamped to 0)
├─ clamp to [0, 1]
└─ updatePWM(×3)                  write CMPA/CMPB
```

The background `while(1)` loop (10 ms cadence) handles everything non-critical: CAN receive/decode, gate-driver fault polling, software-triggered ADC conversions for temperature and voltage, and all telemetry transmission.

Trip-zone ISRs (`epwm1TZISR`–`epwm3TZISR`) provide the hardware-speed fault path; the background loop only mirrors fault state for the UI.

---

## Operating modes

Two bits in byte 7 of the control frame select the mode:

| `closedLoopMode` | `speedControlMode` | Behaviour |
|:---:|:---:|---|
| 0 | – | **Open loop.** `v_d`, `v_q` taken directly from CAN. Modulation index from the control frame. Use for d-axis alignment and first light-up. |
| 1 | 0 | **Current control.** `i_d*`, `i_q*` from CAN; dq PI regulators active. |
| 1 | 1 | **Speed control.** `ω*` (RPM) from CAN; speed PI generates `i_q*`, `i_d*` forced to 0. |

Integrators are reset whenever `closedLoopMode` is low, so open-loop → closed-loop transitions start from a known state.

---

## CAN protocol

Standard 11-bit frames, 8 data bytes. Message objects as configured in `CANSetup.c`:

| Obj | Dir | ID | Contents |
|:---:|:---:|---|---|
| 1 | TX | `0x000` | Status echo (mirror of the control frame) |
| 2 | RX | `0x000`, mask `0xFF` | **Control frame** — see below |
| 3 | TX | `0x0FF` | Temperatures: A, B, C module, case (int16 each) |
| 4 | TX | `0x0FE` | Phase currents: `i_a`, `i_b`, `i_c`, `i_ext` (int16 each) |
| 5 | TX | `0x0FD` | Voltages: `v_a`, `v_b`, `v_c`, `V_dc` (int16 each) |
| 6 | RX | `0x0FC` | **dq / speed command** *(added)* |
| 7 | TX | `0x0FB` | Angular velocity *(added)* |
| 8 | TX | `0x0FA` | dq feedback *(added)* |

### Control frame — obj 2 (RX) / obj 1 (TX echo)

Bit-packed, upstream layout plus two mode bits:

| Byte | Bits | Field | Scaling |
|:---:|---|---|---|
| 0 | 7:0 | `FS` — switching frequency | kHz (`f_sw / 1000`) |
| 1–2 | 10 bits | `ID` — modulation index | `MF × 1000` |
| 2–3 | 12 bits | `TD` — dead time | `× 10`, unit 6.67 ns |
| 3–4 | 10 bits | `FF` — fundamental frequency | Hz, clamped to 500 |
| 5 | 6,5,4 | `PSEN1..3` — gate-driver power-supply enable, phase A/B/C | |
| 5 | 2,1,0 | `LEN1..3` — gate-driver logic enable, phase A/B/C | |
| 6 | 7 | `RESET` — gate-driver + trip-zone reset | |
| 6 | 6,5,4 | `FAULT1..3` — fault status (TX direction) | |
| 7 | 0 | `closedLoopMode` *(added)* | |
| 7 | 1 | `speedControlMode` *(added)* | |

Note: `MF` is only written from the control frame while `closedLoopMode == 0`; in closed loop the modulation index is computed by the SVPWM stage.

### dq / speed command — obj 6, ID `0x0FC` (added)

Four big-endian int16 values. Interpretation depends on `speedControlMode`:

| Bytes | Current mode (`speedControlMode = 0`) | Speed mode (`speedControlMode = 1`) |
|:---:|---|---|
| 0–1 | `i_q*` × 10 [A] | `ω*` × 10 [RPM] |
| 2–3 | `i_d*` × 10 [A] | `Iq_max` × 10 [A] (clamped ≥ 0) |
| 4–5 | `v_q` × 10 (open loop) | — |
| 6–7 | `v_d` × 10 (open loop) | — |

### Angular velocity — obj 7, ID `0x0FB` (added)

| Bytes | Field | Scaling |
|:---:|---|---|
| 0–1 | Mechanical speed | int16, RPM × 10 |
| 2–7 | Reserved (zero) | |

### dq feedback — obj 8, ID `0x0FA` (added)

| Bytes | Field | Scaling |
|:---:|---|---|
| 0–1 | `i_q` | int16, × 10 |
| 2–3 | `i_d` | int16, × 10 |
| 4–5 | `v_d` | int16, × 10 |
| 6–7 | `v_q` | int16, × 10 |

---

## Rotor position pipeline (TMR + SPI + DMA)

The TAD4140 is read once per PWM period. Because a blocking SPI read costs several microseconds inside a 100 µs ISR — and scales badly as `f_sw` rises — V3.0 moves the transfer to hardware:

1. `TMR_Read()` writes three bytes into the SPIA TX FIFO: streaming-read command `0x05` plus two dummies. **Left-justified** (`0x0500`), as required for 8-bit character length. Returns immediately.
2. The three response bytes land in the RX FIFO. At level 3 the FIFO raises `SPIARX`, triggering **DMA channel 5**.
3. DMA CH5 moves the words into `tmrRxBuf[3]`, which is placed in `ramgs0` — the F2837xD DMA **cannot** reach the LS RAM where `.ebss` normally lands.
4. `tmrDmaISR` fires at end-of-transfer and raises CS, ending the frame (~5 µs after step 1, entirely off the control path).
5. The *next* `epwm1ISR` parses the buffer. CS high is checked first: if the frame has not completed, the last good angle is kept rather than parsing a torn frame.

Angle conversion:

```
mechanical_position = (raw − 3343) × 9.587379924285258e-5    [rad]
electrical_position = mechanical_position × 2                 (2 pole pairs)
θ                   = electrical_position + ω · T_s           (latency compensation)
```

The `3343` count offset is the mechanical-to-electrical alignment constant and **must be re-measured for every motor/sensor mounting** — see [Commissioning](#commissioning).

Both FIFOs are reset every frame. Without this, a single glitched transfer permanently desynchronises the byte stream, which was the original failure mode observed on the LaunchPad.

Set `TMR_USE_DMA 0` to fall back to the V2.1 blocking read, which is independently hardware-verified. Everything DMA-specific — including the `ω·T_s` compensation and the DMA ISR registration — is behind that switch.

---

## Machine parameters and tuning

Machine constants (`main_*.c`, edit for your motor):

| Symbol | Value | Unit |
|---|---|---|
| `Ld` | 111.8 | µH |
| `Lq` | 433.7 | µH |
| `Lambda_pm` | 0.08597 | Wb |
| `Rs` | 15.5 | mΩ |
| Pole pairs | 2 | — |

Controller gains, all live-adjustable via the debugger:

| Symbol | Default | Role |
|---|---|---|
| `Kpd`, `Kpq` | 0.5 | dq current-loop proportional gain |
| `Ki` | 15.0 | dq current-loop integral gain |
| `Ki_by_Kp` | 30.0 | Anti-windup back-calculation gain |
| `Kp_speed` | 0.02 | Speed-loop proportional gain |
| `Ki_speed` | 0.03 | Speed-loop integral gain |
| `Iq_max` | 5.0 A | Speed-loop current clamp |
| `Vdc_bus` | 350 V | Assumed bus voltage for modulation-index scaling |
| `Ia/Ib/Ic_offset` | 3.0 / 3.5 / 3.0 A | Current-sensor zero offsets |

The voltage limit is `V_max = 0.55·V_dc`, applied as a circular constraint on `√(v_d² + v_q²)`; excess is removed by scaling both axes and fed back into both integrators.

`Vdc_measured` is read every ISR from the DC-link sensor but is **not** currently substituted for the fixed `Vdc_bus` — the substitution logic exists and is commented out. See [Known issues](#known-issues-and-limitations).

---

## Building

**Toolchain**

- Code Composer Studio **12.8.0**
- C2000 codegen tools **22.6.1.LTS**
- Device: `TMS320F28377D` / `TMS320F28379D`, ELF output
- C2000Ware driverlib (bundled under `device/`)

**Steps**

1. *File → Import → CCS Projects* and select `Wolfspeed_Flash1.2/`.
2. Pick a build configuration: `CPU1_FLASH` (standalone) or `CPU1_RAM` (fast debug iteration).
3. Verify exactly one `main_*.c` is included in the build; exclude the rest.
4. Build, then connect via the XDS100v2 configuration in `targetConfigs/`.

**Note on `char` width.** The C28x compiler uses **16-bit `char`**, so `uint8_t` does not exist. All byte-oriented buffers use `uint16_t` and are masked with `& 0xFF` where a true octet is required. This matters when porting the CAN packing code to a host.

---

## Commissioning

Do not skip steps. Each one exists because skipping it produced a fault or a destroyed part.

1. **Gate drivers only, no bus.** Power the control card, enable `PSEN1..3` and `LEN1..3` over CAN, confirm no fault flags.
2. **Current-sensor offset calibration.** With zero bus voltage and no motor current, read `getCurrentA/B/C()` and set `Ia_offset`, `Ib_offset`, `Ic_offset` so `Ia`, `Ib`, `Ic` read ≈ 0. Offsets drift with temperature and between boards — re-check per session.
3. **Verify phase sequence.** This project assumes **ACB** ordering consistently across gate drivers, sensors, and transforms. A mismatch here produces a rotating field that fights the measured angle.
4. **TMR alignment.** At low DC bus, open loop, set fundamental frequency to 0 and inject DC to lock the rotor to the d-axis. Record the raw TMR count at rest and update the `3343` offset. Verify `electrical_position` increments monotonically when the shaft is turned by hand.
5. **Check PI polarity.** In current mode at low bus, command a small positive `i_q*`. If `i_q` diverges instead of converging, the sign of the current sensing or the angle direction is inverted. Stop and fix it before raising the bus.
6. **Open loop → closed loop.** Bring the machine up open loop, then enable `closedLoopMode`. Integrators start from zero, so keep the initial current reference small.
7. **Speed loop last.** Only enable `speedControlMode` after current control is stable and `Iq_max` is set to a value the machine and bus can absorb.

---

## Known issues and limitations

- **DC-bus feedforward is disabled.** `Vdc_measured` is sampled but `Vdc_bus` stays at the fixed 350 V default; the substitution (with a 5 V floor guard) is present but commented out. Modulation index will be wrong if the actual bus deviates.
- **Comment/code scaling mismatch.** The `0xFC` frame comment documents `Vq_cmd`/`Vd_cmd` as `× 1000`; the implementation applies `× 10` like the other fields. The code is authoritative — fix the comment or the host, but do not assume.
- **TMR CRC and status bytes are unused in the DMA path.** The blocking path assembles a 32-bit frame including status and CRC; the DMA path reads only the two angle bytes and does no CRC validation.
- **`b2`/`b3` are stale in the blocking path.** They are never assigned in the current read sequence, so `tmr_whole_pack`'s lower half is meaningless.
- **Speed estimation is a first-difference of position** at the PWM rate, with wrap handling but no filtering. It is noisy at low speed; the speed loop gains are conservative for that reason.
- **`omega_external` override.** Setting it to 1 replaces the measured `ω` with `omega_cmd` in the decoupling and latency-compensation terms. This is a bring-up aid, not a runtime feature.
- **Predictive/deadbeat and PI+MPC variants** are present as commented blocks in the ISR. They are experimental and unvalidated.
- **No field weakening, no MTPA.** `i_d*` is either commanded directly or forced to zero.
- **Fault handling is coarse.** Trip-zone gives the fast path, but there is no undervoltage lockout, overspeed trip, or `i_q` runaway detector in firmware.

---

## License

The fork's contributions (`SPISetup.{c,h}`, the FOC/SVPWM/speed-control additions in `main_DPWM_Min_speed_control_GUITEST*.c`, and the marked changes in `CANSetup.c` and `Analog.c`) are released under the **MIT License** — see [`LICENSE`](LICENSE).

The upstream Wolfspeed XM3 example code carries no license header. It is redistributed here under the terms of its original evaluation-code distribution, with authorship attributed to Matthew Feurtado / Wolfspeed. TI `device/` and `driverlib` sources are © Texas Instruments under BSD-3-Clause; see the headers in those files.

If you are Wolfspeed or Texas Instruments and want an attribution or redistribution detail changed, open an issue and it will be corrected.

---

## Acknowledgements

Developed as part of graduate research on SiC motor drives and embedded control at the University of Akron. Upstream evaluation firmware by Matthew Feurtado (Wolfspeed).
