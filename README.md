# BLDC Motor Controller PCB

A custom three-phase brushless DC motor controller developed through several PCB iterations—from a first 24 V learning platform to a higher-voltage controller intended for the University of Toronto Supermileage team.

## Current version: V3.5

The hardware on `main` corresponds to the [`V3.5`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/V3.5) revision. It is the latest refinement of the V2 architecture: a compact six-MOSFET inverter controlled by an STM32G431 Nucleo and a SPI-configurable DRV8353RS gate driver.

| Area | Current implementation |
| --- | --- |
| Application | Custom controller for the U of T Supermileage vehicle motor |
| DC bus design target | Up to 80 V |
| Continuous-current design target | 20 A |
| Power stage | Three half-bridges / six N-channel MOSFETs |
| MOSFET | SIR586DP-T1-RE3 in PowerPAK SO-8 |
| Gate driver | [TI DRV8353RS](https://www.ti.com/product/DRV8353), 100 V-class, SPI-configurable, with three current-shunt amplifiers and an integrated buck regulator |
| Controller | [NUCLEO-G431KB / STM32G431KB](https://www.st.com/en/microcontrollers-microprocessors/stm32g431kb.html) |
| Current feedback | Triple low-side shunt sensing with Kelvin connections |
| Communications | CAN through an SN65HVD230 transceiver; SPI between the MCU and gate driver |
| Interfaces | Motor phases, DC input, Hall sensors, three-pin throttle, and an auxiliary two-pin connector |
| Power conversion | DRV8353RS buck stage configured to generate 5 V for the Nucleo |
| Control approach | 3x PWM used for trapezoidal-commutation bring-up; hardware selected to support future field-oriented control (FOC) development |
| Highest documented V2 test | Successfully ran at 44 V and up to 60% duty cycle after the SPA/SNA hardware fix; testing was capped at that operating point |

The current board keeps the high-current commutation paths compact, uses copper pours for power distribution, places local ceramic and bulk capacitance near the switching stage, and separates noisy power switching from sensing and digital control as much as the layout allows. The latest layout also completes all three phase-current measurement paths and further shortens the gate and power loops.

> [!IMPORTANT]
> The 80 V and 20 A figures are design targets, not a certification or a claim of completed qualification. V1.3 has documented 24 V motor testing, and the repaired V2 prototype was successfully tested at 44 V and up to 60% duty cycle. The V2-derived hardware should still be treated as an experimental prototype until operation across the full target envelope, thermal performance, transients, fault handling, and full-load behavior are documented. Work on high-energy motor drives requires suitable fusing, current limiting, isolation, pre-charge, an emergency disconnect, and appropriate test equipment.

## Why this project exists

I began this project to learn how a real three-phase inverter works rather than treating a motor controller as a black box. Before laying out the first board, I spent a significant amount of time understanding:

- six-MOSFET bridge architecture and current paths;
- high-side gate drive, bootstrap circuits, and charge pumps;
- PWM commutation and dead-time requirements;
- shoot-through and MOSFET VDS overcurrent protection;
- gate charge, gate-drive current, switching speed, ringing, and EMI;
- low-side shunt sensing, amplifier gain, measurement range, and loss;
- the effect of parasitic inductance and PCB geometry on a power converter.

The result is not one frozen design. Each revision captures a specific step in the learning process: first making the topology electrically complete, then making it manufacturable and testable, and finally redesigning it around the needs of a vehicle-scale motor and a more capable control platform.

## Architecture at a glance

```text
DC input
   |
   +---- local bulk + ceramic decoupling
   |
   +---- DRV8353RS buck stage ---- 5 V ---- NUCLEO-G431KB
   |
   +---- three half-bridges (six MOSFETs) ---- phases A / B / C ---- BLDC motor
                    |                                      |
                    +---- triple low-side shunts ----------+
                                      |
                               DRV8353 current amplifiers
                                      |
                                  STM32 ADCs

STM32 <---- SPI / fault / enable / PWM ----> DRV8353RS
STM32 <---- CAN ----> SN65HVD230 <---- CAN bus
STM32 <---- Hall sensors + throttle
```

The STM32G431 was chosen specifically for motor-control work. Compared with the Raspberry Pi Pico used earlier, it provides fast ADCs, advanced motor-control timers, hardware suited to synchronized PWM/current sampling, an FPU and math accelerators, and an FDCAN peripheral. Those features leave a realistic path from trapezoidal commutation to closed-loop current control and FOC.

## Development history

### Early exploration — [`v1.1`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.1)

The earliest archived branch records the first pass at turning the block diagram into a KiCad design. At this stage, the main work was learning the role of every subsystem and translating datasheet reference circuits into one coherent controller.

### V1.21 — first complete learning-focused layout

[`v1.21`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.21) was the first rudimentary but complete version of the board. It was designed around a [DRV8323RH](https://www.ti.com/product/DRV8323), a Raspberry Pi Pico H, a TRACO Power TSR 1-2450 module to generate 5 V, and six discrete MOSFETs.

The target load was a small [Bemonoc 42 mm three-phase BLDC motor](https://www.amazon.ca/Diameter-4000rpm-5000rpm-Brushless-Phase/dp/B07D6JJFCM/). The listing specifies a 24 V bus, 4,000 rpm rated speed, 5,000 rpm no-load speed, Hall sensors, and approximately 5.4 A peak current. That made it a manageable motor for learning commutation and bench testing without beginning at vehicle-level power.

The main layout lesson from this revision was partitioning. Fast MOSFET edges and large phase currents can inject noise into gate-driver control, ADC, and logic nets through shared impedance and electric or magnetic coupling. I therefore placed the power switching area on one side of the board and the analog/digital circuitry on the other. This was an important first improvement, but the individual gate and commutation loops were still longer than ideal.

The component selection also evolved during this stage. The design notebook shows the tradeoffs between an initially oversized MOSFET and a device better matched to the small motor, as well as repeated adjustments to shunt resistance, current-amplifier gain, IDRIVE, and VDS protection. The larger lesson was that maximum ratings are only the beginning: gate charge, RDS(on), switching loss, measurement range, protection threshold, package parasitics, and thermal behavior all interact.

### V1.3 — layout overhaul, manufacturing, and successful test

[`v1.3`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.3) kept the same general 24 V architecture but substantially improved the physical power stage.

The six MOSFETs were arranged in a row so that each half-bridge could have a shorter gate loop and a tighter high-current commutation loop. Long, narrow power traces were replaced with copper pours. These changes reduce parasitic resistance and inductance, spread heat more effectively, and reduce the voltage overshoot and ringing produced when switching current changes quickly.

I also added bulk capacitance on the main DC bus and ahead of the buck converter. The bulk capacitors supply lower-frequency current pulses, while nearby ceramics handle the fastest edges. Keeping this current local prevents the bench supply leads and the full board power path from becoming part of every switching loop.

Other changes included screw terminals for most external connections and triple low-side current sensing. The board was designed around a 24 V, 5 A continuous target and was manufactured with JLCPCB assembly—the first revision that moved from a CAD exercise to assembled hardware delivered to my home.

For bring-up, the DRV8323RH was configured in 3x PWM mode. In this mode the driver creates the complementary high-side/low-side behavior and inserts dead time internally, which reduced firmware complexity and the risk of shoot-through during initial testing. I wrote trapezoidal-commutation firmware for the Pico H and successfully ran the 24 V Bemonoc motor from a bench supply at 30% duty cycle and above. I intentionally did not push the motor to maximum duty because its no-load speed can reach approximately 5,000 rpm.

This revision proved the complete chain for the first time: DC input, low-voltage power, MCU PWM, gate drive, six-switch inverter, Hall feedback, commutation firmware, and a physical motor.

### V2 — redesign for U of T Supermileage

[`v2`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v2) was not an incremental cleanup. It was a ground-up redesign for the University of Toronto Supermileage team and a much larger traction motor.

The target motor can operate above 60 V, although the team does not intend to run it at its 72 V maximum. I therefore designed the controller around an 80 V bus and 20 A continuous-current target. This drove several architectural changes:

- **DRV8323RH to DRV8353RS:** the new gate driver is a 100 V-class device and uses SPI to configure gate-drive current, VDS protection, current-amplifier gain, and PWM mode. SPI also exposes much richer fault and diagnostic information than hardware strap configuration.
- **External TRACO module to integrated buck stage:** the DRV8353RS variant includes a high-voltage buck regulator. With its external inductor, diode, feedback, and capacitors, it generates the 5 V rail for the controller and removes the earlier drop-in buck module.
- **Pico H to STM32G431:** FOC needs deterministic PWM timing and current samples taken at precise points in the switching cycle. The STM32G431's fast dual ADCs and advanced motor-control timers are a much better fit than the Pico H for that path.
- **New MOSFET package and device:** SIR586DP-T1-RE3 MOSFETs in PowerPAK SO-8 reduce footprint while providing the higher voltage capability, lower conduction resistance, and lower gate charge required by the new operating point.
- **Vehicle interfaces:** the board gained a three-pin throttle connection, CAN, and Anderson-style high-current connections for the DC bus and motor phases, matching the team's electrical system.
- **Higher-energy layout:** the power stage, bus capacitance, current-sense paths, and gate routing were rebuilt rather than scaled directly from the 24 V board.

The MCU pinout was planned in STM32CubeMX and firmware was developed in STM32CubeIDE. The 32-pin STM32G431 package on the Nucleo made pin assignment unexpectedly difficult: six PWM-related signals, three current-sense channels, Hall inputs, throttle ADC, CAN, SPI, enable, and fault signals compete for a small set of pins and alternate functions. Nearly every available pin was used.

Initial firmware again used 3x PWM and trapezoidal commutation. This kept the first high-power bring-up focused on hardware and SPI configuration before attempting FOC.

#### The SPA/SNA mistake

V2 also contained the most painful design error in the project. Because phase-A current was not initially going to be sampled, I left the DRV8353RS SPA and SNA current-sense inputs unconnected. They should have been tied to a defined potential—ground in that configuration—instead of floating. The omission complicated bring-up and required a soldered jumper wire to recover the prototype.

After adding the jumper and correcting the hardware issue, I successfully ran the V2 controller at 44 V and up to 60% duty cycle using the STM32 trapezoidal-commutation firmware. The test voltage and duty cycle were capped at those values, so this demonstrated that the repaired controller, gate drive, power stage, sensing interfaces, and firmware could operate together, but it was not a validation of the full 80 V / 20 A design envelope.

That mistake reinforced several review habits:

- unused analog and protection pins still need an explicit, datasheet-compliant state;
- “not used by firmware” does not mean “electrically irrelevant”;
- every pin on a dense mixed-signal power IC should be classified during schematic review;
- continuity and resistance checks around inaccessible QFN pins should happen before power is applied.

### V2.1 — physical refinement

[`v2.1`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v2.1) preserved the V2 system architecture while refining the PCB and schematic. This branch is useful as an intermediate snapshot between the original vehicle-scale redesign and the latest routing/current-sense work.

### V3.5 — current repository state

[`V3.5`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/V3.5) is the hardware revision carried by `main` (aside from later documentation-only commits). It tightens the gate-drive and high-current power architecture again, includes the CAN transceiver and vehicle-facing connectors, restores a complete third low-side shunt/current-sense path, and adds current manufacturing outputs such as the BOM, placement data, and fabrication package.

The progression from V1.21 to V3.5 is therefore as much about layout discipline and bring-up discipline as it is about component upgrades: shorter loops, more local energy storage, more deliberate grounding, better sensing, configurable protection, a motor-control MCU, and clearer interfaces to the rest of the vehicle.

## Firmware strategy

The hardware and firmware were intentionally brought up in stages:

1. Verify low-voltage rails, gate-driver enable, and fault behavior without the motor energized.
2. Configure the driver and use 3x PWM so the gate driver owns complementary switching and dead time.
3. Validate Hall-sensor sequencing and open-loop/low-duty trapezoidal commutation.
4. Confirm phase-current polarity, ADC offsets, scaling, and protection thresholds.
5. Characterize switching waveforms, temperatures, bus ripple, and faults across load.
6. Move toward synchronized current sampling and closed-loop FOC once the power stage is trustworthy.

The V1.3/Pico firmware demonstrated trapezoidal commutation on the small motor. The same staged approach was then used for successful STM32/V2 bring-up after the hardware repair. The STM32 firmware uses CubeMX for pin/peripheral configuration and CubeIDE for development. The repository is presently hardware-focused; production-ready FOC firmware is not included here.

## Repository guide

- [`bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_sch`](bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_sch) — current schematic
- [`bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_pcb`](bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_pcb) — current PCB layout
- [`bldc_motorcontroller_pcb/production/`](bldc_motorcontroller_pcb/production/) — BOM, placement, netlist, and fabrication outputs
- [`bldc_motorcontroller_pcb/Footprints.pretty/`](bldc_motorcontroller_pcb/Footprints.pretty/) — project-specific footprints
- [`bldc_motorcontroller_pcb/Models/`](bldc_motorcontroller_pcb/Models/) — 3D models used by the board
- [`bldc_motorcontroller_pcb/Symbols.kicad_sym`](bldc_motorcontroller_pcb/Symbols.kicad_sym) — project-specific schematic symbols

The branches are intentionally retained as design-history snapshots. To understand a particular iteration, open its branch rather than assuming every historical file exists on `main`.

## Design notebook and references

- [Personal BLDC Motor Controller PCB Notebook](https://docs.google.com/document/d/1nN1GXC4I0UlmdQaXO3BpfnlIXtnJEsqQJ77vZ0VsqJ0) — component research and decisions through the early 24 V revisions
- [Bemonoc 42 mm, 24 V, three-phase BLDC motor](https://www.amazon.ca/Diameter-4000rpm-5000rpm-Brushless-Phase/dp/B07D6JJFCM/) — motor used for V1.3 validation
- [TI DRV8323 product page and datasheet](https://www.ti.com/product/DRV8323)
- [TI DRV8353 product page and datasheet](https://www.ti.com/product/DRV8353)
- [ST STM32G431KB product page and datasheet](https://www.st.com/en/microcontrollers-microprocessors/stm32g431kb.html)

## Project status

This repository documents an active engineering project and its learning history. V1.3 is a manufactured, successfully tested 24 V controller. After its SPA/SNA jumper repair, V2 was successfully tested at 44 V and up to 60% duty cycle. V2 and its later refinements establish the higher-voltage hardware platform, but the full 80 V / 20 A operating envelope, complete protection behavior, thermal performance, and FOC operation still require documented validation before the design can be considered mature.

