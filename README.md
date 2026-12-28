# Three-Phase BLDC Motor Controller

A custom brushless DC motor controller I designed for the University of Toronto Supermileage Team (UTSM) and our upcoming 2027 Shell Eco-Marathon competition in Indianapolis. This board replaces the open source VESC motor controller we utilized earlier. From our tests so far, it has driven the team's vehicle for **a few hours** on a 52 V battery, running **5–10 A continuously** with **peaks above 30 A** while accelerating from 0. Board cost is around $120 including BOM and fab (I also utilized epoxy filled and capped vias which cost extra).

My goals when I set out to design this board were to make a robust BLDC motor controller rated for 15A continuous at 60V. Balancing cost considerations and solderability were important as well. This project became a huge learning opportunity, teaching me about power electronics and the STM32 development environment. It was also a steep learning curve as I only went into this project knowing basic KiCad PCB design skills.

Over the course of 5 months, I started from a first 24 V learning board to the current vehicle controller. 

![V4 controller board, KiCad render](docs/board-top.png)

## Results

| Test | Result |
| --- | --- |
| V4 in the vehicle | Drove the car fully loaded on a **52 V** battery: **5–10 A continuous**, **30 A+ peaks** accelerating from 0 |
| V2 prototype | Ran at 44 V and up to 60% duty cycle unloaded (after a hardware fix, below) |
| V1.3, first manufactured board | Ran a 24 V, 5 A DIY BLDC motor I purchased from Amazon |

## At a glance

| | |
| --- | --- |
| Board | 4-layer PCB, with a ground plane directly under the top layer and a dedicated power plane |
| Power stage | Three half-bridges, six 100 V, 4.8 mΩ N-channel MOSFETs (TSM048NH10CR, 5 × 6 mm) |
| Gate driver | [TI DRV8353RS](https://www.ti.com/product/DRV8353), 100 V, configured over SPI: gate-drive current, dead time, overcurrent protection, amplifier gain (used since V2; V1 used the pin-configured DRV8323RH) |
| Controller | [STM32G431KB](https://www.st.com/en/microcontrollers-microprocessors/stm32g431kb.html) on a NUCLEO-G431KB |
| Current sensing | Three low-side shunts with Kelvin (4-wire) connections into the DRV8353's current-sense amplifiers |
| On-board power | 5 V rail from the DRV8353's integrated high-voltage buck regulator |
| Interfaces | Anderson Powerpole for DC input and motor phases, Hall sensors, throttle, CAN bus (SN65HVD230) |
| Firmware | STM32CubeMX / CubeIDE, trapezoidal (six-step) commutation from Hall sensors |
| Tools | KiCad, STM32CubeMX, STM32CubeIDE |

## What I worked on

- **Power-stage layout.** Arguably the hardest part of the board to get right. A good power-stage layout has to minimize gate and power loops, while having clean return paths for high current. It must also balance thermal considerations. For V4, I borrowed several design decisions from the TI datasheet, including the layout/orientation of the MOSFETS and the decoupling cap placements. I also put via-in-pads for three of the six MOSFETs, which improve thermal performance by sucking down the heat to the inner layers.
- **Component selection.** I chose MOSFETs by prioritizing 1) on-resistance and 2) gate charge beyond the voltage and current ratings. A lower RDS_on helped reduce the thermal demands of the board while a smaller gate charge lowered the switching noise produced by turning the MOSFETs on and off. I also utilized MOSFETs with PowerPAK SO-8 packages since I found they had smaller footprints. This allowed for an overall compact power stage and shorter gate traces.
- **Mixed-signal partitioning.** I deliberately routed the current-sense, ADC, and logic circuitry away from the power stage, and routed current-sense lines as Kelvin pairs. For the signal traces I used mostly orthogonal routing.
- **Gate-driver configuration.** Set gate-drive current, dead time and MOSFET overcurrent thresholds using SPI, among other variables.
- **DFM, Bring-up, and test.** I designed this board to follow JLCPCB's manufacturing rules. For V4, I got rid of 0402 resistor and capacitor sizes to allow it to be easily solderable with our own equipment. This helped lower the per-unit cost by **20%** (V4 vs V3.5) as we wouldn't need to rely on JLCPCB's in-house assembly service. We had our general members help solder up the board and run multimeter checks.
- **Firmware.** Wrote Hall-sensor six-step commutation, first for a Raspberry Pi Pico, then for the STM32G431. I upgraded to the STM32G431 as it's dedicated for motor control and doesn't suffer from the slow ADCs that the Pico has. It also leaves capabilities for field-oriented control (FOC) later. Code is in the [team's firmware repo](https://github.com/UTSM-2025-26-Powertrain-Division/custom-motorcontroller).

## Design history

Each revision fixed what the previous one taught me. The older branches are kept as snapshots.

| Revision | What changed | Outcome |
| --- | --- | --- |
| [`v1.1`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.1) | First pass turning the block diagram into a KiCad design | Learning exercise |
| [`v1.21`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.21) | First complete board: DRV8323RH, Raspberry Pi Pico, 24 V | Complete design, long switching loops |
| [`v1.3`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.3) | Reworked power stage: put the MOSFETs in a row, switched the phase traces to copper pours, and added three-shunt sensing. Manufactured and assembled by JLCPCB | **Tested on an unloaded 24 V DIY BLDC motor** |
| [`v2`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v2) | Ground-up redesign for the vehicle. Switched from the DRV8323RH (hardware-pin configuration) to the 100 V DRV8353RS for SPI configuration and its built-in buck regulator, which now generates the board's 5 V rail. Also redesigned the board around the STM32G431 instead of the Pico H. | **Ran at 44 V** unloaded. Could not drive the fully-loaded car |
| [`v2.1`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v2.1) | Schematic and PCB refinements | Intermediate snapshot |
| [`V3.5`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/V3.5) | Tighter gate-drive and power loops, added third shunt resistor for 3-phase current sensing | Ran the motor unloaded at 55 V, but failed above 30 V on the fully loaded car |
| V4 (`main`) | Complete redesign with 4 layers, orthogonal routing, and new power stage layout. New 4.8 mΩ MOSFETs. | **Validated by driving the fully loaded vehicle for a few hours at 52 V, 5–10 A continuous, 30 A+ peaks** |

### Mistakes along the way

**V2: floating current-sense inputs.** I left the DRV8353RS's phase-A current-sense inputs (SPA/SNA) unconnected, since I was only using two-shunt current sensing. I didn't realize that unused inputs had to be tied to GND instead of being left floating. The board ended up never running from this as the DRV would always throw a fault. I eventually fixed this by soldering a jumper wire from SNA to GND, which took many hours of rework on the fine-pitch QFN.

**V3.5: poor low-side return path.** V3.5 couldn't drive the car at battery voltages above 30 V, and at 50 V it would fry instantly. I traced this to a poor return path for the low-side MOSFETs: signal traces cut through the ground plane near power-stage, forcing the return path of the low-side MOSFETs to detour around them. This caused ringing and overshoot issues which at high voltages (50V) would jeopardize the board. In V4 I fixed this with a 4-layer design that completely separates the power and signal routing from a solid ground plane.

**Firmware!** Probably the most frustrating part but also the most rewarding to finally get right.

- **SPI:** Getting the STM32 to talk to the DRV was a huge pain. I had the prescaler at 2, so SPI was running at 85 MHz when the DRV only handles about 10. Changing it to 128 (1.3 MHz) fixed it.

- **Backwards current sensing:** When we first tested V4 with a fully loaded car, it would sometimes cut out when accelerating from a standstill. The motor current was spiking past the DRV's 50 A hardware limit, which shut it off. I had set a lower current limit in firmware to prevent exactly this, but it never kicked in. It turns out that the DRV's current-sense amps are inverting, which I missed when reading the datasheet, so my code was reading phase current as negative. Fixed this by flipping the sign. 

## Repository guide

V4 design files are in [`bldc_motorcontroller_pcb/`](bldc_motorcontroller_pcb/):

- [`v2-bldc-motorcontroller.kicad_sch`](bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_sch): schematic
- [`v2-bldc-motorcontroller.kicad_pcb`](bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_pcb): PCB layout
- [`production/`](bldc_motorcontroller_pcb/production/): BOM, placement and fabrication files
- [`Footprints.pretty/`](bldc_motorcontroller_pcb/Footprints.pretty/) and [`Symbols.kicad_sym`](bldc_motorcontroller_pcb/Symbols.kicad_sym): custom footprints and symbols
- [Design notebook](https://docs.google.com/document/d/1nN1GXC4I0UlmdQaXO3BpfnlIXtnJEsqQJ77vZ0VsqJ0): component research and trade-offs for the early revisions

## Next steps

- Field-oriented control (FOC) with synchronized current sampling on the STM32G431
- Integrating this PCB with my custom STM32G431 development board to replace the Nucleo
