# Three-Phase BLDC Motor Controller

A custom brushless DC motor controller I designed for the University of Toronto Supermileage Team (UTSM) and our upcoming 2027 Shell Eco-Marathon competition in Indianapolis. This board replaces the open source [VESC motor controller](https://github.com/shamansystems/Cheap-FOCer-2) we utilized earlier. Board cost is around $120 including BOM and fab.

My goals when I set out to design this board were to make a robust BLDC motor controller rated for 15A continuous at 60V. Balancing cost considerations and solderability were important as well. This project became a huge learning opportunity, teaching me about power electronics and the STM32 development environment. I went into this project knowing only basic KiCad PCB design skills.

<p align="center">
  <img src="docs/board-in-car.jpg" width="34%" alt="V4 running in the car">
  <img src="docs/board-top.png" width="62%" alt="V4 controller board, KiCad render">
</p>

*Left: V4 (the bottom board) spinning the wheel. The two boards above it handle power distribution. Right: KiCad render of V4.*

## How it went

The first version only had to spin a 24 V DIY motor I bought off Amazon. When it actually spun, I realized holy shit, I can actually do this!

Then came the car, which was a lot harder. Every version before V4 failed to drive it fully loaded. V4 was the first one that could accelerate the car from 0, and seeing it do laps and even climb ramps made my day. It has now driven the car for **a few hours** at **52 V**, running **5–10 A continuous** with **peaks above 30 A**.

## Mistakes along the way

**V2: the board that wouldn't run.** The DRV8353RS threw a fault every time I powered it up. I was only sensing current on two phases, so I had left the third phase's inputs (SPA/SNA) floating. The datasheet says unused ones have to be tied to GND.

*Fix:* a jumper wire from SNA to GND, which took many hours of rework on the fine-pitch QFN.

**V3.5: five dead boards.** It ran fine unloaded at 55 V, but failed above 30 V in the car and fried instantly at 50 V. I found this out the night before a small competition in September, and went through all five boards trying to get one working. One smoked, the others just died, and we had to pull out.

Going back through my layout and TI's guidelines afterwards, I saw that my signal traces cut up the ground plane right by the low-side MOSFETs. The return current had to detour around them, which most likely caused ringing and voltage overshoot.

*Fix:* a full redesign on 4 layers, with a solid ground plane under the power stage.

**Firmware: SPI running way too fast.** Getting the STM32 to talk to the DRV was a huge pain. I had left the prescaler at 2, so SPI was running at 85 MHz when the DRV only handles about 10.

*Fix:* changed the prescaler to 128 (1.3 MHz).

**V4: backwards current sensing.** The car would sometimes cut out when accelerating from a standstill, because the current was spiking past the DRV's 50 A hardware limit. I had set a lower limit in firmware to prevent exactly this, but it never kicked in. The current looked wrong in our CAN telemetry, and the datasheet explained why: the DRV's current-sense amps are inverting, so my code was reading driving current as negative.

*Fix:* flipped the sign.

**V4: cooked MOSFETs.** On a steep ramp with the limit raised to 35 A, the phase A MOSFETs burned out after about 15 seconds. Most likely heat, since the low-side ones have no vias to carry it away.

*Fix:* replaced them and lowered the limit to 30 A. V5 will get thermal vias under the low-side ones too.

## What I learned

- **Layout matters as much as the schematic.** V3.5 had nothing wrong on paper. Where the return current flows is what killed it.
- **Go 4-layer from the start.** I tried to make 2 layers work for too long. At these currents, the solid ground plane is worth it.
- **Test under full load early.** V3.5 looked fine on the bench. I should have put it in the loaded car weeks before the competition, not the night before.

## Design choices

- **MOSFETs:** Picked for low on-resistance first, then gate charge. The PowerPAK SO-8 package keeps the power stage compact and the gate traces short.
- **Layout:** I borrowed the MOSFET orientation and decoupling cap placement from the TI datasheet. The high-side MOSFETs needed a way down to the power plane on layer 3, so I used via-in-pads there to save space on the top layer.
- **Easy to solder:** For V4 I got rid of the 0402 parts so our members could solder it themselves instead of paying for JLCPCB's assembly. That cut the cost per board by **20%**, to around $120.

## Specs

| | |
| --- | --- |
| Board | 4-layer PCB with a ground plane directly under the top layer and a dedicated power plane |
| Power stage | Six 100 V, 4.8 mΩ N-channel MOSFETs (TSM048NH10CR) |
| Gate driver | [TI DRV8353RS](https://www.ti.com/product/DRV8353), configured over SPI. Its built-in buck also makes the 5 V rail |
| Controller | [STM32G431KB](https://www.st.com/en/microcontrollers-microprocessors/stm32g431kb.html) on a NUCLEO-G431KB |
| Current sensing | Three low-side 5 mΩ shunts, Kelvin connected (firmware reads two) |
| Interfaces | Anderson Powerpole, Hall sensors, throttle, CAN bus (SN65HVD230) |
| Firmware | Six-step commutation from Hall sensors, in the [team's firmware repo](https://github.com/UTSM-2025-26-Powertrain-Division/custom-motorcontroller) |

**Settings I used:**

- PWM: 20 kHz, in the DRV's 3x PWM mode
- Gate drive: 100 mA source / 200 mA sink
- Dead time: 100 ns
- Current-sense gain: 5 V/V
- Current limits: 30 A in firmware, 50 A hardware trip in the DRV
- MOSFET overcurrent (V<sub>DS</sub>): 0.6 V

## Design history

The older branches are kept as snapshots.

| Revision | What changed | Outcome |
| --- | --- | --- |
| [`v1.1`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.1) | First KiCad design | Learning exercise |
| [`v1.21`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.21) | First complete board: DRV8323RH, Raspberry Pi Pico, 24 V | Complete design, long switching loops |
| [`v1.3`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.3) | Reworked power stage, copper pours for the phases. First one I got made | **Spun a 24 V motor** |
| [`v2`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v2) | Redesigned for the car: 100 V DRV8353RS, and the STM32G431 for its faster ADCs | **Ran at 44 V** unloaded, couldn't drive the car |
| [`v2.1`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v2.1) | Schematic and PCB refinements | Intermediate snapshot |
| [`V3.5`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/V3.5) | Tighter gate and power loops, third shunt added | Ran at 55 V unloaded, failed above 30 V in the car |
| V4 (`main`) | Complete redesign on 4 layers, new MOSFETs | **Drives the fully loaded car at 52 V** |

## Files

V4 is in [`bldc_motorcontroller_pcb/`](bldc_motorcontroller_pcb/): [schematic](bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_sch), [PCB layout](bldc_motorcontroller_pcb/v2-bldc-motorcontroller.kicad_pcb), and [production files](bldc_motorcontroller_pcb/production/). My early component research is in this [design notebook](https://docs.google.com/document/d/1nN1GXC4I0UlmdQaXO3BpfnlIXtnJEsqQJ77vZ0VsqJ0).

## Next steps

- Thermal vias under the low-side MOSFETs
- Field-oriented control (FOC)
- Swapping the Nucleo for my own [STM32G431 board](https://github.com/jeffersonchen7/Custom-STM32G431-Devboard)
