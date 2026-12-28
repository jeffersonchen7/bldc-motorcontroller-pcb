# Three-Phase BLDC Motor Controller

A custom brushless DC motor controller I designed for the University of Toronto Supermileage Team (UTSM) and our upcoming 2027 Shell Eco-Marathon competition in Indianapolis. This board replaces the open source [VESC motor controller](https://github.com/shamansystems/Cheap-FOCer-2) we utilized earlier. Board cost is around $120 including BOM and fab.

My goals when I set out to design this board were to make a robust BLDC motor controller rated for 15A continuous at 60V. Balancing cost considerations and solderability were important as well. This project became a huge learning opportunity, teaching me about power electronics and the STM32 development environment. I went into this project knowing only basic KiCad PCB design skills.

<p align="center">
  <img src="docs/board-in-car.jpg" width="34%" alt="V4 running in the car">
  <img src="docs/board-top.png" width="62%" alt="V4 controller board, KiCad render">
</p>

*Left: first time ever bench testing V4 (ignore the messy wires LOL). 

V4 has driven our fully loaded car for **hours** at **52 V**, running **5–10 A continuous** with **peaks above 30 A**.

## Design choices

- **Power loop:** Each half-bridge has its own dedicated 2.2 µF ceramic cap alongside two 220uF bulk capacitors placed on the power rail. I designed the power loop to be as short as possible, with wide copper pours and 0.45mm vias stitching the layers together. The via-in-pads used to transfer power to the high-side MOSFETs are also epoxy-filled and capped.
- **Gate loop:** I routed the gate traces to be as short as possible and without sharp corners to increase EMI performance. I also avoided dropping them down to other layers. 
- **4 layers:** An improvement from V3.5, the 4-layer redesign allowed me to cleanly separate the signal traces from the ground plane and improve return paths for the low-side MOSFETs. 2nd inner layer is GND, 3rd inner layer is power, and bottom layer is for signals.
- **MOSFETs:** I picked them for their 100V voltage rating, while balancing low on-resistance (4.8 mΩ) and low gate charge.
- **Current sensing:** Used 5 mΩ low-side shunts with Kelvin connections. I dropped the amplifier gain from 10 to 5 V/V so it can read up to ±56 A, which covers the 50 A hardware trip. The ADC samples at a fixed point in every PWM cycle.
- **5 V supply:** I used the DRV8353RS's built-in buck converter instead of a separate regulator, with component values selected from TI WEBENCH.
- **Hand solderablility:** I got rid of the 0402 parts so our members could solder it themselves instead of paying for JLCPCB's assembly service. That cut the cost per board by **20%** compared to V3.5.

## Some mistakes along the way

- **V2, floating inputs:** The DRV threw a fault every time I powered it up because I left unused current-sense inputs (SLA, SHA) floating rather than tying them to GND. I ended up fixing the board with jumper wire and several hours of rework on a fine-pitch QFN.
- **V3.5, five dead boards:** It ran fine unloaded at 55 V, then fried at 50 V in the car the night before a small competition. We lost all five boards and had to pull out. My signal traces had cut up the ground plane near the low-side MOSFETs, which most likely caused ringing and overshoot. V4 fixed this with 4 layers and unobstructed return paths.
- **SPI too fast:** The STM32 couldn't talk to the DRV because I was running SPI at 85 MHz, when the DRV only handles about 10. Slowing it to 1.3 MHz fixed it.
- **Backwards current sensing:** The car kept cutting out from a standstill because my firmware current limit never kicked in. The DRV's current-sense amps are inverting, so my code read the current as negative. Fixed by flipping the sign.
- **Cooked MOSFETs:** At a 35 A limit, the phase A MOSFETs burned out on a steep ramp. I lowered the limit to 30 A, which fixed this problem. I plan to redesign V5 with thermal vias under every MOSFET.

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
| Tools | KiCad, TI WEBENCH, STM32CubeMX, STM32CubeIDE, C |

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
| [`v1.3`](https://github.com/jeffersonchen7/bldc-motorcontroller-pcb/tree/v1.3) | Reworked power stage, copper pours for the phases. First one I got made | **Spun a 24 V DIY motor I bought off Amazon** |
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
