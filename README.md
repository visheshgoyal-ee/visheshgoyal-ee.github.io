# Vishesh Goyal — Engineering Portfolio

Live site: **[https://visheshgoyal-ee.github.io/](https://visheshgoyal-ee.github.io/)**

Clean, static multi-page portfolio showcasing hardware, embedded, controls, and full-stack projects from Purdue University B.S. Electrical Engineering (`May 2029`).

## Included Projects
1. **Purdue Formula SAE Electric (PF26)** — Low-voltage concentric-twisted wiring harness (Rapid Harness), 5V SCR/MOSFET latching circuit PCB (KiCad 10 + ngspice `.tran`), debugging notes, and 3D renders.
2. **IoT Temp & Humidity Monitor** — Salvaged temp/humidity sensors on Raspberry Pi Pico (RP2040, C++), LED ambient light-sensor power automation (`78–83 ms` ON / `113–127 ms` dark), Linux REST API, Fire HD 10 dashboard.
3. **Autonomous Precision-Navigation Micro-Robot / EV** — 2nd Place Nationals, ±5 mm stopping accuracy, <12 s runs, 3 cm chassis clearing 5 cm cans (`EV.ino` + `micro_robot_pid.py` + real run video).
4. **Wholesale Barcode Scanner & Order-Sheet PWA** — Offline-first trade-show PWA cutting order entry from `15 min → 2 min` (~87% faster), 87 catalog items, Code 128 + business card OCR, automated PDF POs.
5. **Embedded Salinity Sensing Platform** — 2nd Place State, `Rev 1.3 → Rev 3.4` noise-hardened analog front-end (`F1 PTC`, `D1 Schottky`, `D2 TVS`, `FB1 ferrite`, `U1 op-amp buffer`, `R1/C3 RC`, `U2 32-bit-class differential ADC`), nearest 10 ppm.
6. **Variable-Payload Precision Deployment System (Bungee Drop)** — 4th Place State, ±1 cm accuracy over 5–10 m & 100–500 g, paracord + balsa flight rubber, RStudio calibration curve.

## Structure
- `index.html` — Visual gallery, filter controls, Lab Gear & Toolchain, Education/Awards snapshot
- `projects/*.html` — Individual `1. What / 2. How / 3. Results` case studies
- `assets/` — Real photos, KiCad 3D renders & vector schematic, EV video, custom SVG schematics, CSS/lightbox JS
- `Vishesh_Goyal_Resume_EE.pdf` & `Vishesh_Goyal_Project_Portfolio.pdf` — Printable ATS resume & multi-page executive portfolio PDF
