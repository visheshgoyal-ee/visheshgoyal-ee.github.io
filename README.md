# Vishesh Goyal — Hardware & Embedded Engineering Portfolio

Live site: **[https://visheshgoyal-ee.github.io/](https://visheshgoyal-ee.github.io/)**

Static multi-page portfolio showcasing electrical engineering, embedded systems, controls, and full-stack projects from Purdue University B.S. Electrical Engineering (`Expected May 2029 · 68 Credits, 3-Year Track`).

## Included Case Studies
1. **Fault-Latching Shutdown Circuit (Purdue Formula SAE)** — Standalone 5V SCR/2N7000 circuit that latches a fault in hardware until power is cycled, designed and laid out in `KiCad 10` and simulated in `ngspice`. Rev 2 trips `1.06 s` into a button press, cuts the LED from `9.1 mA` to `0`, and stays latched. Designed and simulated, not built yet.
2. **Autonomous Precision-Navigation Micro-Robot** — **2nd Place Science Olympiad Nationals** (`±5 mm` stopping accuracy across `7.00–10.00 m`, `<12 s` runs, `3 cm` chassis clearing `5 cm` cans), 100 Hz Raspberry Pi Python Dual-PID controller fusing an I²C IMU and two quadrature encoders (4× decoding).
3. **Low-Noise Salinity Sensing Platform** — **2nd Place State**, `Rev 1.3 → Rev 3.4` noise-hardened ratiometric front-end (`PTC`, `Schottky`, `TVS`, `ferrite`, `MCP6002` buffer, `15.9 Hz` RC LPF, Nuvoton `NAU7802` 24-bit ΔΣ I²C ADC at `10 SPS`), improving from within `500 ppm` to within `10 ppm` across `0–5000 ppm NaCl`.
4. **IoT Temp & Humidity Monitor** — Reverse-engineered LCD hygrometer (`D29_R1.1`) tapped via multiplexed RC-oscillator phase counting on a Raspberry Pi Pico (`RP2040`), single-core reverse-biased LED ambient sensing (`GP16/GP17`), permanent Ubuntu raw logging (`~20.9k` readings recovered), and custom Fire HD 10 wall dashboard.
5. **Wholesale Barcode Scanner & Order-Sheet PWA (Montana Co Clothing)** — Commissioned offline-first trade-show PWA cutting order entry from `15 min → 2 min` (`~87%` faster) with Code 128 scanning, dynamic scan-to-add catalog creation, on-device card OCR, Google Sheets sync, and 1-tap automated PDF purchase orders (`$0/mo` stack).

## Key Files
- `index.html`, `styles.css`, `lightbox.js`, `favicon.png`
- `projects/` — 5 engineering case-study pages
- `code/` — firmware and Python control code
- `assets/` — hardware photos, schematics, simulation plots, and sanitized UI mockups
- `Vishesh_Goyal_Resume_EE.pdf` (1-page ATS resume) & `Vishesh_Goyal_Project_Portfolio.pdf` (6-page project portfolio)
