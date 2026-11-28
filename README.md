# FLUXION — ESP32 Smart Reflow Oven (Zone-Scheduled Anti-Windup PID)

**FLUXION** converts a commercial **20 L, 1280 W, 230 V AC / 50 Hz** electric toaster oven into a closed-loop SMT reflow oven using an **ESP32 DevKit V1**, a **Type-K thermocouple + MAX31855 SPI interface**, and a **Solid-State Relay (SSR)** driven by 50 Hz-aligned **Time-Proportional Control (TPC)**.

> **Core Engineering Focus:** Eliminating integral wind-up robustly across `[0%, 100%]` actuator saturation, temperature-zone transitions, and multi-stage solder reflow profiles while guaranteeing closed-loop stability via **Lyapunov stability analysis**.

---

## ⚠️ 230 V AC Mains & Thermal Safety Warnings

- **Lethal Mains Voltage:** The heating element operates at **230 V AC, 50 Hz, ~5.57 A** ($I = 1280\,\text{W} / 230\,\text{V}$). Isolate all low-voltage ESP32 / MAX31855 / LCD wiring from mains conductors with proper creepage, heat-shrink insulation, strain relief, and an earthed metal chassis.
- **SSR Rating & Heatsink:** Use a zero-cross AC SSR rated for at least **25 A–40 A** (providing ample margin over the 5.57 A steady load and heater inrush) mounted on an **appropriately sized heatsink** with thermal paste.
- **Fusing & Thermal Cutoff:** Install an inline mains fuse and an independent mechanical thermal fuse / over-temperature cutoff on the oven cavity as hardware backup to firmware safety interlocks.
- **Dedicated Use Only:** Once retrofitted for leaded or lead-free solder paste reflow, **never use the oven for food**. Operate in a well-ventilated area.

---

## 1. System Architecture

```
  [16x2 I2C LCD + 3 Buttons] <──> [ESP32 DevKit V1] <── Web Serial (115200) ──> [dashboard.html]
                                     │         ▲
                              TPC (GPIO 4)    SPI (CLK=18, CS=5, DO=19)
                                     ▼         │
                            [Zero-Cross SSR]  [MAX31855 + Type-K TC]
                                     │         ▲
                                     ▼         │
                        [20 L / 1280 W / 230 V AC Oven Chamber]
```

### Hardware & Pin Mapping (`firmware/reflow_oven/Config.h`)

| Component | Interface / Pin | Notes |
|---|---|---|
| **ESP32 DevKit V1** | Controller | Runs 1 Hz discrete-time Zone-PID + TPC windowing + WDT (12 s) |
| **MAX31855 + Type-K TC** | VSPI (`CLK=18`, `CS=5`, `DO=19`) | Cold-junction compensated, fault bit decoding (`OPEN`, `SHORT_GND`, `SHORT_VCC`) |
| **Solid-State Relay (SSR)** | `GPIO 4` (Active HIGH) | Time-Proportional Control (`t_cycle = 2000 ms`, aligned to 10 ms 50 Hz half-cycles) |
| **16×2 I2C LCD** | I2C (`SDA=21`, `SCL=22`, `0x27`) | Local phase, chamber temp, set-point, and anti-windup status |
| **Push Buttons (3)** | `START=26`, `ABORT=27`, `MODE=14` | `INPUT_PULLUP`, debounced (`40 ms`), double-click `MODE` cycles profiles |
| **Cooling Fan (Optional)** | `GPIO 25` (LEDC PWM, 25 kHz) | Optional active cool-down assist; safe if unconnected |

---

## 2. Control Law, Anti-Windup & Lyapunov Stability

### 2.1 Lumped Thermal Model & Discrete-Time Loop
The oven chamber is modeled as a first-order lumped thermal system:

$$\dot{T} = -\alpha (T - T_{\text{amb}}) + \beta O, \qquad O \in [0, O_{\max}], \; O_{\max} = 100\%$$

where $\alpha = h/C_{\text{th}} = 1/T$ ($\text{s}^{-1}$) is the cooling coefficient and $\beta = P_{\max}/(C_{\text{th}} O_{\max}) = \alpha K_{\text{pl}}/O_{\max}$ ($^\circ\text{C}/(\text{s}\cdot\%)$) is the heater gain.

At each discrete sample $k$ ($\Delta t_s = 1.0\,\text{s}$), `ZonePIDController::step()` computes:
- **Tracking error:** $e_k = T_{\text{sp}} - T_k$
- **Derivative-on-measurement:** $\delta_k = -(T_k - T_{k-1})/\Delta t_s$ (eliminates derivative kick on set-point steps)
- **Zone classification:** `HEATING`, `TRACKING`, `BRAKING`, `COOLING`, or `FAULT` (with hysteresis to prevent chatter)
- **Control law:** $O_{\text{raw}} = K_p e_k + K_i \eta_k + K_d \delta_k$, clamped to $O_{\text{clamped}} \in [0, 100\%]$
- **50 Hz TPC windowing:** $t_{\text{on}} = \text{round}_{10\,\text{ms}}\!\left(\frac{t_{\text{cycle}} \cdot O_{\text{clamped}}}{100}\right)$ with $t_{\text{cycle}} = 2000\,\text{ms}$ (200 mains half-cycles).

### 2.2 Three-Layer Anti-Windup Architecture
1. **Integration Separation ($K_i = 0$ outside Tracking):** In `HEATING` (large error ramp-up), `BRAKING` (overshoot / rapid approach), `COOLING`, and `FAULT`, $K_i = 0$ and $\eta_k = 0$ so the integrator never winds up during large initial errors or deceleration.
2. **Zone-Transition Integral Reset:** Whenever the active `ControlZone` changes (or a waypoint advances), $\eta$ is immediately reset to `0.0`, preventing stale integral history from destabilizing the next zone.
3. **Conditional Integration + Clamping in `TRACKING`:** Candidate update $\eta_{\text{cand}} = \eta_{k-1} + e_k \Delta t_s$ is inhibited (`windupActive = true`) whenever $O_{\text{cand}} > O_{\max}$ with $e_k > 0$ or $O_{\text{cand}} < 0$ with $e_k < 0$, and $|\eta|$ is bounded by $O_{\max}/K_i$.

### 2.3 Lyapunov Stability Summary
In the `TRACKING` zone ($\dot{\tilde{\eta}} = e$, $\dot{e} = -Ae - C\tilde{\eta}$ with shifted integral state $\tilde{\eta} = \eta - \eta^*$), choosing the quadratic Lyapunov candidate

$$V(e, \tilde{\eta}) = \frac{1}{2}e^2 + \frac{1}{2}C\tilde{\eta}^2$$

yields $\dot{V} = -A e^2 \le 0$ along closed-loop trajectories, where:

$$A = \frac{\alpha + \beta K_p}{1 + \beta K_d} > 0, \qquad C = \frac{\beta K_i}{1 + \beta K_d} > 0.$$

By **LaSalle's invariance principle**, the origin $(e, \tilde{\eta}) = (0,0)$ is globally asymptotically stable for any $\alpha \ge 0$, $\beta > 0$, $K_p > 0$, $K_i > 0$, and $K_d > -1/\beta$. Overshoot-free (overdamped) tracking requires:

$$A^2 \ge 4C \quad \left(\zeta = \frac{A}{2\sqrt{C}} \ge 1\right).$$

Both conditions are checked online by `ZonePIDController::checkLyapunovStability()` and reported via serial (`lyapunov`) and the Web Serial dashboard.

---

## 3. Repository Layout

```
FLUXION/
├── firmware/
│   └── reflow_oven/
│       ├── reflow_oven.ino      # ESP32 state machine, MAX31855, 50 Hz TPC, LCD, buttons, Web Serial
│       ├── Config.h             # Hardware pins, 50 Hz TPC timing, safety & glitch-filter constants
│       ├── Profiles.h           # SAC305, Sn63Pb37, Low-Temp Bismuth, and Custom profiles
│       ├── ZonePID.h            # ZonePIDController, LyapunovResult, StepTestIdentifier interfaces
│       └── ZonePID.cpp          # Anti-windup PID, zone scheduler, step-test math & Lyapunov checks
├── dashboard.html               # Web Serial monitor (Chart.js, anti-windup & Lyapunov panels, CSV, SIM)
├── platformio.ini               # Optional PlatformIO config for esp32dev
├── tests/
│   └── verify_control.py        # Lumped thermal simulation, anti-windup, TPC & Lyapunov verification
├── .gitignore
└── README.md
```

---

## 4. Firmware Flashing Instructions

### Option A: Arduino IDE
1. Open `firmware/reflow_oven/reflow_oven.ino` in **Arduino IDE**.
2. Install ESP32 board support (`esp32` by Espressif Systems) and select **ESP32 Dev Module**.
3. Install required libraries via Library Manager:
   - `Adafruit MAX31855 library`
   - `LiquidCrystal I2C` (Marco Schwartz)
4. Connect the ESP32 DevKit V1 over USB, select the COM/tty port, and click **Upload**.

### Option B: PlatformIO
```bash
pio run -t upload
pio device monitor -b 115200
```

---

## 5. Web Serial Dashboard (`dashboard.html`)

1. Open `dashboard.html` in **Google Chrome** or **Microsoft Edge** (desktop; requires Web Serial API).
2. Click **CONNECT** and choose the ESP32 serial port (`115200` baud).
3. Select a solder profile (**SAC305** `Liq 217°C / Peak 245°C`, **Sn63Pb37** `Liq 183°C / Peak 220°C`, **Bismuth** `Liq 138°C / Peak 170°C`, or **Custom**) and click **▶ START**.
4. Monitor live:
   - Chamber temperature $T_c$, set-point $T_{\text{sp}}$, and SSR duty $O_{\text{clamped}}$ on dual-axis **Chart.js** plots.
   - Canonical phase (`PREHEAT`, `SOAK`, `REFLOW`/`DWELL`, `COOL-DOWN`, `FAULT`) and active control zone (`HEATING`, `TRACKING`, `BRAKING`, `COOLING`, `FAULT`).
   - **Anti-Windup indicator** (`windupActive`), $O_{\text{raw}}$ vs. $O_{\text{clamped}}$, integral state $\eta$, and TPC $t_{\text{on}}$ (ms).
   - **Lyapunov Stability Monitor** ($A$, $C$, Theorem 1, $A^2 \ge 4C$).
5. Click **↓ EXPORT CSV** at any time to download the complete run log.
6. No hardware connected? Click **◎ SIMULATE** to run a browser-side lumped thermal simulation of the exact anti-windup zone-PID controller.

---

## 6. Step-Test & Tuning Workflow

1. With the oven at ambient temperature, click **🧪 STEP TEST** in the dashboard or send `steptest:50:180` over serial (applies a safe 50% duty step for 180 s, capped at 80% duty and 230 °C safety cutoff).
2. On completion, the firmware calculates dead time $L$, time constant $T$, plant gain $K_{\text{pl}}$, $\alpha = 1/T$, $\beta = \alpha K_{\text{pl}}/O_{\max}$, Ziegler–Nichols starting gains, and prints the **Lyapunov stability table** (`[LYAP]`).
3. You can also feed externally measured curve parameters anytime via:
   ```text
   identify:<L_s>:<T_s>:<dT_ss_C>:<duty_pct>
   plant:<alpha>:<beta>
   lyapunov
   ```
4. Run the offline verification suite (`python tests/verify_control.py`) to validate zone transitions, anti-windup clamping, 50 Hz TPC rounding, and Lyapunov inequalities against your identified parameters.

---

## 7. Future Scope

- Multi-point IPC-7801A profiling with an auxiliary PCB-mounted Type-K thermocouple.
- Motorized exhaust damper / active fan-assisted cool-down profile tracking ($\le 6\,^\circ\text{C/s}$).
- Closed-loop thermal-model parameter adaptation & smart recipe generation from PCB thermal mass.
- Non-volatile NVS (`Preferences`) storage for calibrated $\alpha, \beta$ and custom profiles across reboots.
