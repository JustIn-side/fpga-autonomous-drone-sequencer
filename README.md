# Autonomous Drone Mission Sequencer (FPGA / VHDL)

![VHDL](https://img.shields.io/badge/Language-VHDL--93%2F2008-00599C?style=flat-square)
![FPGA](https://img.shields.io/badge/Target-Xilinx%20Artix--7%20(Nexys%20A7)-E02020?style=flat-square)
![Clock](https://img.shields.io/badge/Clock-100%20MHz-2E8B57?style=flat-square)
![Toolchain](https://img.shields.io/badge/Toolchain-Xilinx%20Vivado-4B0082?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-blue?style=flat-square)

A modular, deterministic hardware flight-mission controller implemented in **VHDL** for the **Digilent Nexys A7** development board (**Xilinx Artix-7 FPGA**, `100 MHz` internal oscillator). Designed for the *Digital System Design (PSN)* course at the **Technical University of Cluj-Napoca (UTCN)**, Faculty of Automation and Computer Science.

> [!NOTE]
> **Documentation & Source Provenance:** The original Romanian engineering specification report is archived in [`docs/Proiect_PSN_Secventiator_Drona_RO.docx`](docs/Proiect_PSN_Secventiator_Drona_RO.docx) (May 2026, Advisor: Maria Zubascu). The modular VHDL RTL, XDC constraints, Vivado build script, and self-checking testbench in this repository implement the complete documented Nexys A7 architecture cleanly using standard IEEE libraries (`std_logic_1164` and `numeric_std`).

---

## 1. Overview & Architectural Rationale

In safety-critical avionics and autonomous flight sequencing, relying purely on sequential software introduces risks of blocking loops, unpredictable interrupt latency, and undefined states. This project addresses those risks in hardware:

- **Deterministic Cycle-Accurate FSM:** A hardware **Finite State Machine (FSM)** ensures the drone occupies exactly one well-defined flight state at every `100 MHz` clock edge.
- **Control vs. Execution Decoupling:** Separating the decision unit (`mission_fsm`) from execution peripherals (`precheck_timer_10s`, `pwm_motor_driver`, `bram_mission_logger`, `ssd_bcd_driver`) allows independent unit simulation and straightforward sensor/actuator replacement (e.g., swapping switch-simulated sensors for real I2C/SPI ultrasonic or IMU peripherals without touching core mission logic).
- **Aerospace-Style Asynchronous Fail-Safe Override:** Critical battery (`SW0`) and GPS signal-loss (`SW2`) faults trigger a global high-priority override directly to `SE: EMERGENCY`, cutting motor PWM output instantaneously regardless of the active flight state.

---

## 2. System Block Architecture

```mermaid
flowchart LR
    CLK["100 MHz Clock<br/>(E3)"] --> MPG["MPG Debouncer<br/>(2-FF Sync + Counter)"]
    BTNU["BTNU Step / Start"] --> MPG
    SW["SW[4:0] Sensors &<br/>SW[15:11] BRAM Read"] --> FSM

    MPG -->|btn_pulse| FSM["Control Unit<br/>8-State Hybrid<br/>Mealy-Moore FSM"]
    FSM -->|timer_en| TMR["32-bit Pre-Check<br/>Hardware Timer<br/>(10 s @ 100 MHz)"]
    TMR -->|timp_expirat| FSM

    FSM -->|motor_en, duty| PWM["PWM Motor Driver<br/>(25 kHz -> Pmod JA)"]
    FSM -->|led_out| LEDS["Status LEDs<br/>LED[3:0]"]
    FSM -->|glyph, state_we| BRAM["BRAM Mission<br/>History Logger<br/>(16 x 4-bit)"]
    FSM -->|glyph| SSD["Multiplexed<br/>7-Segment BCD<br/>Display Driver"]
    BRAM -->|hist_glyph| SSD
```

### Original Project Block Diagram (UTCN PSN Report)

<p align="center">
  <img src="docs/figures/fig1_block_architecture.png" alt="Autonomous Drone Sequencer Block Architecture" width="620">
</p>

---

## 3. Hybrid Mealy–Moore 8-State Control Unit

The control unit combines **Moore** and **Mealy** semantics:

- **Moore outputs** drive visual telemetry (`LED[3:0]` and the 7-segment mission glyph `'0'`, `'C'`, `'2'`, `'3'`, `'4'`, `'5'`, `'6'`, `'E'`) strictly from the registered state for glitch-free observability.
- **Mealy / global asynchronous priority logic** responds immediately to safety-critical sensor faults (`SW0` low battery, `SW2` GPS loss) and navigation obstacle holds (`SW1`) without stalling in intermediate states.

```mermaid
stateDiagram-v2
    [*] --> S0_IDLE : reset
    S0_IDLE --> SC_PRECHECK : BTNU = 1
    SC_PRECHECK --> S2_TAKEOFF : Timer = 10 s
    S2_TAKEOFF --> S3_NAV : BTNU = 1
    S3_NAV --> S3_NAV : SW1 = 1 (Obstacle Hold)
    S3_NAV --> S5_RETURN : SW3 = 1 (Return Home)
    S3_NAV --> S4_DELIVERY : BTNU = 1 & SW1 = 0
    S4_DELIVERY --> S5_RETURN : BTNU = 1
    S5_RETURN --> S6_LANDING : BTNU = 1
    S6_LANDING --> S0_IDLE : SW4 = 1 (Ground Confirm)
    S2_TAKEOFF --> SE_EMERGENCY : SW0 = 1 or SW2 = 1
    S3_NAV --> SE_EMERGENCY : SW0 = 1 or SW2 = 1
    S4_DELIVERY --> SE_EMERGENCY : SW0 = 1 or SW2 = 1
    S5_RETURN --> SE_EMERGENCY : SW0 = 1 or SW2 = 1
    S6_LANDING --> SE_EMERGENCY : SW0 = 1 or SW2 = 1
    SE_EMERGENCY --> S0_IDLE : Reset (after fault cleared)
```

### State Transition & Output Truth Table

| Current State | Input / Condition | Next State | 7-Seg Glyph | Status LEDs (`LED[3:0]`) | Action / Description |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **`S0: IDLE`** | `BTNU = 1` | `SC: PRE-CHECK` | `0` | `0000` | Standby at base; motors disabled. |
| **`SC: PRE-CHECK`** | `Timer = 10 s` (`10⁹` cycles) | `S2: TAKE-OFF` | `C` | `0000` | Hardware 10 s pre-flight verification countdown. |
| **`S2: TAKE-OFF`** | `BTNU = 1` | `S3: NAVIGATION` | `2` | `0000` | PWM motor actuation enabled (`JA`), ascending. |
| **`S3: NAVIGATION`** | `SW1 = 1` *(Obstacle)* | `S3: NAVIGATION` | `3` | `0001` (`LED0`) | Advance blocked; drone holds until path clears. |
| **`S3: NAVIGATION`** | `SW3 = 1` *(Return Home)* | `S5: RETURN` | `5` | `0101` (`LED2` + `LED0` indicator)* | Skips payload delivery and jumps directly to return. |
| **`S3: NAVIGATION`** | `BTNU = 1` & `SW1 = 0` | `S4: DELIVERY` | `4` | `0010` (`LED1`) | Path clear; proceeds to target payload release. |
| **`S4: DELIVERY`** | `BTNU = 1` | `S5: RETURN` | `4` | `0010` (`LED1`) | Payload delivered; waits for return command. |
| **`S5: RETURN`** | `BTNU = 1` | `S6: LANDING` | `5` | `0100` (`LED2`) | Autonomous return leg toward launch base. |
| **`S6: LANDING`** | `SW4 = 1` *(Ground Confirm)* | `S0: IDLE` | `6` | `0000` | Descent complete; interlocked until ground contact. |
| **ANY FLIGHT STATE (`S2..S6`)** | `SW0 = 1` *(Low Battery)* or `SW2 = 1` *(GPS Loss)* | **`SE: EMERGENCY`** | **`E`** | **`1000` (`LED3`)** | **Global fail-safe override:** immediate PWM cutoff. |

*\*Note: In the original PSN truth table, the `S3 -> S5` RTH override lights both `LED2` and `LED0` as an in-flight transition indication before settling on `LED2` in `S5`.*

### Original Control Unit Flowchart (UTCN PSN Report)

<p align="center">
  <img src="docs/figures/fig2_control_unit_flowchart.png" alt="Control Unit FSM Flowchart" width="600">
</p>

---

## 4. Hardware Modules & Nexys A7 Pin Mapping

| Module | File | Role & Key Parameters |
| :--- | :--- | :--- |
| **MPG Debouncer** | [`src/mpg_debouncer.vhd`](src/mpg_debouncer.vhd) | 2-FF metastability synchronizer + 16-bit debounce counter converting asynchronous `BTNU` presses into single-cycle pulses. |
| **10 s Hardware Timer** | [`src/precheck_timer_10s.vhd`](src/precheck_timer_10s.vhd) | 32-bit synchronous counter (`G_TARGET_CYCLES = 1_000_000_000` at `100 MHz`) with elapsed-seconds output for 7-seg countdown. |
| **Mission FSM** | [`src/mission_fsm.vhd`](src/mission_fsm.vhd) | 8-state hybrid Mealy–Moore controller, asynchronous fault override, `state_we` pulse generator for BRAM logging. |
| **PWM Motor Driver** | [`src/pwm_motor_driver.vhd`](src/pwm_motor_driver.vhd) | `25 kHz` (`4,000`-cycle period @ `100 MHz`) duty-modulated output on Pmod `JA[1]` with immediate combinational emergency cutoff. |
| **BRAM History Logger** | [`src/bram_mission_logger.vhd`](src/bram_mission_logger.vhd) | `16 × 4-bit` synchronous Block RAM storing mission state transitions for post-flight switch-addressed readout. |
| **7-Segment BCD Driver** | [`src/ssd_bcd_driver.vhd`](src/ssd_bcd_driver.vhd) | Multiplexed 8-digit active-low display controller (`~1 kHz` scan) showing current glyph, countdown timer, and BRAM history. |
| **Top-Level Wrapper** | [`src/top_drone_sequencer.vhd`](src/top_drone_sequencer.vhd) | Structural integration mapped to Nexys A7-100T constraints. |

### Nexys A7-100T I/O Summary

- **Inputs:** `E3` (`100 MHz` clk), `C12` (`CPU_RESETN`), `M18` (`BTNU`), `SW0` (Low Battery), `SW1` (Obstacle), `SW2` (GPS Loss), `SW3` (Return Home), `SW4` (Ground Contact Confirm), `SW[14:11]` (BRAM Read Address), `SW15` (History View Mode).
- **Outputs:** `LED[3:0]` (Navigation, Payload, Return, Emergency), `LED[7:4]` (BRAM entry count), `LED[15]` (Motor PWM active indicator), `Pmod JA[1]` (`C17`, `25 kHz` motor PWM), 8-digit multiplexed 7-segment display (`CA..CG`, `AN[7:0]`).

---

## 5. Repository Structure

```text
fpga-autonomous-drone-sequencer/
├── constraints/
│   └── Nexys-A7-100T.xdc              # Digilent Nexys A7-100T pin constraints
├── docs/
│   ├── figures/
│   │   ├── fig1_block_architecture.png
│   │   └── fig2_control_unit_flowchart.png
│   └── Proiect_PSN_Secventiator_Drona_RO.docx
├── scripts/
│   └── create_vivado_project.tcl      # Automated Vivado project creation script
├── sim/
│   └── tb_drone_sequencer.vhd         # Self-checking nominal + emergency testbench
├── src/
│   ├── bram_mission_logger.vhd
│   ├── mission_fsm.vhd
│   ├── mpg_debouncer.vhd
│   ├── precheck_timer_10s.vhd
│   ├── pwm_motor_driver.vhd
│   ├── ssd_bcd_driver.vhd
│   └── top_drone_sequencer.vhd
├── .gitignore
├── LICENSE
└── README.md
```

---

## 6. Simulation & Build (Xilinx Vivado)

To create the project, run the self-checking behavioral testbench, and open the RTL schematic in **Xilinx Vivado**:

```bash
vivado -mode batch -source scripts/create_vivado_project.tcl
```

Or inside the Vivado Tcl Console:

```tcl
source scripts/create_vivado_project.tcl
launch_simulation
run all
```

The testbench (`sim/tb_drone_sequencer.vhd`) overrides `G_TARGET_CYCLES => 50` and `G_DEBOUNCE_LIMIT => 4` for fast simulation and verifies:
1. Full nominal mission progression (`S0 -> SC -> S2 -> S3 -> S4 -> S5 -> S6 -> S0`).
2. Obstacle hold blocking transition (`SW1 = 1` inside `S3`).
3. BRAM mission-history capture and address readout.
4. Mid-flight emergency override (`SW0 = 1` inside `S3`) forcing glyph `'E'`, `LED3 = '1'`, and immediate `ja_pwm = '0'`.

---

## 7. Planned Future Extensions

- **UART Telemetry Link:** Real-time serial telemetry (state ID, elapsed flight time, fault flags) to a ground control station.
- **Real Sensor Integration (I2C/SPI):** Replacing simulated slide switches with ultrasonic rangefinders and a 6-axis IMU for obstacle avoidance and attitude stabilization.
- **Hardware PID Controller in VHDL:** Closed-loop altitude and rotor-speed stabilization using fixed-point arithmetic.
- **SPI SD-Card "Black Box":** Persistent non-volatile flight-data logging for post-mission diagnostics.
- **Wireless Command Link:** Bluetooth / RF transceiver command interface replacing physical push-button inputs.

---

## References

1. V. A. Pedroni, *Circuit Design with VHDL*, MIT Press, 2004.
2. Digilent Inc., *Nexys A7™ FPGA Board Reference Manual*, [digilent.com/reference](https://digilent.com/reference/).
3. AMD Xilinx, *Vivado Design Suite User Guide: Logic Simulation (UG900)*.

## Author

**Iustin Loghin** — B.Sc. Computer Science & Information Technology (CTI), Technical University of Cluj-Napoca (UTCN)  
[LinkedIn](https://www.linkedin.com/in/iustin-loghin-003a02410/) · [GitHub](https://github.com/JustIn-side) · `loghiniustin06@gmail.com`
