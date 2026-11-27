# Edge-Intelligent Condition Monitoring & Predictive Maintenance System

[![Platform](https://img.shields.io/badge/MCU-ESP32--WROOM--32-blue.svg)](https://www.espressif.com/)
[![TinyML](https://img.shields.io/badge/TinyML-Edge%20Impulse%20(int8)-brightgreen.svg)](https://edgeimpulse.com/)
[![IoT](https://img.shields.io/badge/Telemetry-MQTT%20%7C%20ThingSpeak-orange.svg)](https://thingspeak.com/)
[![License](https://img.shields.io/badge/License-MIT-lightgrey.svg)](LICENSE)

An autonomous, edge-native condition monitoring and predictive maintenance node for three-phase squirrel-cage induction motors, built on a dual-core **ESP32 microcontroller** with on-chip **256-point FFT DSP**, **int8-quantized TinyML inference**, a **calibrated deterministic stress engine**, and **sub-50 ms offline safety actuation**.

> **Core Thesis — Shifting from Cloud Computing to Edge Computing:**  
> Conventional IIoT platforms stream raw high-frequency sensor data to remote cloud servers, incurring multi-second latency, saturating bandwidth, exposing plant data, and failing when Wi-Fi drops. This system moves signal processing, TinyML inference, and fail-safe machine protection 100% onto the ESP32 at the motor boundary, relegating ThingSpeak strictly to non-critical supervisory logging.

---

## Key Engineering Highlights

* **Dynamic Hardware UART2 Multiplexing:** Polls three independent PZEM-004T v3.0 power transducers by dynamically remapping ESP32 `HardwareSerial(2)` across GPIO pairs `(16/17)`, `(25/26)`, and `(32/33)` with calibrated settle delays—eliminating Modbus bus collisions, external multiplexer ICs, and CPU-blocking `SoftwareSerial` Watchdog crashes.
* **On-Chip Spectral DSP & Dynamic Gravity Cancellation:** Samples triaxial vibration via an ADXL345 at **800 Hz**, strips orientation-dependent gravitational DC bias via 256-sample dynamic AC-coupling, runs a **256-point Hamming-windowed Radix-2 FFT**, and integrates frequency-domain vibration velocity ($v_{\text{RMS}}$ in mm/s).
* **Decoupled Hybrid Intelligence:** Runs an EON™-compiled **int8 Keras neural regression model** (1.00 ms latency, 1.20 KB RAM) alongside a deterministic **Composite Stress Index ($S_{\text{comp}} \in [1.0, 10.0]$)**. AI regression variance is architecturally decoupled from physical safety trips.
* **Non-Rigid Test-Bench Calibration:** Incorporates baseline deadbands ($5.0\text{–}25.0\text{ mm/s}$ vibration, $6.0\%\text{–}20.0\%$ phase unbalance) tailored for unbolted, mechanically compliant plinths—achieving **zero false-positive warnings** during normal unloaded running.
* **Sub-50 ms Offline Safety Interlock:** Isolates real-time sensing and protection on **Core 1** while **Core 0** handles non-blocking MQTT uploads. Latches a continuous flatline acoustic alarm in **39.65 ms** upon overcurrent ($I_{\max} > 1.65\text{ A}$)—**411× faster** than a 16.3 s cloud polling loop, with 100% uptime during network outages.

---

## System Architecture

```text
                     +---------------------------------------+
                     |    Three-Phase Induction Motor Rig    |
                     |   (0.75 HP / 415 V AC / 50 Hz / 1.6A) |
                     +---------------------------------------+
                        |                 |               |
           Mechanical Vib |       Electrical |       Thermal |
                        v                 v               v
                 [ ADXL345 MEMS ]   [ 3x PZEM-004T ]  [ DS18B20 ]
                 [ Accelerometer]   [  Power CTs   ]  [  Probe  ]
                        |                 |               |
                   I2C @ 400kHz     Dynamic UART2     1-Wire Bus
                   (GPIO 21/22)    (16/17,25/26,32/33) (GPIO 4)
                        |                 |               |
                        +--------+--------+---------------+
                                 |
                                 v
+-------------------------------------------------------------------------+
|                       ESP32-WROOM-32 DUAL-CORE MCU                      |
|                                                                         |
|  CORE 1 (Deterministic DSP & Safety)  CORE 0 (Asynchronous Telemetry)   |
|  +---------------------------------+  +-------------------------------+ |
|  | • Dynamic UART2 Multiplexing    |  | • FreeRTOS Background Stack   | |
|  | • 800 Hz Sampling & AC-Coupling |  | • Wi-Fi 802.11 b/g/n Client   | |
|  | • 256-Point Hamming FFT & v_RMS |  | • PubSubClient MQTT Library   | |
|  | • int8 TinyML Load Regression   |  | • 512-Byte Payload Buffer     | |
|  | • Calibrated Stress Engine      |  | • Non-Blocking 15 s Sync      | |
|  | • Sub-50 ms Local Safety Trip   |  +-------------------------------+ |
|  +---------------------------------+                  |                 |
+-------------------|-----------------------------------|-----------------+
                    |                                   |
           Local GPIO Actuation                8-Field MQTT Payload
                    |                                   |
                    v                                   v
+------------------------------------+ +----------------------------------+
|        LOCAL FAIL-SAFE INTERLOCK   | |     THINGSPEAK IoT DASHBOARD     |
| • Active Flatline Buzzer (GPIO 5)  | | • Fields 1–3: Currents L1,L2,L3  |
| • Green LED  (Normal/OFF, GPIO 13) | | • Field 4: Total Active Power    |
| • Amber LED  (Mild Load,  GPIO 14) | | • Field 5: Frame Temperature     |
| • Red LED    (Heavy/Trip, GPIO 27) | | • Field 6: Vibration Velocity    |
+------------------------------------+ | • Field 7: TinyML Load Score     |
                                       | • Field 8: Composite Stress      |
                                       +----------------------------------+
```

---

## Hardware Specifications & Pinout Mapping

### Test Rig Under Evaluation
* **Motor:** 0.75 HP (0.55 kW), 415 V AC, 50 Hz, 1.60 A rated three-phase squirrel-cage induction motor mounted on an unbolted compliant test plinth.
* **Loading Mechanism:** Mechanical friction-belt dynamometer with calibrated spring balances (0 kg unloaded, 5 kg mild load, 10 kg heavy load, >1.65 A overload fault injection).

### ESP32-WROOM-32 GPIO Interconnect Schedule

| Subsystem / Sensor | Signal / Pin | ESP32 GPIO | Bus / Protocol | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **PZEM-004T #1 (Phase L1)** | TX / RX | **GPIO 16 / GPIO 17** | Hardware UART2 (Multiplexed) | 9600 baud Modbus RTU, 5 V supply |
| **PZEM-004T #2 (Phase L2)** | TX / RX | **GPIO 25 / GPIO 26** | Hardware UART2 (Multiplexed) | 9600 baud Modbus RTU, 5 V supply |
| **PZEM-004T #3 (Phase L3)** | TX / RX | **GPIO 32 / GPIO 33** | Hardware UART2 (Multiplexed) | 9600 baud Modbus RTU, 5 V supply |
| **ADXL345 Accelerometer** | SDA / SCL | **GPIO 21 / GPIO 22** | I²C Fast-Mode (400 kHz) | 3.3 V, ±16g, 800 Hz ODR, `0x53` (4.7 kΩ pull-ups) |
| **DS18B20 Temp Probe** | Data | **GPIO 4** | 1-Wire Digital Bus | 3.3 V, 12-bit resolution (4.7 kΩ pull-up) |
| **Active 5V Piezo Buzzer** | Control (-) | **GPIO 5** | Digital Output (Active LOW) | Latched continuous flatline at $I_{\max} > 1.65\text{ A}$ |
| **Green Indicator LED** | Anode (+) | **GPIO 13** | Digital Output (Active HIGH) | Standby / Normal (330 Ω series resistor) |
| **Amber Indicator LED** | Anode (+) | **GPIO 14** | Digital Output (Active HIGH) | Mild Load warning (330 Ω series resistor) |
| **Red Indicator LED** | Anode (+) | **GPIO 27** | Digital Output (Active HIGH) | Heavy Load / Critical Trip (330 Ω series resistor) |

---

## Signal Processing, TinyML & Stress Engine

### 1. On-Chip Vibration DSP
* **Dynamic AC-Coupling:** Computes mean DC offset $\bar{a}_{DC}$ across $N = 256$ vertical samples ($a_z[n]$) and subtracts it to remove tilt/gravity bias before evaluating true dynamic RMS acceleration ($a_{\text{RMS}}$).
* **Spectral Velocity Integration:** Applies a symmetric Hamming window and 256-point Radix-2 FFT to locate dominant frequency $f_{\text{dom}}$ (bin resolution $800 / 256 = 3.125\text{ Hz}$), then computes ISO-aligned velocity:
  $$v_{\text{RMS}} = \frac{a_{\text{RMS}} \cdot 1000}{2\pi f_{\text{dom}}} \quad (\text{for } f_{\text{dom}} \ge 5.0\text{ Hz})$$

### 2. TinyML Regression Pipeline (Edge Impulse)
* **Input Vector (1 Hz):** $\mathbf{z}(t) = [I_{L1},\; I_{L2},\; I_{L3},\; T,\; a_{\text{RMS}}^{\text{train}},\; f_{\text{dom}}]^T$
* **Impulse Design:** 3000 ms window, 1000 ms stride $\rightarrow$ Flatten DSP block (statistical features + Z-score normalisation) $\rightarrow$ Keras Dense Neural Network (ReLU hidden layers with 20% dropout, linear output neuron predicting continuous load score $\hat{L} \in [1.0, 10.0]$).
* **Compiler & Quantization:** Edge Impulse EON™ Compiler with symmetric 8-bit integer (`int8`) post-training quantization.

### 3. Calibrated Deterministic Composite Stress Engine
Each physical domain is normalised to a $1.0\text{–}10.0$ scale and combined via worst-case envelope $S_{\text{comp}} = \max(S_{\text{temp}}, S_{\text{vib}}, S_{\text{curr}}, S_{\text{unb}})$:
* **Thermal ($S_{\text{temp}}$):** Linearly mapped from $40^\circ\text{C}$ to $95^\circ\text{C}$.
* **Vibration ($S_{\text{vib}}$):** Deadband below $5.0\text{ mm/s}$, mapped across $5.0\text{–}25.0\text{ mm/s}$.
* **Current ($S_{\text{curr}}$):** $0\text{–}1.60\text{ A} \rightarrow [1.0, 4.0]$; steep trip slope $1.60\text{–}1.65\text{ A} \rightarrow [4.0, 10.0]$.
* **Phase Unbalance ($S_{\text{unb}}$):** NEMA formula with $6.0\%$ deadband, mapped across $6.0\%\text{–}20.0\%$.

---

## Experimental Results & Benchmarks

### Multi-Regime Validation (Live Test Bench — ThingSpeak Feed #22441–22540)

| Operational Regime | Avg / Max Current | Active Power | Vib. Velocity ($v_{\text{RMS}}$) | Composite Stress ($S_{\text{comp}}$) | Local Actuation & Status String |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1. Standby (OFF)** | $0.00\text{ A}$ / $0.00\text{ A}$ | $0.0\text{ W}$ | $1.7\text{–}2.3\text{ mm/s}$ | **$0.00$** | Green LED, Silent (`HW:OFF_\|_STRESS:INACTIVE`) |
| **2. Normal Unloaded** | $0.99\text{ A}$ / $1.06\text{ A}$ | $109.8\text{ W}$ | $8.69\text{ mm/s}$ | **$2.98$** | Green LED, Silent (`HW:RUNNING_\|_STRESS:NORMAL`) |
| **3. Mild Load** | $1.08\text{–}1.29\text{ A}$ | $233.5\text{–}564.0\text{ W}$ | $9.83\text{ mm/s}$ | **$3.17\text{–}3.59$** | Amber LED, $1\times300\text{ ms}$ pulse (`HW:RUNNING_\|_STRESS:MILD_LOAD`) |
| **4. Heavy Load** | $1.30\text{–}1.64\text{ A}$ | $575.5\text{–}762.0\text{ W}$ | $15.0\text{–}19.8\text{ mm/s}$ | **$5.50\text{–}7.65$** | Red LED, $4\times50\text{ ms}$ pulses (`HW:RUNNING_\|_STRESS:HEAVY_LOAD`) |
| **5. Critical Overcurrent** | $1.60\text{ A}$ / **$1.67\text{ A}$** | **$776.7\text{ W}$** | $15.19\text{ mm/s}$ | **$10.00$** | Red LED, **Latched Flatline Alarm** (`HW:OVER_CURRENT_\|_STRESS:CRITICAL`) |

### TinyML Edge Footprint Benchmark (ESP32 Core 1)

| Metric | Baseline (`float32`) | Quantized (`int8`) | Optimization Gain |
| :--- | :--- | :--- | :--- |
| **Flash Footprint** | 14.24 KB | **10.80 KB** | 24.16% reduction |
| **Peak RAM Usage** | 4.18 KB | **1.20 KB** | 71.29% reduction |
| **Inference Latency** | 6.84 ms | **1.00 ms** | 85.38% speedup |

### Edge Autonomy vs. Cloud Latency Benchmark

| Execution Stage | Cloud-Dependent Topology | Proposed Edge Node | Improvement |
| :--- | :--- | :--- | :--- |
| **Sampling & Polling** | 15,000 ms (fixed interval) | 38.40 ms | 390× faster |
| **Fault Evaluation** | 450 ms (server compute) | 1.25 ms (local Core 1) | 360× faster |
| **Network Round-Trip** | 850 ms (WAN/MQTT) | **0.00 ms** (local GPIO) | Zero network reliance |
| **Total Trip Latency** | **16,300 ms (16.3 s)** | **39.65 ms** | **411× faster** |
| **Wi-Fi Outage Survival** | Total monitoring loss | **100% Operational** | Fail-safe offline |

---

## ThingSpeak 8-Field Telemetry Mapping

Published asynchronously every 15 seconds via MQTT (`PubSubClient`, 512-byte buffer):

| Field | Parameter | Unit |
| :--- | :--- | :--- |
| `field1` | Phase $L_1$ Line Current ($I_{L1}$) | A |
| `field2` | Phase $L_2$ Line Current ($I_{L2}$) | A |
| `field3` | Phase $L_3$ Line Current ($I_{L3}$) | A |
| `field4` | Total Active Real Power ($P_{\text{total}}$) | W |
| `field5` | Stator Frame Surface Temperature ($T$) | °C |
| `field6` | Vibration Velocity ($v_{\text{RMS}}$) | mm/s |
| `field7` | TinyML Regression Load Score ($\hat{L}$) | 1.0–10.0 |
| `field8` | Calibrated Composite Stress Index ($S_{\text{comp}}$) | 1.0–10.0 |
| `status` | Structured State String | `HW:<STATE>_\|_STRESS:<LEVEL>` |

---

## Getting Started

### Prerequisites
* **Arduino IDE 2.x** (or PlatformIO) with **ESP32 Board Support Package** installed.
* Required libraries:
  * `PZEM004Tv30` (by Jakub Mandula)
  * `Adafruit_ADXL345` & `Adafruit_Sensor`
  * `arduinoFFT`
  * `OneWire` & `DallasTemperature`
  * `PubSubClient` (ensure `MQTT_MAX_PACKET_SIZE` / `setBufferSize(512)` is configured)
  * Exported Edge Impulse Arduino C++ library (`.zip` inside `tinyml_model/`)

### Setup & Flashing
1. Clone the repository:
   ```bash
   git clone [https://github.com/lakshman-maker/Edge-Intelligent-Condition-Monitoring-System.git](https://github.com/lakshman-maker/Edge-Intelligent-Condition-Monitoring-System.git)
   cd Edge-Intelligent-Condition-Monitoring-System
   ```
2. Create your local credentials file:
   ```bash
   cp firmware/edge_condition_monitoring/secrets_template.h firmware/edge_condition_monitoring/secrets.h
   ```
   Edit `secrets.h` with your Wi-Fi and ThingSpeak MQTT credentials.
3. Open `firmware/edge_condition_monitoring/edge_condition_monitoring.ino` in Arduino IDE, select **ESP32 Dev Module**, and flash at 115200 baud.
4. Open the Serial Monitor (115200 baud) to verify multiplexed PZEM polling, FFT dominant frequency, TinyML inference scores, and MQTT publish acknowledgements.

---

## Future Roadmap
* **Closed-Loop Galvanic Isolation:** Drive an optoisolated Solid-State Relay (SSR) or contactor shunt-trip coil directly from the sub-50 ms overcurrent interlock to physically disconnect the 415 V mains supply.
* **Custom Industrial PCB:** Migrate breadboard/perfboard wiring to a multi-layer PCB with optocoupled RS-485 Modbus lines, TVS diodes, and screw terminals.
* **VFD Dynamic Frequency Tracking:** Synchronise FFT windowing with inverter switching frequencies for variable-speed motor drives.
* **On-Device RUL Prognostics:** Upgrade the TinyML pipeline to lightweight temporal models (1D-CNN / TCN) for Remaining Useful Life estimation.

---

## License
Distributed under the MIT License. See `LICENSE` for details.
