# PigeonDeterrent-AI

**A pigeon monitoring and repellence system using IoT and machine learning on the ESP32-CAM.**

PigeonDeterrent-AI scans an area with a camera mounted on a servo, checks each view for a pigeon, aims a nozzle at the bird and sprays water through a relay-switched pump. A password-protected web dashboard shows the live camera image, servo angles, pump state and an event log.

| | |
|---|---|
| **Course** | Internet of Things with Raspberry Pi (CSE 4794) |
| **Programme** | B.Tech. CSE (IoT), 7th Semester, Section 23412'O'3 |
| **Institute** | Centre for Internet of Things, ITER, Siksha 'O' Anusandhan (Deemed to be University), Bhubaneswar |
| **Supervisor** | Dr. Hara Prasad Tripathy, Assistant Professor, CIOT |
| **Group** | Group 5 |
| **Basis** | S. O. Ooko et al., *IoT and Machine Learning for Smart Bird Monitoring and Repellence*, IoT, 2025, 6(3), 46 |

<p align="center">
  <img src="images/prototype.jpg" alt="PigeonDeterrent-AI final prototype" width="640">
</p>

## Features

- **Scan and aim:** an MG90S servo rotates the camera over three positions (60°, 90° and 120°, visited in random order); an SG90 servo aims the nozzle at 140° or 90° depending on where the bird appears in the frame.
- **Water-spray repellence:** a 5 V relay switches the pump for a 3 s spray, with a cool-down between sweeps and a 30 s pump safety cut-off.
- **Non-blocking firmware:** a state machine (move, hold, infer, aim, spray, return, pause) keeps the web server responsive during the cycle.
- **Web dashboard:** live image, servo angles, pump state, event log, a manual pump test and over-the-air (OTA) updates, reachable at `http://pigeon-guard.local` (mDNS).
- **TinyML pipeline:** YOLOv8n trained on pigeon images and exported as a fully int8-quantized 92 × 92 TensorFlow Lite model with a C header for TensorFlow Lite Micro.
- **Separate power rails:** three Li-ion cells and an LM2596 buck converter supply the ESP32-CAM and servos; a fourth cell and a boost converter supply the relay and pump.

## System overview

<p align="center">
  <img src="images/block_diagram.png" alt="Block diagram" width="640">
</p>

### Hardware

| Component | Role |
|---|---|
| ESP32-CAM (AI-Thinker, OV2640) | Controller, camera, Wi-Fi dashboard |
| ESP32-CAM-MB | USB programming board |
| MG90S servo | Base rotation (scanning) |
| SG90 servo | Nozzle aiming |
| 5 V relay module and mini submersible pump | Water spray |
| LM2596 buck converter | 5 V for the ESP32-CAM and servos |
| Boost converter | 5 V for the relay and pump |
| 4 × 3.7 V 18650 Li-ion cells | Power |
| Heat sink, breadboard, jumper wires | Assembly |

Estimated component cost: about ₹2,377 (Indian Hobby Center prices). The itemised bill is in Appendix 02 of the report.

### Pin map (AI-Thinker ESP32-CAM)

| Signal | GPIO |
|---|---|
| MG90S base servo (`BASE_PIN`) | 13 |
| SG90 nozzle servo (`NOZZLE_PIN`) | 15 |
| Relay input (active-low) | 14 |

<p align="center">
  <img src="images/circuit_diagram.png" alt="Circuit diagram" width="640">
</p>

## Repository structure

```
PigeonDeterrent-AI/
├── firmware/pigeon_guard/pigeon_guard.ino   # ESP32-CAM Arduino sketch
├── model/export_model.py                    # YOLOv8 training and int8 TFLite export
├── docs/                                    # Project report (DOCX and PDF)
├── images/                                  # Prototype, diagrams, screenshots
├── .gitignore
└── README.md
```

## Getting started

### Firmware

1. Install the Arduino IDE and the **ESP32 board package**, then select **AI Thinker ESP32-CAM**.
2. Open `firmware/pigeon_guard/pigeon_guard.ino`.
3. Set your own values for `WIFI_SSID`, `WIFI_PASS`, `WEB_USER` and `WEB_PASS`. Do not commit real credentials.
4. Upload through the ESP32-CAM-MB board and open the serial monitor at 115200 baud.
5. Browse to `http://pigeon-guard.local` or the IP address printed on the serial monitor, and sign in.

Libraries: `WiFi`, `WebServer`, `ArduinoOTA`, `ESPmDNS`, `ESP32Servo`, `esp_camera`.

### Model export

```bash
pip install ultralytics tensorflow numpy
python model/export_model.py --train     # train YOLOv8n (expects dataset/data.yaml)
python model/export_model.py             # export int8 TFLite and pigeon_model_data.h
```

The script writes `tflite_out/pigeon_int8.tflite` and `pigeon_model_data.h`, and prints the model size and the operators to register in TFLite Micro.

## Performance

| Metric | Measured value |
|---|---|
| Model accuracy | 0.92 (92%) |
| Inference time | 3 seconds |
| Response latency | 5 seconds |
| Error rate | 0.08 (8%) |

Model: YOLOv8n quantized for TensorFlow Lite Micro, image size 92 × 92, batch size 16.

## Project status

| Part | Status |
|---|---|
| Scan, aim and spray cycle, pump safety timer | Built and run on the prototype |
| Web dashboard and OTA | Built and used during testing |
| YOLOv8n pigeon detector | Trained and evaluated (see Performance) |
| int8 92 × 92 export and C header | Script provided in `model/` |
| On-device inference (TFLite Micro) | **Not yet integrated.** Detection in the firmware is simulated (random, 30% pigeon) |
| Field testing and weather-proofing | Not done |

<p align="center">
  <img src="images/dashboard.png" alt="Dashboard" width="420">
  <img src="images/pigeon_detection_test.png" alt="Pigeon detection test" width="420">
</p>

## Documentation

The full report, with literature survey, system design, testing, firmware description and appendices, is in [`docs/PigeonDeterrent-AI_Project_Report.pdf`](docs/PigeonDeterrent-AI_Project_Report.pdf) (DOCX also provided).

## Future work

Integrate the quantized model into the firmware, measure spray effectiveness in the field, weather-proof the enclosure, and extend detection to more species.

## Team

| Name | Registration No. |
|---|---|
| Saadiya Farheen | 2341006003 |
| Ayushi Patra | 2341016263 |
| Om Soumya Darshan | 2341004014 |
| Sourav Chakrabarty | 2341003005 |
| Abhinab Kumar Das | 2341004024 |
| Abhijit Swain | 2341019643 |
| S N Prachi | 2341016338 |

## Acknowledgements

Thanks to Dr. Hara Prasad Tripathy and the Centre for Internet of Things, ITER, for guidance and laboratory facilities.

*Academic project. Not for safety-critical use.*
