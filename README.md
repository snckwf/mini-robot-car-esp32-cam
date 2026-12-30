# Mini robot car with ESP32 and ESP32-CAM

[![Mini robot car with ESP32 and ESP32-CAM](images/cover.png)](https://www.emgi.it/en/2026/12/08/mini-robot-car-esp32-cam-live-video/)

A small two-wheeled robot with **live video**: an **ESP32 DevKit** drives motors, servo and sonar and serves the web page with the joystick, an **ESP32-CAM** sends the video. Manual driving from the phone or **autonomous mode** with obstacle avoidance, no app and no router.

## 📖 [Read the full article on eMGi.it](https://www.emgi.it/en/2026/12/08/mini-robot-car-esp32-cam-live-video/)

Parts list, costs, wiring, 3D parts, assembly and settings are all explained there.

## 📦 Download

**[mini-robot-car-esp32-cam-electronics.zip](https://github.com/snckwf/mini-robot-car-esp32-cam/raw/main/mini-robot-car-esp32-cam-electronics.zip)** (0.2 MB): the two Arduino sketches and the wiring diagram.

The 3D parts, the assembly guide and the complete project are [in the article](https://www.emgi.it/en/2026/12/08/mini-robot-car-esp32-cam-live-video/).

**Hardware:** ESP32 DevKit 30 pins, ESP32-CAM, L298N, 2 TT gear motors, HC-SR04, MG90S servo, 2×18650 cells (2S), 2S USB-C charging module, LM2596 step-down.

⚠️ Remove the 5V jumper of the L298N and set the LM2596 to 5.0 V before connecting the boards. Put a fuse on the battery pack.

## License

Code: [MIT](LICENSE) · guides, diagrams and images: [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)

All trademarks belong to their owners; this is an independent project.

**Massimiliano Sandrin** · [eMGi.it](https://www.emgi.it/en/)
