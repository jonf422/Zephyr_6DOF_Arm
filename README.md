# Zephyr 6-DOF Robotic Arm

A six-degree-of-freedom robotic arm controlled by a wireless Xbox controller, built on two microcontrollers. An **ESP32** bridges the controller's Bluetooth Low Energy (BLE) connection to UART, and an **STM32F411CE** running the **Zephyr RTOS** runs a fixed-rate motion control loop that drives six servos through a **PCA9685** PWM controller over I²C.

This was the final project for CMPE 3990 (Microcontrollers II) at the University of Vermont. It replaces the reference arm's Arduino/potentiometer control with a layered, RTOS-based control system.

▶️ **Demo video:** https://youtube.com/shorts/rKukt8afyIg

![System architecture](Final%20Report/images/system_architecture.png)

## Features

- **Wireless control:** an Xbox controller connects over BLE to an ESP32, which packs 12 buttons into a 16-bit bitmask.
- **Custom UART protocol:** 6-byte frames with a start byte, frame counter and 16-bit checksum, sent at a fixed ~50 Hz. The format is defined once in a header shared by both firmware projects.
- **Interrupt-driven receiver:** the STM32 syncs on the start byte, validates each frame in the UART interrupt, and passes valid frames to the control thread through a Zephyr message queue.
- **50 Hz motion control:** a periodic kernel timer runs a per-joint trajectory generator with velocity limiting (90°/s), acceleration limiting (360°/s²) and joint-angle limits.
- **Link supervision:** if no valid frame arrives for 200 ms, all joints decelerate and hold position, and the onboard LED shows the link state.
- **Devicetree-described hardware:** each servo's PCA9685 channel and pulse range live in the board overlay, so retargeting hardware needs no code changes.

## Hardware

| Component | Qty | Role |
|---|---|---|
| WeAct Black Pill (STM32F411CE) | 1 | Main controller, Zephyr RTOS |
| ESP32 DevKitC | 1 | BLE-to-UART controller bridge |
| Xbox Wireless Controller (BLE firmware) | 1 | User input |
| PCA9685 16-channel PWM breakout | 1 | Servo signal generation (I²C address 0x40) |
| MG996R servos | 3 | Base, shoulder, elbow |
| Micro servos | 3 | Wrist roll, wrist pitch, gripper |
| 5 V bench supply (≥3 A) | 1 | Servo power |
| ST-LINK/V2 | 1 | Flashing and debugging (SWD) |

The mechanical design is the open-source [OmArTronics DIY 6-DOF robotic arm](https://omartronics.com/diy-6-dof-robotic-arm-build/). The printed parts are licensed by their designer and are **not** included in this repository.

### Wiring

| From | To | Notes |
|---|---|---|
| ESP32 GPIO17 (TX2) | Black Pill PA3 (USART2 RX) | 115200 baud, 8N1 |
| Black Pill PB8 | PCA9685 SCL | I2C1, 100 kHz |
| Black Pill PB9 | PCA9685 SDA | |
| Black Pill 3V3 | PCA9685 VCC | Logic power only |
| PCA9685 OE | GND | Outputs always enabled |
| 5 V supply + | PCA9685 V+ terminal | Servo power |
| PCA9685 PWM 0–5 | Servos 0–5 | See the joint table below |
| All GNDs | Common ground | Black Pill, ESP32, PCA9685, supply |

The full KiCad schematic is in [`arm_schematic/`](arm_schematic/) (exported to [`docs/Schematic.png`](docs/Schematic.png)).

## Controls

| Ch | Joint | + direction | − direction |
|---|---|---|---|
| 0 | Base | D-pad Left | D-pad Right |
| 1 | Shoulder | D-pad Up | D-pad Down |
| 2 | Elbow | X | B |
| 3 | Wrist roll | Y | A |
| 4 | Wrist pitch | Left Trigger | Right Trigger |
| 5 | Gripper | Left Bumper | Right Bumper |

Joint *j* uses button bit `2j` for + and `2j+1` for −, as defined in `arm_protocol.h`. Holding a button ramps the joint up to full speed; releasing it ramps the joint to a stop.

## UART Frame Protocol

```
 byte:   0        1        2          3          4         5
       +------+-------+----------+----------+---------+---------+
       | 0xAA | count | btn low  | btn high | sum low | sum high|
       +------+-------+----------+----------+---------+---------+
```

- **count:** an 8-bit frame counter, incremented every frame, used to detect lost frames
- **buttons:** a 16-bit bitmask, little-endian
- **checksum:** the 16-bit sum of bytes 1–3

Encoding and decoding are byte-by-byte, so struct padding and byte order never affect the data on the wire. A frame takes about 521 µs at 115200 baud, about 2.6% of each 20 ms period.

![Annotated UART frame](Final%20Report/images/task4_dpad_left_annotated.png)

## Control Loop (STM32)

Every 20 ms, triggered by a `k_timer`:

1. Drain the message queue and keep the newest frame.
2. If no frame has arrived for 200 ms, treat all buttons as released.
3. For each joint: convert its button pair into a direction (+1, 0 or −1), then a target velocity.
4. Limit the velocity change to 360°/s², which gives trapezoidal velocity profiles.
5. Integrate velocity into position and clamp it to the joint's limits.
6. Write the new angle to the PCA9685 only when the rounded value changes.

This is an open-loop trajectory generator: each hobby servo closes its own position loop internally, and the STM32 supplies smooth, limited setpoints.

## Repository Structure

```
Zephyr_6DOF_Arm/
├── Final_firmware/
│   ├── arm_controller_esp/            ESP32 BLE bridge (PlatformIO, Arduino)
│   └── stm_zephyr_real_time_control/  STM32 control firmware (Zephyr)
├── Task1/arm_controller_esp/          Reading the Xbox controller on the ESP32
├── Task2/stm_zephyr_blink_servo/      Zephyr bring-up: GPIO and timer PWM
├── Task3/stm_zephyr_uart_i2c/         UART commands -> PCA9685 over I²C
├── Task4/
│   ├── arm_controller_esp/            ESP32 frame encoder
│   └── esp_to_stm_protocol/           STM32 frame receiver
├── arm_schematic/                     KiCad schematic and custom symbols
├── docs/                              Proposal, presentations, schematic image
└── Final Report/                      Project report (PDF) and figures
```

Each task folder is a standalone project that builds on the previous one. For the complete system, use `Final_firmware/`.

## Building and Flashing

### ESP32 (PlatformIO)

```bash
cd Final_firmware/arm_controller_esp
pio run -t upload
pio device monitor        # 115200 baud
```

The [BLE-Gamepad-Client](https://github.com/tbekas/BLE-Gamepad-Client) library is fetched automatically. The controller needs Microsoft's BLE firmware (5.x), which you can install through the Xbox Accessories app. Put the controller in pairing mode after the ESP32 boots.

### STM32 (Zephyr)

Requires a Zephyr workspace with `ZEPHYR_BASE` set and the Zephyr SDK installed. See the [Getting Started Guide](https://docs.zephyrproject.org/latest/develop/getting_started/index.html). This project was developed with Zephyr 4.5.99 and SDK 1.0.1 on Windows.

```bash
cd Final_firmware/stm_zephyr_real_time_control
west build -p always -b blackpill_f411ce
west flash                # ST-LINK via STM32CubeProgrammer
```

`CMakeLists.txt` sets the board, selects the STM32CubeProgrammer flash runner, and enables the `cdc-acm-console` snippet, so the console appears as a USB serial port on the Black Pill's USB-C connector.


## Documentation

- [Final report (PDF)](Final%20Report/CMPE_3990_Final_Project.pdf)
- [Final presentation](docs/CMPE3990%20Final%20Project%20Presentation.pdf)
- [Project proposal](docs/CMPE3990%20Final%20Project%20Proposal.pdf)

## Acknowledgments

- Arm design: [OmArTronics](https://omartronics.com/diy-6-dof-robotic-arm-build/)
- BLE controller library: [tbekas/BLE-Gamepad-Client](https://github.com/tbekas/BLE-Gamepad-Client)
- RTOS: [Zephyr Project](https://www.zephyrproject.org/)

Author: Jonathan Freed