# Self Balancing Robot

A two-wheeled self-balancing robot built using an Arduino microcontroller and an MPU6050 IMU sensor. The robot maintains its balance by continuously estimating its tilt angle and adjusting the motor speed using a PID control algorithm.

## Features

* Real-time self-balancing using PID control
* Tilt angle estimation with MPU6050 (Accelerometer + Gyroscope)
* DC motor control using an L298N motor driver
* Adjustable PID parameters for tuning
* Arduino-based implementation
* Easy to modify and extend

---

## Hardware Requirements

* Arduino Uno / Nano
* MPU6050 IMU Sensor
* L298N Motor Driver
* 2 × DC Geared Motors
* 2 × Robot Wheels
* Robot Chassis
* Rechargeable Battery (7.4V–12V recommended)
* Jumper Wires
* Power Switch

---

## Software Requirements

* Arduino IDE
* MPU6050 Library
* Wire Library
* PID Library (if used in the project)

---

## Project Structure

```text
SelfBalancingRobot/
├── Self_Balancing_Robot.ino
├── README.md
└── images/                (optional)
```

---

## Working Principle

1. The MPU6050 continuously measures acceleration and angular velocity.
2. The robot estimates its tilt angle using sensor data.
3. A PID controller calculates the correction required to maintain balance.
4. The Arduino sends PWM signals to the motor driver.
5. The motors rotate forward or backward to keep the robot upright.

---

## Circuit Components

| Component          | Purpose              |
| ------------------ | -------------------- |
| Arduino Uno/Nano   | Main controller      |
| MPU6050            | Measures tilt angle  |
| L298N Motor Driver | Drives the DC motors |
| DC Motors          | Robot movement       |
| Battery            | Power supply         |

---

## Installation

1. Clone the repository:

```bash
git clone https://github.com/abhayiitj2027/SelfBalancingRobot.git
```

2. Open the Arduino sketch in the Arduino IDE.

3. Install the required libraries.

4. Connect the hardware according to your wiring.

5. Upload the code to the Arduino board.

---

## PID Tuning

The balancing performance depends on the PID constants:

* **Kp** – Proportional Gain
* **Ki** – Integral Gain
* **Kd** – Derivative Gain

Tune these values according to your robot's weight, motor characteristics, and center of gravity.

---

## Future Improvements

* Bluetooth control
* Wi-Fi monitoring
* Mobile application
* Speed and direction control
* Kalman or Complementary Filter implementation
* Obstacle avoidance
* Battery voltage monitoring

---

## Author

**Abhay**

GitHub: https://github.com/abhayiitj2027

---

## License

This project is intended for educational and research purposes. Add an open-source license (such as MIT) if you plan to distribute it publicly.
