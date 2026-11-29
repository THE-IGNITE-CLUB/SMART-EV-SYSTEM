# Smart EV System - BMS + Motor Controller in Verilog

This project is a small Electric Vehicle (EV) controller made in Verilog.
It does 2 main jobs together:
1. Protects the Battery (BMS)
2. Controls the Motor Speed (PI + PWM Controller)

## What Does This Project Do?

Imagine you are driving an EV. This system acts like a smart guard.

* It checks the battery all the time.
* If the battery is in danger, it stops the motor for safety.
* If the battery is getting hot or low, it reduces the speed.
* If everything is normal, it runs the motor at the speed you want.

## Main Parts

### 1. BMS Controller - Battery Guard
This part checks 4 battery cells.

* **Over-Voltage:** If any cell goes above 4.20V, it stops the system.
* **Under-Voltage:** If any cell goes below 3.00V, it stops the system.
* **Over-Temperature:** If temperature goes above 60°C, it stops the system.
* **Cell Balancing:** If any cell goes above 4.00V, it turns ON balancing to make all cells equal.

When there is a fault, `fault_flag = 1` and `contactor_on = 0`. The system will stay OFF until you press Reset.

### 2. Motor Controller - Speed Control
This part controls the motor speed.

* You give a Target Speed (`ref_speed`).
* It checks the Real Speed (`meas_speed`).
* It finds the difference (Error) and corrects it using PI Control.
* Then it makes a PWM signal to run the motor.

It does not use a multiplier. It uses simple Shift operations, so it is easy to make in hardware.

### 3. Supervisory Top - The Brain
This part connects BMS and Motor together.

* **Safety Rule:** Motor will run ONLY if Battery is safe.
  `motor_en = contactor_on AND no fault`

* **Limp-Home Mode:** If temperature is more than 50°C OR Battery (SoC) is less than 20%, it reduces the motor power to 50%. This is to save the battery and let you reach home safely.

## Simple Table - Important Values

| What | Value | What Happens? |
| :--- | :---: | :--- |
| Cell Voltage High | More than 4.20V | Fault - System OFF |
| Cell Voltage Low | Less than 3.00V | Fault - System OFF |
| Temperature High | More than 60°C | Fault - System OFF |
| Balancing ON | More than 4.00V | Balancing Starts |
| Too Hot / Low Battery | 50°C / 20% Battery | Speed Reduced to 50% |
| Normal | All OK | Motor Runs at Full Speed |

## Files in This Project

| File | What is Inside? |
| :--- | :--- |
| `design.sv` | Main Code - BMS + Motor + Top Module |
| `testbench.sv` | Test Code - To check if design is working |
| `README.md` | This File - Project Explanation |

## How To Run?

1. Open EDA Playground or any Verilog Simulator.
2. Copy `design.sv` and `testbench.sv`.
3. Run the simulation.
4. See the waveform. Check `pwm_out`, `fault_flag`, and `duty_mon`.

## Team

**Author:** Malla Manas
**Author:** Devarakonda Charan
**Co-Author:** [Partner\ Name]

**Project:** Smart EV Supervisory System (BMS + Motor PI/PWM)
