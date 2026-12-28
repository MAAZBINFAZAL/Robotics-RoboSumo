# RoboSumo | Autonomous sumo robot

**Grand Valley State University · EGR 604 · Fall 2026**  
Maaz Bin Fazal and Tania Martinez Rodriguez

RoboSumo can attack in either direction. A target behind the robot triggers a reverse drive, saving the time a turn would take. Four infrared sensors watch the ring boundary and can interrupt a charge from either end.

<p align="center">
  <img src="03-Images/RoboSumo-01.jpg" width="46%" alt="RoboSumo's black enclosure, metal wedge and recessed ultrasonic sensor">
  <img src="03-Images/RoboSumo-02.jpg" width="46%" alt="Opposite view of the chassis, top switch and angled metal blade">
</p>

**[Demo 1](04-Demonstration-Videos/1.mp4) · [Demo 2](04-Demonstration-Videos/2.mp4) · [Final Arduino sketch](01-Source-Code/RoboSumo_Final_Autonomous/RoboSumo_Final_Autonomous.ino) · [Mechanical design](02-CAD-and-3D-Design/Robosumo%20CAD/)**

## How the robot decides where to move

The controller checks the front range sensor first, then the rear. A reading between 2 and 70 cm counts as a target. If neither sensor sees one, the robot turns left for 300 ms and scans again. The turn is timed, so its angle depends on traction and battery voltage.

| Sensor condition | Controller response |
| --- | --- |
| White boundary at the front | Stop briefly, then reverse away from the edge. |
| White boundary at the rear | Stop briefly, then drive forward. |
| White at both ends | Hold position until the sensors show a clear direction. |
| Target lost during an attack | Allow 1 second to regain a target last seen within 10 cm, or 350 ms for a more distant target. |

The boundary check takes priority over target tracking. After clearing the white line, the robot continues its escape for another 200 ms before recovery.

## Wiring for the final sketch

The robot uses an **Arduino Uno (ATmega328P)** with a Sensor Shield V5.0 and an L298N dual motor driver.

| Device | Arduino connections |
| --- | --- |
| L298N channel A | ENA D9 · IN1 D8 · IN2 D7 |
| L298N channel B | ENB D10 · IN3 D6 · IN4 D5 |
| Front HC-SR04 | TRIG D4 · ECHO D11 |
| Rear HC-SR04 | TRIG D3 · ECHO D2 |
| Front IR pair | Left A2 · Right A4 |
| Rear IR pair | Left A3 · Right A5 |
| Status LED | D13 |

## Run and calibrate

1. Clone the repository and open [RoboSumo_Final_Autonomous.ino](01-Source-Code/RoboSumo_Final_Autonomous/RoboSumo_Final_Autonomous.ino) in the Arduino IDE. Select **Arduino Uno** and the connected port.
2. Keep the drive wheels clear of the bench during the first upload. The autonomous sketch starts searching after **1.5 seconds** and uses a straight-drive PWM setting of **255**.
3. Check each IR sensor over both surfaces. The program expects **HIGH on black** and **LOW on white**. Confirm that the wheels move away from the triggered edge.
4. On the intended ring surface, tune `TURN_90_MS` for a quarter turn. Adjust `ESCAPE_EXTRA_MS` if the robot clears the boundary by too little or too much.

## Design files and supporting work

- [SolidWorks assembly](02-CAD-and-3D-Design/Robosumo%20CAD/Robosumo_V2_3Dprint_assembly.SLDASM) and [printable parts](02-CAD-and-3D-Design/Robosumo%20CAD/Prints/) — keep the CAD directories together so the assembly can find its parts.
- [Wheel tuning sketch](01-Source-Code/Wheel-Tuning/wheel_tuning/wheel_tuning.ino) and [Scilab motor calculations](01-Source-Code/Motor-Calculations/motor_calculations.sci) — supporting work for the drivetrain.
- [Original photo sheet](03-Images/RoboSumo-Pictures.pdf) and [project handout](06-Project-Handout/RoboSumo-Project-Handout.docx).

The final sketch is autonomous only. The two MP4 files use Git LFS. If a video link shows a file pointer, install [Git LFS](https://git-lfs.com/) and run `git lfs pull` in your local clone.
