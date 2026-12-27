clc; clear;

// Torque
e = 0.70;            // Efficiency (70%)
a = 3;               // Acceleration (m/s^2)
g = 9.81;            // Gravity (m/s^2)
theta = 0;           // Incline angle (radians)
m = 2;               // Mass (kg)
d = 50/1000;         // Diameter
r = d / 2;           // Wheel radius in meters (25 mm = 0.025 m)
N = 2;               // Number of motors

F_total = m * (a + g * sin(theta)); // Total force required (N)
T_total = F_total * r;              // Total torque required (N*m)
T_motor = T_total / (N * e);        // Torque per motor required

mprintf("Required acceleration torque per motor: %.4f N*m\n", T_motor);
mprintf("Required acceleration torque per motor: %.4f kg*cm\n", T_motor * 10.197);

// Gear ratio
target_speed = 0.65 // m/s
c = d * %pi
RPS = target_speed / c // revolutions per second
target_RPM = RPS * 60

raw_motor_RPM = 250

gear_ratio = raw_motor_RPM / target_RPM
mprintf("Required gear ratio: %.4f \n", gear_ratio);
