"""Blue Robotics T500 nominal 24 V bollard data in newtons and watts."""
from bisect import bisect_left

# Measured rows at 40 us PWM intervals, plus zero command.
# https://cad.bluerobotics.com/T500-Public-Performance-Data-12-24V-August-2022.xlsx
BOLLARD = (
    (-101.106561, 983.10),
    (-91.005712, 794.20),
    (-79.237732, 612.30),
    (-66.391020, 452.80),
    (-54.524974, 329.00),
    (-42.168595, 230.20),
    (-31.283213, 151.30),
    (-21.868829, 89.50),
    (-12.552512, 43.40),
    (-4.609125, 13.30),
    (0.000000, 0.00),
    (6.962721, 13.80),
    (18.828768, 44.40),
    (32.361945, 95.80),
    (46.189321, 163.90),
    (63.056759, 244.20),
    (81.885527, 345.00),
    (101.498827, 475.80),
    (122.092792, 634.30),
    (142.098358, 814.90),
    (161.221326, 1004.10),
)
FORCE = tuple(thrust for thrust, _ in BOLLARD)


def bollard_power(force):
    upper = bisect_left(FORCE, force)
    if upper == 0 or upper == len(FORCE):
        return BOLLARD[0 if upper == 0 else -1][1]
    lower_force, lower_power = BOLLARD[upper - 1]
    upper_force, upper_power = BOLLARD[upper]
    fraction = (force - lower_force) / (upper_force - lower_force)
    return lower_power + (upper_power - lower_power) * fraction
