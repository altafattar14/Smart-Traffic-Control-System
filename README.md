# Smart Traffic Control System

An adaptive density-based traffic management system built using Arduino Mega 2560.

## Developer
**Altaf Attar | Swagrobo**

## Hardware Components
- Arduino Mega 2560
- 8 IR sensors (2 per road)
- 12 traffic LEDs
- 4 TM1637 displays
- Active buzzer

## Pin Configuration

| Component | Pins |
|---|---|
| Near IR sensors | 22, 24, 26, 28 |
| Far IR sensors | 23, 25, 27, 29 |
| Red LEDs | 30, 33, 36, 39 |
| Yellow LEDs | 31, 34, 37, 40 |
| Green LEDs | 32, 35, 38, 41 |
| TM1637 displays | 44-45, 42-43, 46-47, 48-49 |
| Buzzer | 50 |

## Main Features
- Adaptive density-based signal control
- Vehicle occupancy monitoring
- Queue duration calculation
- Vehicle arrival counting
- Automatic green-time allocation
- Fair road selection
- Early green termination
- Red-light detection buzzer

## Density Calculation
- Occupancy: 40%
- Queue duration: 30%
- Vehicle arrivals: 30%

## Signal Timing
- Green: 5–30 seconds
- Yellow: 3 seconds
- All-red safety interval: 500 milliseconds

## Buzzer
The buzzer activates only when the near IR sensor detects a vehicle while its road signal is RED.

## Software
Arduino IDE with TM1637Display library.
