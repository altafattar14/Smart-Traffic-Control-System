# Smart Traffic Control System

Adaptive density-based traffic signal control using an Arduino Mega 2560.

## Included files
- `Smart_Traffic_Control_System_Corrected.ino` — Arduino sketch
- `Smart_Traffic_Control_System_Corrected_Code_Explanation.pdf` — code explanation

## Hardware
- Arduino Mega 2560
- 8 IR sensors (near and far sensors for each of 4 roads)
- 12 traffic LEDs
- 4 TM1637 displays
- Active buzzer

## Pin mapping
- Near IR: 22, 24, 26, 28
- Far IR: 23, 25, 27, 29
- Red LEDs: 30, 33, 36, 39
- Yellow LEDs: 31, 34, 37, 40
- Green LEDs: 32, 35, 38, 41
- TM1637 displays in the sketch: (44,45), (42,43), (46,47), (48,49)
- Buzzer: 50

## Setup
Install the `TM1637Display` library in Arduino IDE. Open the `.ino` file, select **Arduino Mega or Mega 2560**, choose the correct port, and upload.

The sketch assumes active-LOW IR modules (LOW means detection). Verify the pin mapping against your actual wiring before powering the circuit. Test on a low-voltage model, not live road infrastructure.
