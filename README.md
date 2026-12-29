# Li-ion Battery Charger / Discharger (ATmega328P)

A single-cell Li-ion (18650) charger and discharger built around an ATmega328P. It charges with a CC/CV profile, measures capacity by discharging, protects the cell with an NTC temperature sensor, and shows everything on a 16x2 I2C LCD. The board is a **single-layer PCB** designed in Altium and simulated in Proteus.

Microcontrollers course project, Faculty of Engineering, Alexandria University.

![Finished board](images/board_final.JPG)

## Features

- CC/CV charging up to 4.2 V, with pre-charge below 3.0 V
- Adjustable current from 100 to 1000 mA in 50 mA steps (saved in EEPROM)
- Discharge mode with mAh counter (cut-off at 3.0 V)
- Current measurement (ACS712), voltage measurement (divider), temperature (NTC)
- Safety: over-voltage, over-current, over-temperature, no-battery detection, reverse-polarity diode, 4 hour charge timeout, watchdog
- 16x2 I2C LCD, 3 status LEDs, buzzer, 3 buttons
- Everything on one non-blocking main loop (no delays in the control path)

## Hardware overview

| Block | Parts |
|---|---|
| Microcontroller | ATmega328P, 16 MHz crystal |
| Input and protection | 12 V DC jack, polyfuse F1, diode D1 |
| 5 V supply | LM7805 |
| Buck converter | P-MOSFET IRF9540N (Q1), BC337 driver (Q2), inductor L1, Schottky D2 (1N5822), output caps |
| Discharge | IRLZ44N (Q3) with power resistor R5 |
| Current sensor | ACS712-05B module (185 mV/A) |
| Voltage sensor | 22k / 10k divider |
| Temperature | NTC with 10k resistor |
| User interface | 16x2 LCD with PCF8574 backpack, 3 LEDs, buzzer, 3 buttons |
| Programming | 6-pin ISP header |

Input is 12 V DC. The buck runs at 20 kHz from Timer1.

## Pin map

| Function | Pin |
|---|---|
| Buzzer (through BC337) | PB0 |
| Buck PWM (OC1A) | PB1 |
| Discharge PWM (OC1B) | PB2 |
| NTC (ADC0) | PC0 |
| Current sense (ADC1) | PC1 |
| Voltage sense (ADC2) | PC2 |
| LCD SDA / SCL | PC4 / PC5 |
| Buttons BTN1, BTN2, BTN3 | PD2, PD3, PD4 |
| LEDs red, green, blue | PD5, PD6, PD7 |
| ISP | PB3 (MOSI), PB4 (MISO), PB5 (SCK), PC6 (RESET) |
| Crystal | PB6, PB7 |

## How to use

| Action | Result |
|---|---|
| BTN1 (when idle) | Start charging |
| BTN2 (when idle) | Start discharging |
| BTN3 | Stop everything, clear a fault |
| Hold BTN3 for 1 s | Set mode: BTN1 = +50 mA, BTN2 = -50 mA, BTN3 or 10 s idle = save and exit |
| Hold BTN1 or BTN2 for 0.6 s while running | Change the current live |
| Short BTN1 while charging | Stop charging |
| Short BTN2 while discharging | Stop discharging |

**LCD:** line 1 shows state, battery voltage and temperature. Line 2 shows measured current, set current and mAh.

**LEDs:** green blinking = charging (CC or pre-charge), green solid = CV or full, blue = discharging, blue blinking = discharge done, red = fault.

**Buzzer:** 1 beep on start, 3 beeps when charge or discharge ends, continuous alarm on a fault (press BTN3 to silence).

## Charging profile

1. **Pre-charge:** battery below 3.0 V, current limited to 100 mA.
2. **CC:** constant current at your setpoint until 4.2 V.
3. **CV:** voltage held at 4.2 V while the current falls.
4. **Full:** the current stays below max(50 mA, setpoint / 5) for 5 s.

Faults shown on the LCD: `I SENSOR ERR`, `NTC FAULT`, `NO BATTERY`, `OVER VOLTAGE`, `TEMP RANGE` (charging only between 0 and 45 C), `OC ...mA`, `CHECK I SIGN`, `CHG TIMEOUT`, `OVER TEMP`, `OVER CURRENT`.

## Repository structure

```
li-ion-charger/
├── README.md
├── LICENSE
├── .gitignore
├── firmware/
│   ├── main.c
│   └── hex/
│       ├── charger_pcb.hex
│       └── charger_proteus.hex
├── hardware/
│   ├── altium/          Altium project (schematic, PCB, libraries)
│   ├── outputs/         PDF printouts (routing, sticker)
│   ├── gerber/          Gerber files for fabrication
│   └── schematic.pdf
├── simulation/
│   └── proteus/         Proteus project
└── images/
```

## Build the firmware

`main.c` has one switch at the top:

| `BUILD_SIM` | Target |
|---|---|
| `0` | Real PCB (default) |
| `1` | Proteus simulation |

```
avr-gcc -mmcu=atmega328p -Os -DF_CPU=16000000UL firmware/main.c -o main.elf -lm
avr-objcopy -O ihex -R .eeprom main.elf main.hex
```

Or open it in MPLAB X (a ready hex for each target is in `firmware/hex/`).

## Flash

With a USBasp:

```
avrdude -c usbasp -p m328p -U flash:w:firmware/hex/charger_pcb.hex:i
```

A new ATmega328P runs from its internal clock. Before the 16 MHz crystal works you must set the fuses once. Check the values in a fuse calculator before writing them, because wrong fuses can lock the chip until a clock is supplied.

## Simulation

Open the project in `simulation/proteus/` with Proteus 8. Load `charger_proteus.hex` (built with `BUILD_SIM = 1`) into the ATmega328P.

## Notes for builders

- Set `NTC_R25` and `NTC_BETA` in `main.c` to match your NTC. A wrong value shifts the temperature reading.
- If the LCD shows a negative current while charging, change `CURRENT_SIGN` to `(+1)`.
- The maximum discharge current is limited by the battery voltage divided by the discharge resistor R5.
- The LCD address (0x27 or 0x3F) is detected automatically.

## Safety

This circuit charges lithium-ion cells. Use a protected 18650, never leave it charging unattended, and check the board with a multimeter before connecting a battery. You build and use it at your own risk.


## Author

Mazen Basheer, GitHub: [Mazen-Basheer](https://github.com/Mazen-Basheer)
