# AirCue – Connections (PCB v1)

All parts run from the devkit's **3V3** rail (net `VCC`) and share **GND**. Signals use only pins that are safe on the N16R8 module (no octal-PSRAM, flash, USB, UART0 or strapping pins). Pin numbers of the devkit are those of the schematic symbol (U1).

### ESP32-S3 devkit (U1, N16R8)

| Devkit pin | Name | Connected to |
| --- | --- | --- |
| 1, 2 | 3V3 | `VCC` rail (OLED, IMU, microSD) |
| 22, 23, 24, 44 | GND | GND |
| 4 | GPIO4 | Button UP, pin 4 |
| 5 | GPIO5 | Button DOWN, pin 4 |
| 6 | GPIO6 | Button LEFT, pin 4 |
| 7 | GPIO7 | Button RIGHT, pin 4 |
| 8 | GPIO15 | IMU, pin 8 (INT) |
| 12 | GPIO8 | OLED pin 4 (SDA) and IMU pin 4 (SDA) |
| 15 | GPIO9 | OLED pin 3 (SCL) and IMU pin 3 (SCL) |
| 16 | GPIO10 | microSD pin 5 (CS) |
| 17 | GPIO11 | microSD pin 4 (MOSI) |
| 18 | GPIO12 | microSD pin 3 (CLK) |
| 19 | GPIO13 | microSD pin 2 (MISO) |
| 9, 10, 20 | GPIO16, GPIO17, GPIO14 | free (net labels only, not routed) |

### OLED display (U2, SSD1306 0.96", I2C address 0x3C)

| Display pin | Name | Connected to |
| --- | --- | --- |
| 1 | GND | GND |
| 2 | VCC | 3V3 |
| 3 | SCL | ESP32-S3 GPIO9 (net `SCL9`) |
| 4 | SDA | ESP32-S3 GPIO8 (net `SDA8`) |

### IMU (U8, GY-521 / MPU6050, I2C address 0x68)

| Module pin | Name | Connected to |
| --- | --- | --- |
| 1 | VCC | 3V3 |
| 2 | GND | GND |
| 3 | SCL | ESP32-S3 GPIO9 (net `SCL9`) |
| 4 | SDA | ESP32-S3 GPIO8 (net `SDA8`) |
| 5 | XDA | not connected |
| 6 | XCL | not connected |
| 7 | AD0 | GND (selects address 0x68) |
| 8 | INT | ESP32-S3 GPIO15 (net `INT15`) |

### microSD module (U9, 3.3 V, SPI)

| Module pin | Name | Connected to |
| --- | --- | --- |
| 1 | GND | GND |
| 2 | MISO | ESP32-S3 GPIO13 (net `MISO_SD`) |
| 3 | CLK | ESP32-S3 GPIO12 (net `CLK_SD`) |
| 4 | MOSI | ESP32-S3 GPIO11 (net `MOSI_SD`) |
| 5 | CS | ESP32-S3 GPIO10 (net `CS_SD`) |
| 6 | 3V3 | 3V3 |

Use a module without a level shifter powered at 3.3 V, as in the schematic. Some old cards (e.g. 2 GB) gave write errors during testing; a plain FAT32 card of a known brand is recommended.

### Button UP (tactile switch TS665CJ)

| Switch pin | Connected to |
| --- | --- |
| 1 | GND |
| 2, 3 | not wired |
| 4 | ESP32-S3 GPIO4 |

### Button DOWN (tactile switch TS665CJ)

| Switch pin | Connected to |
| --- | --- |
| 1 | GND |
| 2, 3 | not wired |
| 4 | ESP32-S3 GPIO5 |

### Button LEFT (tactile switch TS665CJ)

| Switch pin | Connected to |
| --- | --- |
| 1 | GND |
| 2, 3 | not wired |
| 4 | ESP32-S3 GPIO6 |

### Button RIGHT (tactile switch TS665CJ)

| Switch pin | Connected to |
| --- | --- |
| 1 | GND |
| 2, 3 | not wired |
| 4 | ESP32-S3 GPIO7 |

The button inputs use the ESP32's internal pull-ups (`INPUT_PULLUP`), so no external resistors are needed and a pressed button reads LOW. In the firmware the buttons are called UP, DOWN, LEFT and RIGHT, as in the schematic.

### Devkit sockets

The ESP32-S3 devkit plugs into four 11-pin female headers (U6 + U7 for the left row, U4 + U5 for the right row). Each socket pin is wired one-to-one to the matching devkit pin; the signals listed above are the only ones used on the board.
