# Wireless remote and arm firmware

The real arm can be driven by a 2.4 GHz handheld remote (a 江协科技 kit: STM32F103C8T6, nRF24L01+ with a PA/LNA, two joysticks, 12 buttons, OLED). The remote's radio is nRF24, not Bluetooth, so it can't talk to the BlueBee on the arm's UART header. The arm gets its own nRF24L01 module, and the BlueBee stays for status messages. There are two firmwares:

- `firmware/arm/`: the arm's firmware from [my-first-robotic-arm](https://github.com/ThisNotDavid/my-first-robotic-arm), with the onboard joysticks replaced by the radio
- `firmware/rc/`: new firmware for the remote. It reads the sticks and buttons, sends a packet every 100 ms, and shows the link and stick values on the OLED.

Both use the same `radio.c`, with a radio address of their own, so another remote of this kit can't drive the arm. If you reuse this repo, change the 5 address bytes at the top of `radio.c` in both folders.

## Wiring the arm

An nRF24L01 module (the plain PCB-antenna one is enough) goes on the arm board's potentiometer header, which carries PA0–PA5, 3.3 V and GND:

| nRF24L01 | VCC | GND | CE | CSN | SCK | MOSI | MISO | IRQ |
|---|---|---|---|---|---|---|---|---|
| Blue Pill | 3.3 V | GND | PA0 | PA1 | PA2 | PA3 | PA4 | not connected |

Measure the header's 3.3 V pin before plugging the module in, because 5 V destroys it. Solder a 10–100 µF capacitor and a 100 nF capacitor across VCC and GND right at the module's pins. The servos share the board's supply, and an nRF24 drops packets or resets on a noisy supply. The remote needs no wiring.

## Setting up a project in STM32CubeIDE 2.1.1

CubeIDE 2.x no longer configures pins or generates code itself. That's done once in the standalone STM32CubeMX, and CubeIDE then builds and flashes. Do this once for each board: `roboticArm.ioc` from `firmware/arm/` and `remote.ioc` from `firmware/rc/`.

1. Make a folder for the project in your CubeIDE workspace, named like the `.ioc` (`roboticArm` or `remote`), and copy the `.ioc` into it. Generating inside this repo would fill it with ST's driver files.
2. Open that `.ioc` in STM32CubeMX. If it offers to download the STM32F1 firmware package (V1.8.7), accept. The pins, clocks and peripherals are already set. In **Project Manager**, check that the toolchain is **STM32CubeIDE**, then click **Generate Code**.
3. Copy the `.c` files from the repo folder into the project's `Core/Src` and the `.h` files into `Core/Inc`, replacing `main.c` and `main.h`.
4. Click **Generate Code** in CubeMX once more. CubeMX keeps everything between `USER CODE BEGIN` and `USER CODE END`, so this only brings the generated parts in line with your copy of CubeMX.
5. In CubeIDE: **File → Import → General → Existing Projects into Workspace**, select the project folder, then **Finish**.
6. Build with the hammer icon. Both should build with no errors. At the default Debug settings, the arm uses about 30 KB of the 64 KB flash and the remote about 14 KB.
7. Connect the ST-Link, then **Run → Run As → STM32 C/C++ Application**. Accept the default debug configuration (ST-LINK GDB server, SWD).

Connect the ST-Link to the remote's 4-pin SWD header (H1) as in the kit's `00-接线图/遥控器接线图.jpg`: GND, SWCLK, SWDIO, 3V3. If the remote is switched on from its battery, leave the ST-Link's 3.3 V wire off. Flashing replaces the remote's original firmware, and the kit's Keil projects are the way back.

If a menu in CubeIDE or CubeMX doesn't match these steps, note what you see instead and adjust. Only the generated parts depend on the tool version, and our files don't.

## Checks

`tests/firmware_test.sh` runs on the host in under a second. It checks the radio driver against a simulated nRF24 on the five pins (receive, send with and without an ack, brown-out recovery, matching settings on both ends), the arm's stick, home and link-loss logic, its serial command parser, the remote's stick scaling, buttons, packet and text, and the OLED font pixel by pixel. On the bench:
1. **Remote first:** switch it on. The OLED shows `SIG 0` (no arm yet), and the stick values follow the sticks, near 0 at rest.
2. **Supply:** with the arm's servos moving, scope VCC at the module's pins with a short ground spring. Expect less than about 100 mV peak to peak.
3. **SPI:** on a logic analyser (arm PA1–PA4), a read of register `RF_CH` shows MOSI 0x05 then 0xFF, and MISO the status byte then 0x02.
4. **Link:** with the arm on, the remote shows `SIG 10`. Switch the arm off and it falls to `SIG 0` within a second. CubeIDE's Live Expressions show each packet the arm receives in `radio_pkt`.
5. **Directions:** each stick moves one axis. If an axis runs backwards, swap its sign in `remote_task()` (`firmware/arm/joystick.c`).
6. **Link loss:** hold a stick and switch the remote off. The arm stops within about 300 ms.
7. **Everything else:** the calibration sweep (PB12 button) and the BlueBee's start-up messages still work.

The remote's controls are in the [README](../README.md#remote-drives-the-arm).
