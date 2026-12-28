# TangCore firmware for BL616  

This is TangCore firmware for the on-board BL616 of Tang Console.

See [this document](https://github.com/nand2mario/tangcore/blob/main/doc/dev.md) for how the firmware works with cores.

## Build instructions

I'm building on Windows. Linux should also work. 

First download Bouffalo toolchain,

```bash
git clone https://github.com/bouffalolab/toolchain_gcc_t-head_windows.git

# for Linux, clone: https://github.com/bouffalolab/toolchain_gcc_t-head_linux.git
```

Add `toolchain_gcc_t-head_linux/bin` to your path.

Then download a patched version of Bouffalo SDK.

```bash
git clone --recurse-submodules https://github.com/nand2mario/bouffalo_sdk.git

# point BL_SDK_BASE to its location
set BL_SDK_BASE=<sdk_dir>
```

Then it should build OK.

```
make
make flash COMX=com5
```

The 2nd line flashes the firmware to BL616 (The required `bl616_fpga_partner_60kConsole.bin` file is [here](https://dl.sipeed.com/shareURL/TANG/Console/09_MCU_FW)). Before executing that, press and hold the "BOOT" button on the Tang Console board (bottom left corner, close to one of the USB-C port), then plug in the USB cable. This enters the BL616 into the programming mode.

For the USB drive, You need an OTG dongle to turn the connector from a "device" one to a "host" one, and provide power at the same time.

Acknowledgements
* JTAG FPGA programming logic based on [openFPGALoader](https://github.com/trabucayre/openFPGALoader)
* Gamepad support based on Till Harbaum's [FPGA-Companion](https://github.com/harbaum/FPGA-Companion)

## But what if I just want to flash the BL616 with new firmware? Do I need all this toolchain stuff?
Well, no. But you do need the Bouffalo SDK just to get their "Bouffalo Lab Flash Cube" program.
1. Download the Bouffalo SDK. You don't necessarily need the nand2mario patched version, you could alternatively get it from https://github.com/bouffalolab/bouffalo_sdk.git
2. Also make sure to download the most recent release of this firmware-bl616 project (https://github.com/GyrocopterLLC/firmware-bl616/releases/) and place the two files (tangcore-bl616.bin and bl616_fpga_partner_Console.bin) in the top directory of firmware-bl616. It should be the same folder where you can find the file "flash.ini".
3. In the downloaded SDK project, navigate to "tools/bflb_tools/bouffalo_flash_cube" and open the BLFlashCube.exe program.
4. When it opens, you'll see the "Flash Download" tab. On the line that says "config file" press the Browse button and navigate back to firmware-bl616's folder and open the flash.ini file. It should then populate the next two lines with the correct .bin files and offsets (@ 0x0, @ 0x40000). 
5. On your Tang Console hardware, press and hold the little button labeled "BOOT" that's right next to the "DEBUG|OTG" USB Type-C connector. While you're holding it down, plug in a USB-C cable to your computer to that same USB-C port ("DEBUG|OTG").
6. Back in Flash Cube, you'll then select the correct COM port on the far right. Press the "Refresh" button to make sure it scans all newly present COM ports. Then press the dropdown labeled "Port/SN" and select the COM port number for your Tang Console's BL616. It should be the COMx that wasn't there before you pressed Refresh. If you don't know which one is right, just try them all. It won't do anything if you select the wrong one.
7. Then press the "Download" button. It will eventually finish flashing and should say "SUCCESS". You can safely pull out the power now.
