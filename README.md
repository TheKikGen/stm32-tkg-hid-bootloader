Check last release with binaries distribution for Windows and Linux platforms here :   
https://github.com/TheKikGen/stm32-tkg-hid-bootloader/releases

[![Donate](https://img.shields.io/badge/Donate-PayPal-green.svg)](https://www.paypal.com/cgi-bin/webscr?cmd=_donations&business=thekikgen@gmail.com&lc=FR&item_name=Donation+to+TheKikGen+projects&no_note=0&cn=&currency_code=EUR&bn=PP-DonationsBF:btn_donateCC_LG.gif:NonHosted)

# STM32F1 & STM32F4 TKG-HID-BOOTLOADER

This is a lightweight HID (Human Interface Device) driverless bootloader for the **STM32F10x** (Cortex-M3, e.g. Bluepill) and **STM32F4xx** (Cortex-M4, e.g. Blackpill F401/F411, Discovery F407) families.

It was inspired by [the original project](https://github.com/bootsector/stm32-hid-bootloader) from bootsector and Vassilis Serasidis' derivated version, with deep optimizations, hardening and full F4 porting.

- **No bulky HAL libraries**: Written in bare-metal register-level C with CMSIS SDK for minimal size and maximum reliability.
- **STM32F1**: Footprint under 4 KB (fits in 4 KB allocated / 2 high-density pages). User application starts at `0x08001000`.
- **STM32F4**: Footprint under 3.5 KB (fits in Sector 0 16 KB). User application starts at Sector 1 (`0x08004000`). Native internal USB OTG FS D+ pull-up software disconnect (`DCTL.SDIS`).
- **Reliable USB enumeration**: Active hardware/software disconnect pulse (SE0) on startup to guarantee re-enumeration across all hubs and operating systems; full support for HID class requests (`SET_IDLE`, `SET_PROTOCOL`, etc.).  

It was not possible (reasonable) to keep the size under the 2K ( 1 HD flash page) because before jumping to the user application, the bootloader must ensure that the current state of the MCU is correctly initialized. Depending on your own hardware, and GPIO settings, that size can vary, and we can't change everytime the "rom start" address in the linking process. So 4K is a good compromize between size and code quality, and will let room for new enhancements.

The TKG-FLASH has many new features, like info, dump, simulation mode, progression bar,compatibilty with the STM32DUINO platform, and can be easily integrated in the Arduino IDE

Since version 3.10, a xor checksum control is done at the end of the flashing process. Current bootloader and TKG-Flash version is 3.5 (bcdDevice `0x0350`).

## USB identifiers

- **VID**: `0x1209` (pid.codes open-source USB VID)
- **PID**: `0xBEBA`
- **Class**: generic HID (Report ID 0, 64 bytes OUT, 8 bytes IN)

## Protocol compatibility

The HID flashing protocol is versioned separately from the bootloader/tool release:

| Bootloader version | Protocol | Notes |
| :--- | :--- | :--- |
| `0x0240` – `0x030x` (2.4+) | legacy | `CMD_INFO` returns a full 32-bit base address; no START ACK / END checksum |
| `0x0310` (3.1) | **3.10** | `CMD_INFO` returns the base offset in byte 2 (1 KB units), START is ACKed, checksum in END reply |
| `0x0320` (3.2) | **3.20** | STM32F4 line added; on-wire protocol unchanged from 3.10 |
| `0x0350` (3.5) | **3.20** | current bootloader and tools |

**Protocol 3.10 and 3.20 are wire-compatible**: TKG-Flash / the Web updater 3.5 can flash any bootloader with protocol >= 3.10 (bootloader 3.1, 3.2 or 3.5 on F1/F4), and a 3.2 tool can flash a 3.1 bootloader. Older bootloaders (>= 2.4) are still accepted by TKG-Flash in legacy mode (base address read as 32-bit, no checksum verification). The Web updater requires protocol >= 3.10.

Note: the version reported by the bootloader (bcdDevice in the HID device descriptor) is the bootloader version, not the protocol number — e.g. bootloader 3.1 reports `0x0310` and bootloader 3.2 reports `0x0320`, both speaking protocol 3.20/3.10 interchangeably. The tools only require the protocol level (>= `0x0310` for the modern INFO layout), so they always work with a more recent bootloader (e.g. 3.5 `0x0350`) and with 3.1/3.2 devices.

# Entering the bootloader

* "Double push" on the reset button (reset during the 2-second arming blink phase at startup; two pushes not necessarily close enter bootloader mode at the next reset)
* BOOT1 set to HIGH (permanent jumper override)
* Writing the value **0x424C** in the backup register (`BKP->DR10` on F1, `RTC->BKP0R` on F4) before software reset
* An active START command from `tkg-flash` CLI or the Web Firmware Updater


<img alt="TKG Bootloader logic" style="border-width:0" src="https://github.com/TheKikGen/stm32-tkg-hid-bootloader/blob/master/doc/TKG-HID-BOOTLOADER%20LOGIC.png?raw=true" /></a>


# TKG-FLASH 3.5
``````
+-----------------------------------------------------------------------+
|             TKG-Flash v3.5 STM32 HID Bootloader Flash Tool            |
|                     High density device support.                      |
|       (c) 2020 - The KikGen Labs     https://github.com/TheKikGen     |
+-----------------------------------------------------------------------+
Build : 3.5...

  Usage: tkg-flash <firmware file name> [<options>]
         tkg-flash -info

  Options are :
  -info         : get only some information from the MCU without flashing.

  Flashing options :
  -d=16 -d=32   : hexa dump sectors by 16 or 32 bytes line length.
  -ide          : ide embedded, no progression bar, basic info.
  -o=<n>        : offset the default flash start page of 1-255 page(s)
  -sim          : flashing simulation.
  -w=<time s>   : HID device waiting time (10s default).

  Examples :
  tkg-flash myfirmware.bin -w=30
  tkg-flash myfirmware.bin -d=16 -sim

``````

The TKG-FLASH tool has the following features :
* Direct driverless USB HID communication (VID: 0x1209, PID: 0xBEBA)
* "embedded" mode (`-ide`), less verbose, when tkg-flash is integrated in IDEs
* Configurable HID device wait timeout (`-w=<seconds>`, default 10s)
* Flashing simulation (`-sim`) verifying transmission and checksum without writing Flash
* Hexadecimal dump verification (`-d=16`, `-d=32`)
* Page/block offset parameter (`-o=<n>`) to customize application base address

Examples :

To flash myfirmware.bin with a 30-second detection timeout :
           
    tkg-flash myfirmware.bin -w=30

To flash under Linux with an offset of 2 pages :

    tkg-flash myfirmware.bin -o=2

To get informations from a device in bootloader mode :

``````
# tkf-flash -info

+-----------------------------------------------------------------------+
|             TKG-Flash v3.5 STM32 HID Bootloader Flash Tool            |
|                     High density device support.                      |
|       (c) 2020 - The KikGen Labs     https://github.com/TheKikGen     |
+-----------------------------------------------------------------------+

> Searching for [1209:BEBA] HID device...|
> [1209:BEBA] HID device found !
  INFO - Informations reported by the bootloader :
      Firmware version       : 0350
      MCU Flash memory size  : 128 K (medium density device)
      Page size              : 1024 bytes
      Base offset            : 4 K (4 pages)
      Flash base address     : 0x08001000
  Bootloader mode still active.
> TKG-Flash end.

``````
# Web firmware updater

<img width="920" height="511" alt="image" src="https://github.com/user-attachments/assets/e8034086-d6f7-4c01-b520-119b45cc09f0" />

This web local/online utility is an easy way to update your firmware if you are using the stm32-tkg-hid-bootloader.  It is very similar to the TKG-Flash utility.
You must use an Hid compatible browser. Your device must be in "bootloader" state.  You can then select or drop a file to flash your firmware.

You can test it directly online here : https://thekikgen.github.io/tkg-hid-webcli.html


# How to upgrade from your current bootloader (STM32F1)

A dedicated **bootloader updater application** is provided in `F1-updater/`. It is a
bare-metal C application linked at `0x08001000` (just above the existing 4 KB
bootloader) that embeds the new bootloader image. When launched by the current
bootloader it rewrites the bootloader area (`0x08000000..0x08000FFF`), verifies
the CRC, then arms the magic word and reboots into bootloader mode.

Prebuilt updater binaries for every F1 target are in `F1-updater/updater_binaries/`:
`tkg_btl_updater_generic_pc13.bin`, `tkg_btl_updater_maple_mini.bin`, etc.

Procedure (no ST-Link needed, uses the bootloader already present):

1. Enter the bootloader on the board (double reset, or `tkg-flash` / Web updater).
2. Flash the updater matching your board with the normal tool:
   ```
   tkg-flash F1-updater/updater_binaries/tkg_btl_updater_generic_pc13.bin
   ```
3. The updater starts (3 fast blinks), writes the new bootloader to `0x08000000`,
   verifies it by CRC32 and checks that the bootloader version read back
   (bcdDevice in the USB device descriptor, expected `0x0350` for 3.5) matches.
   On success it does a **slow blink** (3 × 300 ms) then reboots into bootloader
   mode. If any check fails it blinks fast forever and does not reboot.
4. The board is now in bootloader mode with the new bootloader. Flash your user
   firmware as usual.

### Building the updater

```
cd F1-updater
make BTL_TARGET=generic_pc13        # embeds ../F1/bootloader_only_binaries/tkg_hid_generic_pc13.bin
# or build all targets at once:
tools/genupdater.sh
```

The updater is linked with `FLASH ORIGIN = 0x08001000`
(`STM32F103C8T6_updater.ld`) and reserves 16 KB after the bootloader; make sure your
user application linker script does not overlap that area.

Alternatively, with an ST-Link / SWD, the bootloader can be written directly:
```
st-flash --reset write F1/bootloader_only_binaries/tkg_hid_generic_pc13.bin 0x08000000
```

# Arduino IDE integration

Quit Arduino IDE if active.

First, to add a new upload method in the STM32F1 boards, you need to modify the "boards.txt" usally located in your Arduino installation directory at "Arduino\hardware\Arduino_STM32\STM32F1". Make a backup copy before editing the file : 

Search the section "## Generic STM32F103C ##" in the board.txt file, then the sub section "#-- UPLOAD METHODS --", and add the following lines at the last part of the upload section, to create a new "TKG-HID" upload method that will be shown in the IDE menu :
``````
genericSTM32F103C.menu.upload_method.TKG-HIDUploadMethod=TKG HID bootloader 3.5
genericSTM32F103C.menu.upload_method.TKG-HIDUploadMethod.upload.tool=tkg_hid_upload
genericSTM32F103C.menu.upload_method.TKG-HIDUploadMethod.build.upload_flags=-DSERIAL_USB -DGENERIC_BOOTLOADER
genericSTM32F103C.menu.upload_method.TKG-HIDUploadMethod.build.vect=VECT_TAB_ADDR=0x8001000
genericSTM32F103C.menu.upload_method.TKG-HIDUploadMethod.build.ldscript=ld/tkg_hid_bootloader.ld
``````
Save and close boards.txt file.

Create now a new linker script file for your board, as mentioned in the above upload method, named "tkg_hid_bootloader.ld" in the directory STM32F1/variants/generic_stm32f103c/ld/ , and copy paste the following content :
``````
/*
 * TKG-HID FLASH BUILD LINKER SCRIPT - V3.5
 * STM32F103C8 / STM32F103CB
 */
MEMORY
{
  /* Real RAM size of the board */
  ram (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
  /* Flash RAM size of the board minus 4K */
  rom (rx)  : ORIGIN = 0x08001000, LENGTH = 124K
}

/* Provide memory region aliases for common.inc */
REGION_ALIAS("REGION_TEXT", rom);
REGION_ALIAS("REGION_DATA", ram);
REGION_ALIAS("REGION_BSS", ram);
REGION_ALIAS("REGION_RODATA", rom);

/* Let common.inc handle the real work. */
INCLUDE common.inc
``````

The ram and rom origin and lengths are adjusted to match the uC/board specifications.   
- Ram origin starts at 0x20000000. The length is the RAM size of your MCU (20K for the STM32103C8/CB).   
- Program origin in rom starts at 0x08000000 + TKG bootloader size (4K = 0x1000). The LENGTH is the flash memory size of the MCU minus 4k (bootloader size). 

You must then add a new upload method in Arduino/hardware/Arduino_STM32/STM32F1/platform.txt (make a backup copy before editing the file) in the "# Uploader tools
#" section :

``````
# TKG-HID upload 3.5
tools.tkg_hid_upload.cmd=tkg-flash
tools.tkg_hid_upload.cmd.windows=tkg-flash.exe
tools.tkg_hid_upload.cmd.macosx=tkg-flash
tools.tkg_hid_upload.path={runtime.hardware.path}/tools/win
tools.tkg_hid_upload.path.macosx={runtime.hardware.path}/tools/macosx
tools.tkg_hid_upload.path.linux={runtime.hardware.path}/tools/linux
tools.tkg_hid_upload.path.linux64={runtime.hardware.path}/tools/linux64
tools.tkg_hid_upload.upload.params.verbose=-d
tools.tkg_hid_upload.upload.params.quiet=n
tools.tkg_hid_upload.upload.pattern="{path}/{cmd}" "{build.path}/{build.project_name}.bin" -w=15 -ide
``````
and copy the tkg-flash tool in the Arduino\hardware\Arduino_STM32\tool\(your platform).   

Under Linux, and Mac-OSX, you probaly need to :
- chown +x the tkg-flash binary
- add a rules in /etc/udev/rules.d/ to allow the Arduino IDE to see the HID device, containing the follwing line :

      SUBSYSTEMS=="usb", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="beba", MODE:="0666"
      
- Unplug your device, and restart udev administration service with a "sudo udevadm control --reload-rules
" command line

You need to restart the Arduino IDE to see your changes.

# Rebooting into Bootloader from User Firmware

When the board powers on or resets, the bootloader inspects the backup register for the magic word **0x424C** (`MAGIC_WORD1`). If present, it directly enters bootloader mode.

### For STM32F1 (Bluepill, Maple Mini, etc.):
``````c
void RebootToBootloader_F1(void)
{
    /* Enable PWR and BKP peripheral clocks */
    RCC->APB1ENR |= (RCC_APB1ENR_BKPEN | RCC_APB1ENR_PWREN);
    /* Enable write access to backup domain */
    PWR->CR |= PWR_CR_DBP;

    /* Write magic word to DR10 */
    BKP->DR10 = 0x424C;

    /* Lock backup domain & disable clocks */
    PWR->CR &= ~PWR_CR_DBP;
    RCC->APB1ENR &= ~(RCC_APB1ENR_BKPEN | RCC_APB1ENR_PWREN);

    /* Software reset */
    NVIC_SystemReset();
}
``````

### For STM32F4 (Blackpill F401/F411, Discovery F407, etc.):
``````c
void RebootToBootloader_F4(void)
{
    /* Enable PWR peripheral clock */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    /* Enable write access to backup domain */
    PWR->CR |= PWR_CR_DBP;

    /* Write magic word to RTC Backup Register 0 */
    RTC->BKP0R = 0x424C;

    /* Lock backup domain & disable clock */
    PWR->CR &= ~PWR_CR_DBP;
    RCC->APB1ENR &= ~RCC_APB1ENR_PWREN;

    /* Software reset */
    NVIC_SystemReset();
}
``````

# User Application Linker Scripts and Memory Offsets

To run your user firmware with this bootloader, the application binary must be linked to start after the bootloader flash reservation:

| Family | Bootloader Allocated Size | User Flash Base Address (`USER_ADDR`) | Linker Script Origin |
| :--- | :--- | :--- | :--- |
| **STM32F1** (F103) | 4 KB (2 High-Density pages) | `0x08001000` | `rom (rx) : ORIGIN = 0x08001000, LENGTH = <FLASH_SIZE> - 4K` |
| **STM32F4** (F401/F411/F407) | 16 KB (Sector 0) | `0x08004000` | `rom (rx) : ORIGIN = 0x08004000, LENGTH = <FLASH_SIZE> - 16K` |

Also set the vector table address at startup in `main()`:
``````c
SCB->VTOR = 0x08001000;   /* F1 */
SCB->VTOR = 0x08004000;   /* F4 */
``````

### STM32F4 Application Linker Script Example (e.g. BlackPill STM32F401CC - 256K Flash / 64K RAM):
``````ld
MEMORY
{
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 64K
  FLASH (rx)  : ORIGIN = 0x08004000, LENGTH = 240K  /* 256K - 16K (Sector 0) */
}
``````

# Project structure

```text
stm32-tkg-hid-bootloader/
├── F1/                               # STM32F10x implementation (Cortex-M3)
│   ├── CMSIS/                        # CMSIS Core and ST STM32F10x device files
│   ├── Inc/                          # F1 headers (common.h, config.h, flash.h, hid.h, usb.h)
│   ├── Src/                          # F1 sources (main.c, flash.c, hid.c, usb.c)
│   ├── bootloader_only_binaries/     # 15 prebuilt F1 binaries (~3.1 KB each)
│   ├── Makefile                      # F1 modular Makefile
│   ├── STM32F103C8T6.ld              # F1 linker script (4 KB Flash at 0x08000000)
│   └── make_all.sh                   # Build all F1 targets
├── F4/                               # STM32F4xx implementation (Cortex-M4F)
│   ├── CMSIS/                        # CMSIS Core and ST STM32F4xx device files
│   ├── Inc/                          # F4 headers (common.h, config.h, flash.h, hid.h, usb.h)
│   ├── Src/                          # F4 sources (main.c, flash.c, hid.c, usb.c)
│   ├── bootloader_only_binaries/     # 4 prebuilt F4 binaries (~3.5 KB each)
│   ├── Makefile                      # F4 modular Makefile
│   ├── STM32F401.ld                  # F4 linker script (16 KB Flash Sector 0)
│   └── make_all.sh                   # Build all F4 targets
├── F1-updater/                       # F1 bootloader updater application (C)
│   ├── Inc/                          # updater.h, config.h (LED per target)
│   ├── Src/main.c                    # Writes the embedded bootloader at 0x08000000 + magic reset
│   ├── STM32F103C8T6_updater.ld      # Linker script at 0x08001000
│   ├── Makefile                      # BTL_TARGET=generic_pc13 (embeds the .bin)
│   └── updater_binaries/             # 15 binaries tkg_btl_updater_<target>.bin
├── cli/                              # Command line flashing tool
│   ├── hidapi/                       # Cross-platform hidapi library
│   ├── binaries_dist/                # Built executables (Linux & Windows)
│   ├── tkg-flash.c                   # CLI source (100% HID, no serial)
│   ├── Makefile                      # Linux / macOS / Windows Makefile
│   ├── Makefile.linux                # Linux Makefile (libusb or libudev)
│   └── Makefile.win                  # MinGW Windows cross-compilation Makefile
├── web/                              # Web Firmware Updater
│   └── tkg-hid-webcli.html           # Standalone WebHID HTML/JS interface
├── tools/                            # Build scripts
│   ├── genupdater.sh                 # Build all F1 updaters
│   └── build_all.sh                  # F1 + F4 + F1 updaters
├── doc/                              # Bootloader logic diagram
└── README.md                         # This documentation
```

# Technical architecture

## USB bus and soft-disconnect

* **Problem solved**: the USB host did not always detect the MCU reset when the 1.5 kΩ pull-up stayed powered (e.g. BluePill).
* **STM32F1 solution**:
  * In `USB_Shutdown()`, PA12 (D+) is actively driven to 0 V in push-pull 50 MHz output for 25 ms, generating a physical line reset (SE0).
  * In `USB_Init()`, PA11 and PA12 are configured as *Input Floating* (`GPIO_CRH_CNF_0`), as per the ST RM0008 transceiver specification.
  * HID class requests (`SET_IDLE` 0x0A, `SET_PROTOCOL` 0x0B) and `CLEAR_FEATURE` are acknowledged with a ZLP to satisfy Windows/macOS host drivers.
  * The `ISTR_RESET` wait is protected by a safety timeout.
* **STM32F4 solution**:
  * The `USB_OTG_FS` controller (Synopsys DWC2) has an internal 1.5 kΩ pull-up software-controlled through `DCTL.SDIS`.
  * Native software disconnect: `USB_OTG_FS_DEV->DCTL |= USB_OTG_DCTL_SDIS`.
  * Reconnect: `USB_OTG_FS_DEV->DCTL &= ~USB_OTG_DCTL_SDIS`.
  * PA11 and PA12 configured as alternate function AF10 (`OTG_FS`).
  * Transceiver powered up and hardware VBUS detection disabled (`GCCFG.NOVBUSSENS`) to work on boards without VBUS wiring.

## Flash memory

| Parameter | STM32F1 | STM32F4 |
| :--- | :--- | :--- |
| **Flash organisation** | Uniform pages (1 KB or 2 KB) | Asymmetric sectors (S0-S3: 16 KB, S4: 64 KB, S5+: 128 KB) |
| **Bootloader area** | 4 KB (`0x08000000` - `0x08000FFF`) | 16 KB (`0x08000000` - `0x08003FFF` = Sector 0) |
| **Application area (`USER_ADDR`)** | `0x08001000` | `0x08004000` (Sector 1) |
| **Write mode** | 16-bit half-word (`FLASH_CR_PG`) | 32-bit word (`FLASH_CR_PG` + `FLASH_CR_PSIZE_1`) |
| **Erase** | By page (`FLASH_CR_PER`) | By sector (`FLASH_CR_SER` + sector number) |

## HID communication protocol

1. **Host -> Bootloader**: 64-byte reports sent by the host with `SET_REPORT` on **EP0 OUT**.
2. **Bootloader -> Host**: 8-byte replies/acks sent by the bootloader on **EP1 IN**.
3. **Commands**:
   * Header signature: `'B', 'T', 'L', 'D', 'C', 'M', 'D', 2`
   * `CMD_START` (0): starts the flashing session, resets counters and XOR checksum.
   * `CMD_END` (1): ends flashing, returns the computed checksum, triggers the reboot.
   * `CMD_ACK` (2): ack sent by the bootloader after each 1024-byte block.
   * `CMD_INFO` (3): returns the Flash size (KB), base offset in byte 2 (`16` for F4 -> `0x08004000`, `4` for F1 -> `0x08001000`), bootloader version in bytes 3-4 (since 3.5).
   * `CMD_PAGE_OFFSET` (4): allows shifting the base address.
   * `CMD_SIMUL` (5): simulation mode (checksum computed without writing Flash).

## Bootloader entry conditions

The bootloader takes control if any of the following is true:
1. No valid application at `USER_ADDR` (MSP and reset handler checked).
2. Magic word `0x424C` (`MAGIC_WORD1`) in the backup register:
   * F1: `BKP->DR10`
   * F4: `RTC->BKP0R`
3. Double reset: the bootloader temporarily arms the magic word during the 2-second slow LED blink phase at startup. If a second reset occurs in this window, the bootloader starts.
4. BOOT1 jumper set to HIGH.
5. `CMD_START` received on the USB port during the 1.5-second listening window.

# Building the Bootloader Binaries

### Prerequisites (Ubuntu/Debian host):
```bash
sudo apt-get update
sudo apt-get install -y gcc-arm-none-eabi build-essential libusb-1.0-0-dev mingw-w64
```

### All at once (F1 + F4 + F1 updaters):
``````bash
tools/build_all.sh
``````
This rebuilds the F1/F4 bootloaders and the F1 updater binaries from those same
`.bin` files, so the updater always embeds the current bootloader.

### STM32F1:
``````bash
cd F1
bash make_all.sh
# Binaries are exported to F1/bootloader_only_binaries/
# Single target (e.g. BluePill PC13):
make generic-pc13
``````

### STM32F4:
``````bash
cd F4
bash make_all.sh
# Binaries are exported to F4/bootloader_only_binaries/
# Single target:
make blackpill-f401    # BlackPill STM32F401CC (LED PC13, HSE 25MHz)
make blackpill-f411    # BlackPill STM32F411CE (LED PC13, HSE 25MHz)
make discovery-f407    # STM32F4-Discovery F407VG (LED PD12, HSE 8MHz)
make generic-pa1       # Generic F4 target (LED PA1, HSE 25MHz)
``````

### CLI Flasher (`tkg-flash`):
``````bash
cd cli
# Compile for Linux (requires libusb-1.0-dev or libudev-dev)
make
# Cross-compile for Windows (requires i686-w64-mingw32-gcc)
make -f Makefile.win
# Binaries are exported to cli/binaries_dist/
``````

# Hardware test and validation guide

## Step 1: program the bootloader via ST-Link / SWD
* **STM32F103 (BluePill)**:
  ```bash
  st-flash write F1/bootloader_only_binaries/tkg_hid_generic_pc13.bin 0x08000000
  ```
* **STM32F401 / STM32F411 (BlackPill)**:
  ```bash
  st-flash write F4/bootloader_only_binaries/tkg_hid_blackpill_f401.bin 0x08000000
  # or for F411:
  st-flash write F4/bootloader_only_binaries/tkg_hid_blackpill_f411.bin 0x08000000
  ```

## Step 2: check USB detection
Connect the board to the PC over USB:
1. The LED blinks 3 times slowly.
2. Without user firmware, the board stays in bootloader mode (fast blink).
3. Check with `lsusb` under Linux:
   ```bash
   lsusb -d 1209:beba
   # Should show: Bus ... Device ...: ID 1209:beba Generic HID device (TKGL BTL)
   ```
4. Check with the CLI:
   ```bash
   ./cli/binaries_dist/tkg-flash -info
   ```
   Should report the MCU information (version 0350, memory size, offset and base address).

## Step 3: flash a test application
* **Simulation test (no Flash write)**:
  ```bash
  ./cli/binaries_dist/tkg-flash mon_application.bin -sim
  ```
* **Real flash**:
  ```bash
  ./cli/binaries_dist/tkg-flash mon_application.bin -w=15
  ```
* **Flash from the Web Updater**:
  Open `web/tkg-hid-webcli.html` in Chrome/Edge, click "Authorize / Scan", select the `TKGL BTL` device, then drag and drop the `.bin` file.

# Backlog / next steps

1. **Hardware bench tests**:
   - Test hot enumeration / disconnect on USB 2.0 and USB 3.0 hubs.
   - Validate the double-reset behaviour on real BlackPill boards.
2. **Possible new F4 targets**:
   - Targets with a specific crystal (e.g. 12 MHz or 16 MHz on custom boards, adjusting the PLL dividers in `main.c`).
   - Targets with a dual LED or a user button dedicated to bootloader entry.
3. **CI/CD integration**:
   - Add a GitHub Action to build all F1/F4 targets and the Linux/Windows CLI binaries on each commit or release tag.
