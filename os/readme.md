# 4reel OS

Buildroot-based Linux image for the 4reel boards (RV1103 and RV1106).

```sh
git submodule update --init
cd buildroot
make BR2_EXTERNAL=$PWD/../ rv1103g_defconfig
make
```

There are two images written to `os/buildroot/output/images/`
1. `norflash.img` contains SPL and u-boot. It is flashed to NOR flash (and packaged inside `sdcard.img`).
2. `sdcard.img` container `norflash.img` at the begining, the kernel, dtb, and rootfs. It is flashed to the SD card initially and also used for OTA updates.

To update the firmware, you want to flash the SD card image to your sd card.
``` bash
sudo dd if=sdcard.img of=/dev/sdX # Where "X" is replaced with your device
```

On this first successful boot, this will write the `norflash.img` image to the nor flash.

## Memory Layout

```text
SPI NOR (16 MiB)
   0 MiB  +--------------------------------------------------+
          | Boot region (SPL and U-Boot)                     |
          |   64 KiB  SPL / DDR loader                       |
          |  384 KiB  U-Boot                                 |
   1 MiB  +--------------------------------------------------+
          | JFFS2 settings, mounted at /config               |
          |   c2kitc.toml                                    |
          |   4reel-web.calibration                          |
          |   root-password (hash)                           |
  16 MiB  +--------------------------------------------------+

SD card (after flashing sdcard.img)
   0 MiB  +--------------------------------------------------+
          | MBR                                              |
  32 KiB  +--------------------------------------------------+
          | Boot region (SPL and U-Boot)                     |
  48 MiB  +--------------------------------------------------+
          | ext4 root (/dev/mmcblk0p1), mounted at /         |
          |   /boot/zImage        Linux kernel               |
          |   /boot/*.dtb         device tree                |
          |   /boot/norflash.img  bundled NOR image          |
          |   /etc, /usr, ...     Linux root filesystem      |
 560 MiB  +--------------------------------------------------+
          | Unpartitioned space                              |
          |   OTA stages the raw sdcard.img near the end     |
          +--------------------------------------------------+
          | Last 512-byte sector: OTA marker                 |
          +--------------------------------------------------+
```

Initially the NOR is blank, the SD bootloader starts Linux. On first boot `norflash.img` it written, to NOR, and removes the file. Later boots use NOR U-Boot to load Linux from the SD card.

## OTA Update
Linux stages the image at the end of the card. On reboot, U-Boot copies it to the start of the card, verifies the write, and clears the OTA marker. The settings in `/config` survive the SD image replacement.

