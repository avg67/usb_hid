## Pinbelegung für Ser-Key:

Ser_Key_TxD an IO16

Standardmäßig werden GPIO10-GPIO15 und GPIO17 als Eingänge mit Pull-Up
konfiguriert. Damit können sie nicht schweben. Mit `M0S_INIT_EXTRA_GPIO_PINS` in `usb_config.h`
können die früheren GPIO-Ausgänge aktiviert werden. GPIO16 und die onboard LEDs
bleiben unverändert.

## Voraussetzungen

Für den Build werden benötigt:

- Linux oder WSL
- CMake und GNU Make bzw. Ninja
- der [Bouffalo SDK](https://github.com/bouffalolab/bouffalo_sdk)
- die RISC-V-GCC-Toolchain `riscv64-unknown-elf-*`
- ein serielles Programmierwerkzeug mit Zugang zum `/dev/tty*`-Gerät

Download-/Dokumentationslinks:

- [Bouffalo SDK auf GitHub](https://github.com/bouffalolab/bouffalo_sdk)
- [Bouffalo SDK Dokumentation](https://bl-mcu-sdk.readthedocs.io/zh_CN/latest/)
- [Linux-RISC-V-Toolchain](https://github.com/bouffalolab/toolchain_gcc_t-head_linux)
- [Bouffalo Flash Cube / BLFlashCommand](https://github.com/bouffalolab/bouffalo_sdk/tree/master/tools/bflb_tools/bouffalo_flash_cube)

Unter Debian/Ubuntu können CMake und Make zum Beispiel installiert werden:

```bash
sudo apt update
sudo apt install cmake make ninja-build
```

## SDK und Submodule

Dieses Firmware-Projekt enthält keine Git-Submodule. SDK und Toolchain werden
separat heruntergeladen und über `BL_SDK_BASE` bzw. `PATH` eingebunden.

Das SDK sollte für die vorhandene `Makefile` beispielsweise so geklont werden:

```bash
mkdir -p /home/$USER/working/bl616
git clone --recursive https://github.com/bouffalolab/bouffalo_sdk.git \
  /home/$USER/working/bl616/bouffalo_sdk
```

`--recursive` ist wichtig, falls das Bouffalo SDK eigene Git-Submodule
verwendet. Bei einem bereits geklonten SDK können diese wie folgt aktualisiert
werden:

```bash
cd /home/$USER/working/bl616/bouffalo_sdk
git submodule update --init --recursive
```

Danach die Linux-Toolchain in einen lokalen Verzeichnisbaum entpacken oder
klonen:

```bash
git clone https://github.com/bouffalolab/toolchain_gcc_t-head_linux.git \
  /home/$USER/working/bl616/toolchain_gcc_t-head_linux
```

Das Repository erwartet standardmäßig folgenden SDK-Pfad:

```text
/home/avg/working/bl616/bouffalo_sdk
```

Die Toolchain wird standardmäßig unter diesem Pfad erwartet:

```text
/home/avg/working/bl616/toolchain_gcc_t-head_linux/bin
```

Wenn die Verzeichnisnamen anders lauten, passen Sie `BL_SDK_BASE` und
`CROSS_COMPILE` in der `Makefile` an. Alternativ kann der Pfad beim Aufruf
gesetzt werden:

```bash
export BL_SDK_BASE=/pfad/zum/bouffalo_sdk
export PATH=/pfad/zur/toolchain/bin:$PATH
```

## Firmware kompilieren

Repository wechseln und mit GNU Make bauen:

```bash
cd /home/avg/working/github/usb_hid
make CHIP=bl616 BOARD=bl616dk
```

Alternativ mit Ninja:

```bash
make ninja CHIP=bl616 BOARD=bl616dk
```

Mit zusätzlichen GPIO-Ausgaben kann das Projekt nach Aktivieren von
`M0S_INIT_EXTRA_GPIO_PINS` in `usb_config.h` neu gebaut werden.

Die Firmware wird erzeugt als:

```text
build/build_out/usbhost_bl616.bin
```

Zum Löschen des Build-Verzeichnisses:

```bash
make clean
```

## Firmware flashen

Unter Linux wird beispielsweise `/dev/ttyUSB0` verwendet:

```bash
make flash CHIP=bl616 BOARD=bl616dk COMX=/dev/ttyUSB0 BAUDRATE=921600
```

Falls der Benutzer keinen Zugriff auf serielle Geräte hat:

```bash
sudo usermod -aG dialout "$USER"
```

Danach muss die Sitzung ab- und wieder angemeldet werden. Die Flash-Konfiguration
in `flash_prog_cfg.ini` schreibt die Firmware an Adresse `0x000000`.
