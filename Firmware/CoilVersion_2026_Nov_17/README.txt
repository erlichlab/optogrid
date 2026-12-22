OptoGrid firmware - Coil version (2026-11-17)

Hardware: nRF52832, SoftDevice S132 7.2.0, secure bootloader v17.
Application source: OptoGrid V8 OptoCoil, no IMU / magnetometer (coil hardware has none). No real-time opto.

Folder contents
  application/   Application source (main.c, Makefile, linker script, sdk_config.h)
  bootloader/    Secure bootloader source (main.c, Makefile, linker script, sdk_config.h, public_key.c)
  s132_nrf52_7.2.0_softdevice.hex   1. SoftDevice S132 7.2.0
  SoftBoot_v17_noPinReset_VBAT_P28.hex  2. Secure bootloader v17, P0.21 pin reset disabled; waits for
                                       VBAT >= 3.5V on P0.28/AIN4 (VBAT_ADC, 1/2 divider) before booting
  LRV-O-0014.hex   3. Application + bootloader settings page (app v1, bootloader v17)
     Example build: device name LRV-O-0014, as shipped in Spain batch 2 (2026-11-17).

Flashing a device (the three hex files above are a complete example build)
  nRF Connect Programmer: Erase all -> add the 3 hex files -> Write -> power-cycle.
  Or with nrfjprog:
    nrfjprog -f NRF52 --eraseall
    nrfjprog -f NRF52 --program s132_nrf52_7.2.0_softdevice.hex --verify
    nrfjprog -f NRF52 --program SoftBoot_v17_noPinReset_VBAT_P28.hex --verify
    nrfjprog -f NRF52 --program LRV-O-0014.hex --verify
    nrfjprog -f NRF52 --reset
  "Erase all" is required: it clears UICR so P0.21 is no longer the reset pin.

Building
  The build files are included: application/pca10040/s132/armgcc/Makefile, the linker script and
  application/pca10040/s132/config/sdk_config.h; bootloader/pca10040_s132_ble/armgcc/Makefile, its linker
  script and bootloader/pca10040_s132_ble/config/sdk_config.h.
  The Makefiles use paths relative to nRF5 SDK 17.1.0, so place the folders back in the SDK tree:
    application/            -> <SDK>/examples/optogrid_firmware/ble_app_OptoGrid_V8_OptoCoil_NoIMUMag/
    bootloader/             -> <SDK>/examples/dfu/secure_bootloader/
    bootloader/public_key.c -> <SDK>/examples/dfu/public_key.c
  Set DEVICE_NAME in application/main.c for each device before building.

  Application:  cd <SDK>/examples/optogrid_firmware/ble_app_OptoGrid_V8_OptoCoil_NoIMUMag/pca10040/s132/armgcc && make
                -> _build/nrf52832_xxaa.hex  (application only, no settings page)
  Bootloader:   cd <SDK>/examples/dfu/secure_bootloader/pca10040_s132_ble/armgcc && make nrf52832_xxaa_s132
                -> _build/nrf52832_xxaa_s132.hex  (= SoftBoot_v17_noPinReset_VBAT_P28.hex)

Build environment (verified 2026-12-22: rebuilding the sources in this folder reproduces every
hex and zip here byte for byte; DFU zip signatures differ each run, the signed image does not)
  - nRF5 SDK 17.1.0 (nRF5_SDK_17.1.0_ddde560), stock except for the two setup steps below:
      1. micro-ecc (needed by the bootloader): clone https://github.com/kmackay/micro-ecc into
         <SDK>/external/micro-ecc/micro-ecc at commit 541b3a78026420a3e369c4c9281c396b5e531113, then run
         make in <SDK>/external/micro-ecc/nrf52hf_armgcc/armgcc to build micro_ecc_lib_nrf52.a.
      2. <SDK>/components/toolchain/gcc/Makefile.posix: set GNU_INSTALL_ROOT to your toolchain's bin/
         folder and GNU_VERSION ?= 10.3.1.
  - GNU Arm Embedded Toolchain 10.3-2021.10 (arm-none-eabi-gcc 10.3.1 20210824). Other compiler versions
    are untested and will not give byte-identical hex files.
  - GNU Make 3.81
  - nrfutil (legacy 6.1.7) for the settings page and DFU zip; mergehex (nRF Command Line Tools).

Making the application hex with a settings page (item 3) from a new build
  nrfutil settings generate --family NRF52 --application nrf52832_xxaa.hex \
    --application-version 1 --bootloader-version 17 --bl-settings-version 2 settings.hex
  mergehex -m nrf52832_xxaa.hex settings.hex -o <DEVICE_NAME>.hex

BLE DFU zips for later app updates: see dfu_zip_command.txt (example zip included).
The private signing key is not stored in this repository.
