# OptoGrid

OptoGrid is a low-cost wireless system for transcranial photostimulation and motion tracking in freely behaving mice, combining a flexible grid of 64 individually addressable LEDs (up to 128) over the intact skull, 9-axis motion tracking with an IMU and magnetometer, battery or wireless power, and user-friendly control software. 

## Specification

### Weight
| Component                | Weight (g) |
|--------------------------|------------|
| Battery PCB Assembly     | 0.9        |
| Main PCB Assembly        | 0.5        |
| Housing units + magnets  | 1.0        |
| **Total weight**         | **2.4**    |

### Battery link
https://www.aliexpress.com/item/1005007806295703.html?spm=a2g0o.order_list.order_list_main.10.24551802WD2qNq

## Folder Structure

- **3D/**  
  CAD models and mechanical assemblies for OptoGrid.

- **PCB/**  
  Original PCB project file (.eprj) exported from JLCEDA Pro, a folder containing PCB design files exported to Altium Designer format, PDF of the schematics, and exported PCBA production files.

- **Firmware/**  
  nRF52832 firmware for the battery version and the coil version. Each folder contains the application and bootloader source code, ready-to-flash hex files, an example DFU zip, and a README with flashing and build instructions.

- **Software/**  
  OptoGrid Manager, the computer software for controlling OptoGrid: a web dashboard, a headless BLE backend, and Python and MATLAB APIs. See Software/README.md for setup.

- **OptoGrid_Photos.pdf/**  
  Photos of OptoGrid V0.05 assembly.
- **Assembly_SOP_V1.pdf/**  
  Protocl to reproduce OptoGrid V0.05 assembly.


## Purpose

This repository is to share the hardware design files of OptoGrid with OpenEphys. Its license is set to "All Rights Reserved" for now until device distribution begins. 