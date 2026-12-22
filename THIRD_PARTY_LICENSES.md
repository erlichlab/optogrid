# Third Party Licenses

This file documents all third-party dependencies used in the OptoGrid project and their respective licenses.

## License Texts

For full license texts, please refer to:
- MIT License: https://opensource.org/licenses/MIT
- BSD License: https://opensource.org/licenses/BSD-3-Clause
- Apache 2.0: https://opensource.org/licenses/Apache-2.0
- PSF License: https://docs.python.org/3/license.html
- MPL 2.0: https://opensource.org/licenses/MPL-2.0

## Notes

### Software
- bleak, pyzmq, numpy, ahrs, pandas, matplotlib, pyarrow, lgpio, gpiozero, and ws licenses are permissive and compatible with proprietary use.
- zeromq uses MPL 2.0, which permits proprietary use of unmodified versions.
- No modifications have been made to any third-party software source code.

### Firmware
- The firmware is built on Nordic Semiconductor nRF5 SDK 17.1.0 example code, modified for OptoGrid, under the Nordic 5-Clause License (see each file's header). 
- The SoftDevice S132 7.2.0 binary is distributed under Nordic Semiconductor's SoftDevice licence agreement.
- The bootloader includes micro-ecc, under the BSD 2-Clause License.
