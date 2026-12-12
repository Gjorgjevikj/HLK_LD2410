# HLK-LD2410 library v 0.9.5

 Arduino library for the Hi-Link LD2410 24Ghz FMCW radar sensor

 PLEASE NOTE: I am a hobbyist. I have no affiliation with any manufacturer developing or selling radar modules.

  This sensor is a Frequency Modulated Continuous Wave radar, which makes it good for presence detection and its sensitivity at different ranges to both static and moving targets can be configured.
 
  todo:
   - better documentation
   - examples
   - support for new firmware
   - support for other (simmilar) radar sensors 

  The code in this library was developed from scratch based on the manufacturer datasheet(s) https://drive.google.com/drive/folders/1p4dhbEJA3YubyIjIIC7wwVsSo8x29Fq-
  
  History of changes:
   - 14.01.2024 - v0.9.0 initial 
   - 23.01.2024 - v0.9.1 corrected minor bug in reqVersion and reqParameter that did not work correctly if not called from config mode
   - 25.01.2024 - v0.9.2 added functions for distance resolution reading and setting, Bluetooth, MAC address, fixed bug in reset function, ...
   - 31.01.2024 - v0.9.3 changes in low level reading, support for timing during sending (to support RD-01 module), refactoring in readAckFrame()
   - 12.12.2026 - v0.9.5 frame parser rewritten as a state machine with frame validation and resync (H-1, H-2, H-3), per-instance inter-command delay (H-4), endianness guard, type and range checked getters (H-6), light level / OUT state and light-assisted OUT control (H-7), runtime logger setLogger() (H-8), ACK matched to its command with one timeout and enableConfigMode() retries (H-9), Bluetooth password and automatic threshold calibration (untested)

## Untested features

These functions have not been verified on a real module yet - please report whether they work:

- `setBluetoothPassword()` (command 0x00A9)
- `startAutoThreshold()` / `reqAutoThresholdStatus()` (commands 0x000B / 0x001B, firmware 2.44 or newer). They are not in the Hi-Link datasheets; the frame format is taken from other libraries. See the `auto_threshold` example.

## License

Released under the [GNU General Public License v3.0 (GPL-3.0)](https://www.arduinolibraries.info/licenses/gpl-3-0),
see the [LICENSE](LICENSE) file for the full license.

This library is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
