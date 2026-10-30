MAX17043 Battery Status
=======================

Shows the readings of a MAX17043 LiPo fuel gauge on the screen, using the
[u8g2](https://github.com/olikraus/u8g2) library: the state of charge, the cell
voltage, the low-battery alert flag and threshold, and the gauge's
configuration and version. The readings are refreshed every two seconds, and
whenever the app gets the screen back. With the kernel's focus manager, the
left button returns the screen to the menu.

The MAX17043 has no standardized system call interface. This app talks to the
kernel's `capsules_extra::max17043` driver directly, at the driver number the
`esp32-c3-devkit-rust-2` board assigns to it (`0xC0000`).
