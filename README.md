# HappyMac-PPC
<p align="center">
  <img src="images/demo.png" width="350" alt="HappyMac running Copland D9 on the Power Macintosh 6100">
</p>
<p align="center">
  <em>HappyMac running the October 1995 "Tools Release" of Copland on an emulated Power Macintosh 6100.</em>
</p>

## Introduction
> [!WARNING]
> HappyMac in its current state is not perfect and therefore, the emulator has a small chance to be unstable and could be slow and unoptimized on lower-end machines. Do not use this as your main environment for emulating a PowerPC machine *yet!*
### What is HappyMac?
HappyMac is a soon-to-be-fully-released **hardware-accurate** Macintosh emulator capable of emulating various PPC and 68k machines, this fork in particular, **HappyMac-PPC**, is a stripped down version capable of emulating a PowerPC 601 processor alongside the Power Macintosh 6100 machine model.
### Compatibility
HappyMac supports computers utilizing the **x64** architecture running **Windows 10, version 1809**. While a Linux release does exist, it has not undergone further testing and the emulator may be unstable with some functions outright not working at all. To run it, a Linux distribution with **glibc 2.34 or later with support for Qt 6.2 and above** is required.

## Installation
HappyMac comes with precompiled binaries that you can download [here](https://github.com/niighth4wk/happymac-ppc/releases). Simply download the release of your choice, extract it, and run the `happymac` executable. Keep in mind this project does not provide any installation media, firmware, or any software to avoid copyright issues. You must provide them yourself.

*(On Linux, you may have to install Qt 6.2 or higher using your package manager of choice before launching the application)*

## Building

## License
Copyright © 2026 The HappyMac authors

HappyMac is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

HappyMac is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with HappyMac, in the file `LICENSE`. If not, see <https://www.gnu.org/licenses/>.

Apple, Macintosh, Power Macintosh and Mac OS are trademarks of Apple Inc., registered in the U.S. and other countries. HappyMac is not affiliated with, authorized or endorsed by Apple Inc.

## Third-party software
The program uses Qt, under the GNU Lesser General Public License version 3;
see `THIRD-PARTY-NOTICES.txt` and the `licenses` folder.
