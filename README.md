# HappyMac-PPC
> [!NOTE]
> This fork has been deprecated and is no longer being maintained, and further PPC development has been moved to the main project. You may check it out [here](https://github.com/niighth4wk/happymac).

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
HappyMac supports computers utilizing the **x64** architecture running **Windows 10, version 1809** or later. While a Linux release does exist, it has not undergone further testing and the emulator may be unstable with some functions outright not working at all. To run it, a Linux distribution with **glibc 2.34 or later with support for Qt 6.2 and above** is required.

## Installation
HappyMac comes with precompiled binaries that you can download [here](https://github.com/niighth4wk/happymac-ppc/releases). Simply download the release of your choice, extract it, and run the `happymac` executable. Keep in mind this project does not provide any installation media, firmware, or any software to avoid copyright issues. You must provide them yourself.

*(On Linux, you may have to install Qt 6.2 or higher using your package manager of choice before launching the application)*

## Building
Building requires CMake 3.21 or later, a C++20 compiler, such as GCC 13 or later, and Qt 6.2 (use the MinGW build for Windows!) and above. The build commands listed below assume Qt 6.8.3 is installed, with the `Qt` directory stored inside of the C:\ drive on Windows and the home folder for Linux.

**Windows:**

Compiling on Windows requires the MSYS2 MinGW-w64 shell. Place the source code somewhere you are comfortable with and navigate to it. Run the following commands inside that folder:
```
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=C:/Qt/6.8.3/mingw_64
cmake --build build
cmake --build build --target portable
```

**Linux:**

Compiling on Linux requires you to open your favorite terminal of choice, navigate to the source code directory, and run the following commands inside that directory:
```
cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=$HOME/Qt/6.8.3/gcc_64
cmake --build build
```
If your distribution ships with an older version of GCC, it is recommended to install **g++-13** first using your package manager of choice, and use the following command instead to configure:
```
CXX=g++-13 CC=gcc-13 cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=$HOME/Qt/6.8.3/gcc_64
```
If done correctly, the compiled binaries should appear in ``build/HappyMac`` on Windows, or ``build/happymac`` on Linux.

## Transparency and usage of AI
Especially with today's generation, telling apart whether the code you see here is human-made or AI-generated could be quite difficult. Therefore it would make sense to mention that most of the code related to this project was co-developed with **Claude Opus 5.5**.

Due to this, I recommend you do not use this as reference for any other projects, despite a real human reviewing the code afterwards and guiding it with proper references, implementations, and concepts to work on, AI-generated code should never be trusted, and if anyone is willing to help rewrite the code with authentic human code, then that would be a good help.

If you refuse to use this application due to the sole factor that AI was used during development, then I won't blame you, I respect your opinion, and I reckon you search for another emulator for your needs. This is simply just a passion project of mine that I never thought would get this large, and at first, never thought of releasing it in the first place.
## License
Copyright © 2026 The HappyMac authors

HappyMac is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

HappyMac is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with HappyMac, in the file `LICENSE`. If not, see <https://www.gnu.org/licenses/>.

Apple, Macintosh, Power Macintosh and Mac OS are trademarks of Apple Inc., registered in the U.S. and other countries. HappyMac is not affiliated with, authorized or endorsed by Apple Inc.

## Third-party software
The program uses Qt, under the GNU Lesser General Public License version 3,
see `THIRD-PARTY-NOTICES.txt` and the `licenses` folder.
