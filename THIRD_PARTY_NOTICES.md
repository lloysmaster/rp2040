# Third-party notices and license inventory

This file records third-party code and build dependencies identified in the
`feature/flash-config-persistence` source tree. It is an inventory of known
components, not a claim that every transitive toolchain or host dependency is
vendored in this repository.

## Project code

Unless a file or component says otherwise, original project code is offered
under the MIT License; see [LICENSE-MIT](LICENSE-MIT). The MIT notice is not
intended to relicense third-party code or override a component-specific
license.

## 4-Way / BLHeli interface

The implementation in `src/esc/four_way/` is identified in its source headers
as based on the `serial_4way` interface from Cleanflight/Betaflight. The
upstream interface identifies **4712** as its original author and is licensed
under GNU GPL version 3 or (at the recipient's option) any later version.

- Upstream source: https://github.com/betaflight/betaflight/blob/master/src/main/io/serial_4way.c
- Upstream project: https://github.com/betaflight/betaflight
- License: [LICENSE-GPL-3.0](LICENSE-GPL-3.0)
- Local implementation: `src/esc/four_way/`

The local source files carry `SPDX-License-Identifier: GPL-3.0-or-later`.
The protocol attribution is not a claim that the whole Betaflight firmware is
included. Preserve this attribution and the GPL notice when copying or
redistributing this component.

## Raspberry Pi Pico SDK

The build is configured for Raspberry Pi Pico SDK **2.2.0** in
`CMakeLists.txt`. The SDK is normally fetched externally by CMake (or supplied
from a local SDK installation); it is not vendored in full here.

- Project: https://github.com/raspberrypi/pico-sdk
- License: BSD 3-Clause.
- The repository does vendor `pico_sdk_import.cmake`, copied from the SDK's
  `external/pico_sdk_import.cmake`; its original Raspberry Pi copyright,
  BSD-3-Clause conditions and disclaimer remain in that file.

When distributing a firmware binary, include the applicable SDK notices for
the exact SDK checkout used to build it, including any SDK components actually
linked into that binary.

## TinyUSB

The firmware links the `tinyusb_device` target supplied by the selected Pico
SDK checkout. TinyUSB is an upstream dependency of the SDK and is distributed
under the MIT License.

- Project: https://github.com/hathach/tinyusb
- License: MIT.
- The exact TinyUSB revision is inherited from the Pico SDK checkout used for
  the build; this repository does not pin it independently.

Retain the TinyUSB license and copyright notice from that SDK checkout when
redistributing binaries or source bundles that include TinyUSB.

## Build tools and host-side Python packages

The source tree contains host utilities that may use packages such as
`pyserial`, `evdev`, and `vgamepad`. They are installed separately and are
not vendored by this repository. Their respective licenses apply to those
packages; consult the package metadata for the exact versions installed.
The CMake toolchain and compiler are also external build tools, not project
source code.

## Scope and verification

This inventory is based on the checked-in source, build configuration and
license headers. The Pico SDK and TinyUSB revisions can vary with the SDK
installation, so a release build should record the exact SDK commit/tag and
retain the corresponding upstream license files. Review newly added
submodules, generated code, copied examples and source files before each
release; add their notices here rather than assuming the project MIT license
covers them.
