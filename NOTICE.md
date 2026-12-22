# CID — Third-Party Software Notices

This file lists every third-party component that the CID firmware links, embeds,
or redistributes, with the attribution and license texts their licenses require.

**When this file must ship:** include a copy of this file (printed or digital)
with (a) any **assembled unit** sold, (b) any **kit** that includes firmware
binaries (`.hex` / `.uf2` / `.zip`), and (c) it must remain in this repository,
which redistributes the Nordic SoftDevice S140 binary inside
`firmware/bootloader/build/*_s140_6.1.1.hex` / `.zip`.

CID's own source code is licensed per the `LICENSE` file at the repository root.
(License selection for the CID design is tracked as a separate decision; see
`LICENSING-REVIEW.md`.)

---

## 1. Component manifest

Components flashed into every CID unit (application image + first-flash bootloader
image), as verified against the pinned build (`firmware/cid/platformio.ini`,
PlatformIO package `framework-arduinoadafruitnrf52` 1.10700.0 = Adafruit core
1.7.0; bootloader tag 0.11.0 @ `c67f0bcf`).

| # | Component | Version | License | Obligation when shipping units/kits |
|---|-----------|---------|---------|--------------------------------------|
| 1 | Adafruit nRF52 Arduino core (`FrameworkArduino`, `SPI`, `Wire`, variant templates) | 1.7.0 | LGPL-2.1-or-later | Include license reference + attribution (§3.7); keep the library replaceable — satisfied by publishing the firmware source or providing relinkable objects (see LICENSING-REVIEW §4) |
| 2 | FreeRTOS kernel (bundled in core) | V10.0.1 | MIT | Attribution + license text (§3.1) |
| 3 | nrfx (Nordic driver layer, bundled in core) | per core 1.7.0 | BSD-3-Clause | Reproduce notice + disclaimer in accompanying materials (§3.3) |
| 4 | CMSIS (PlatformIO `framework-cmsis`) | 5.7.0 | Apache-2.0 | Provide a copy of the Apache-2.0 license with distributions (§3.6) |
| 5 | Bluefruit52Lib (BLE stack wrapper, bundled in core) | per core 1.7.0 | MIT | Attribution + license text (§3.1) |
| 6 | Adafruit TinyUSB Arduino (bundled in core) | per core 1.7.0 | MIT | Attribution + license text (§3.1) |
| 7 | Adafruit LittleFS + InternalFileSystem wrappers (bundled in core) | per core 1.7.0 | MIT (wrappers) | Attribution + license text (§3.1) |
| 8 | littlefs filesystem core (inside #7) | per core 1.7.0 | BSD-3-Clause | Reproduce notice + disclaimer (§3.3) |
| 9 | Adafruit nRFCrypto wrapper (bundled in core) | per core 1.7.0 | MIT | Attribution + license text (§3.1) |
| 10 | ARM CryptoCell CC310 runtime library (`libnrf_cc310_0.9.13-no-interrupts.a`, linked via #9 — 65 symbols in `firmware.elf`) | 0.9.13 | ARM Object Code and Header Files License v1.0 | Reproduce copyright + disclaimer in accompanying materials (§3.5); no reverse engineering; ARM-target use only |
| 11 | Adafruit GFX Library | 1.12.6 | BSD-2-Clause | Reproduce notice + disclaimer in accompanying materials (§3.2) |
| 12 | Adafruit ST7735/ST7789 Library | 1.11.0 | MIT | Attribution + license text (§3.1) |
| 13 | Adafruit BusIO | 1.17.4 | MIT | Attribution + license text (§3.1) |
| 14 | Adafruit nRF52 UF2 Bootloader | 0.11.0 (`c67f0bcf`) | MIT | Attribution + license text (§3.1) |
| 15 | **Nordic SoftDevice S140** (BLE protocol stack binary + MBR, merged into the first-flash bootloader hex; API headers compiled into the app) | 6.1.1 (FWID 0x00B6) | Nordic 5-clause license | See §2 and §3.4: license text must accompany any standalone binary distribution (kits, this repo); binary-only, Nordic-silicon-only, no reverse engineering |

**Present in the build tree but NOT linked and NOT redistributed** (installed by
PlatformIO as transitive dependencies of #12; verified absent from the link and
untracked by git): Arduino `SD` library 1.3.0 (**GPL-3.0** — must stay unlinked
unless the whole firmware goes GPL) and Adafruit seesaw Library 1.7.9 (no license
file in the installed copy). No obligations attach while they stay unlinked.

---

## 2. Nordic SoftDevice S140 — terms summary

The S140 SoftDevice is a **binary-only** component, copyright Nordic Semiconductor
ASA. Its license (full text in §3.4) permits redistribution but imposes conditions
that survive on every CID unit and every copy of this repository:

- **Binary redistribution** (clause 2): any distribution of the S140 binary —
  e.g. the merged bootloader hex in this repo, or firmware files included with a
  kit — must reproduce the copyright notice, conditions, and disclaimer in the
  accompanying documentation or materials. **This file satisfies that.** The one
  carve-out: the binary *as embedded into a Nordic IC in a product, or a software
  update for such product* is exempt from the notice requirement (i.e. the flashed,
  assembled unit itself).
- **Nordic silicon only** (clause 4): the SoftDevice "must only be used with a
  Nordic Semiconductor ASA integrated circuit." CID uses the nRF52840 (Raytac
  MDBT50Q-P1MV2 module) — compliant.
- **No reverse engineering** (clause 5): the binary "must not be reverse
  engineered, decompiled, modified and/or disassembled." This restriction flows
  to anyone who receives CID firmware images.

---

## 3. License texts and attributions

### 3.1 MIT License

The following components are licensed under the MIT License, reproduced below:

- FreeRTOS kernel V10.0.1 — Copyright (C) 2017 Amazon.com, Inc. or its affiliates
- Bluefruit52Lib — Copyright (c) 2019, hathach (tinyusb.org) for Adafruit
- Adafruit TinyUSB Arduino — Copyright (c) 2019 Ha Thach for Adafruit Industries
- Adafruit LittleFS / InternalFileSystem wrappers — Copyright (c) 2019 hathach for Adafruit Industries
- Adafruit nRFCrypto (wrapper) — Copyright (c) 2020 Adafruit Industries
- Adafruit ST7735 and ST7789 Library — Written by Limor Fried/Ladyada for Adafruit Industries ("MIT license, all text above must be included in any redistribution"; see also §3.8)
- Adafruit BusIO — Copyright (c) 2017 Adafruit Industries
- Adafruit nRF52 UF2 Bootloader — Copyright (c) 2016 Adafruit Industries

> MIT License
>
> Permission is hereby granted, free of charge, to any person obtaining a copy
> of this software and associated documentation files (the "Software"), to deal
> in the Software without restriction, including without limitation the rights
> to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
> copies of the Software, and to permit persons to whom the Software is
> furnished to do so, subject to the following conditions:
>
> The above copyright notice and this permission notice shall be included in
> all copies or substantial portions of the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
> IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
> FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
> LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
> OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
> THE SOFTWARE.

### 3.2 BSD 2-Clause (Adafruit GFX Library)

> Software License Agreement (BSD License)
>
> Copyright (c) 2012 Adafruit Industries.  All rights reserved.
>
> Redistribution and use in source and binary forms, with or without
> modification, are permitted provided that the following conditions are met:
>
> - Redistributions of source code must retain the above copyright notice,
>   this list of conditions and the following disclaimer.
> - Redistributions in binary form must reproduce the above copyright notice,
>   this list of conditions and the following disclaimer in the documentation
>   and/or other materials provided with the distribution.
>
> THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
> AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
> IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
> ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
> SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
> INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
> CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
> ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
> POSSIBILITY OF SUCH DAMAGE.

### 3.3 BSD 3-Clause

Applies to: **nrfx** — Copyright (c) 2017–2020, Nordic Semiconductor ASA;
**littlefs** — Copyright (c) 2017, Arm Limited (SPDX: BSD-3-Clause).

> Redistribution and use in source and binary forms, with or without
> modification, are permitted provided that the following conditions are met:
>
> 1. Redistributions of source code must retain the above copyright notice,
>    this list of conditions and the following disclaimer.
> 2. Redistributions in binary form must reproduce the above copyright notice,
>    this list of conditions and the following disclaimer in the documentation
>    and/or other materials provided with the distribution.
> 3. Neither the name of the copyright holder nor the names of its contributors
>    may be used to endorse or promote products derived from this software
>    without specific prior written permission.
>
> THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
> AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
> IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
> ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
> SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
> INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
> CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
> ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
> POSSIBILITY OF SUCH DAMAGE.

### 3.4 Nordic SoftDevice S140 v6.1.1 license (verbatim)

Source: `s140_nrf52_6.1.1_license-agreement.txt` as shipped with the S140 6.1.1
release (verified against the Adafruit_nRF52_Bootloader 0.11.0 source tree the
CID bootloader is built from; the identical text appears in the SoftDevice API
headers compiled into the application).

> Copyright (c) 2007 - 2018, Nordic Semiconductor ASA
> All rights reserved.
>
> Redistribution and use in source and binary forms, with or without modification,
> are permitted provided that the following conditions are met:
>
> 1. Redistributions of source code must retain the above copyright notice, this
>    list of conditions and the following disclaimer.
>
> 2. Redistributions in binary form, except as embedded into a Nordic
>    Semiconductor ASA integrated circuit in a product or a software update for
>    such product, must reproduce the above copyright notice, this list of
>    conditions and the following disclaimer in the documentation and/or other
>    materials provided with the distribution.
>
> 3. Neither the name of Nordic Semiconductor ASA nor the names of its
>    contributors may be used to endorse or promote products derived from this
>    software without specific prior written permission.
>
> 4. This software, with or without modification, must only be used with a
>    Nordic Semiconductor ASA integrated circuit.
>
> 5. Any software provided in binary form under this license must not be reverse
>    engineered, decompiled, modified and/or disassembled.
>
> THIS SOFTWARE IS PROVIDED BY NORDIC SEMICONDUCTOR ASA "AS IS" AND ANY EXPRESS
> OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
> OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
> DISCLAIMED. IN NO EVENT SHALL NORDIC SEMICONDUCTOR ASA OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
> GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
> HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
> LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
> OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

### 3.5 ARM Object Code and Header Files License v1.0 (CryptoCell CC310)

Applies to `libnrf_cc310_0.9.13-no-interrupts.a` and its header files, linked into
the CID application via Adafruit nRFCrypto.

> Copyright (c) 2016-2017, ARM Limited or its affiliates. All rights reserved
>
> This file and the related binary are licensed under the following license:
>
> ARM Object Code and Header Files License, v1.0 Redistribution.
>
> Redistribution and use of object code, header files, and documentation, without
> modification, are permitted provided that the following conditions are met:
>
> 1) Redistributions must reproduce the above copyright notice and the
>    following disclaimer in the documentation and/or other materials
>    provided with the distribution.
>
> 2) Unless to the extent explicitly permitted by law, no reverse
>    engineering, decompilation, or disassembly of is permitted.
>
> 3) Redistribution and use is permitted solely for the purpose of
>    developing or executing applications that are targeted for use
>    on an ARM-based product.
>
> DISCLAIMER. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
> CONTRIBUTORS "AS IS." ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT
> NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, NON-INFRINGEMENT,
> AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
> COPYRIGHT HOLDERS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
> SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
> TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
> PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
> LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
> NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
> SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

### 3.6 Apache License 2.0 (CMSIS)

CMSIS 5.7.0 — Copyright (c) ARM Limited. Licensed under the Apache License,
Version 2.0 (the "License"); full text: <https://www.apache.org/licenses/LICENSE-2.0>
and in the installed package (`framework-cmsis/LICENSE.txt`). Distributions of CID
firmware binaries should be accompanied by a copy of the Apache-2.0 license text
(bundle it with shipped product documentation alongside this file). The CMSIS
package contains no separate NOTICE file.

### 3.7 GNU Lesser General Public License 2.1 (Adafruit nRF52 Arduino core)

The Arduino core layer (`cores/nRF5`, `SPI`, `Wire`, and the variant templates the
CID variant is modelled on) is:

> Copyright (c) 2015 Arduino LLC. All right reserved.
> Copyright (c) 2016 Sandeep Mistry All right reserved.
> Copyright (c) 2017 Adafruit Industries. All rights reserved.
>
> This library is free software; you can redistribute it and/or modify it under
> the terms of the GNU Lesser General Public License as published by the Free
> Software Foundation; either version 2.1 of the License, or (at your option)
> any later version.

Full license text: <https://www.gnu.org/licenses/old-licenses/lgpl-2.1.html> and
in the installed package (`framework-arduinoadafruitnrf52/LICENSE`). Core source:
<https://github.com/adafruit/Adafruit_nRF52_Arduino>. The CID firmware statically
links this library; see `LICENSING-REVIEW.md` §4 for how the LGPL relink
requirement is met per distribution mode.

### 3.8 Protocol reference attributions (SAP6 BLE link)

`firmware/cid/src/ble/sap6_link.cpp/.h` implements the SAP6 cave-survey BLE
protocol. Peripheral-side frame/sequence/ACK semantics follow
**CircuitPython_CaveBLE** — Copyright (c) 2023 Phil Underwood for Underwood
Underground, MIT License (<https://github.com/furbrain/CircuitPython_CaveBLE>);
the MIT text in §3.1 covers this attribution. Wire-protocol facts (UUIDs, frame
layout, ACK rule, command bytes) were verified against TopoDroid
(<https://github.com/marcocorvi/topodroid>, GPL-3.0) **as a specification
reference only — no TopoDroid code is included in CID** (provenance analysis:
`LICENSING-REVIEW.md` §3).

---

*Manifest verified 2026-07-13 against the pinned build; see `LICENSING-REVIEW.md`
for evidence trails, the SAP6 provenance analysis, and per-sales-mode obligations.*
