# Built bootloader artifacts

Built **2026‑11‑21** in WSL2 (Ubuntu 24.04) from the pinned upstream source — see
`../README.md` for the board config and build recipe.

| File | What it is |
|---|---|
| `cid_mainboard_bootloader-0.11.0_s140_6.1.1.hex` | bootloader **+ S140 6.1.1** merged — the **first‑flash** image (SWD, blank chip; `flash-bootloader.ps1` picks it up automatically) |
| `update-cid_mainboard_bootloader-0.11.0_nosd.uf2` | bootloader **self‑update** UF2 (drag onto the `CIDBOOT` drive) |
| `cid_mainboard_bootloader-0.11.0_s140_6.1.1.zip` | `adafruit-nrfutil` serial‑DFU package (bootloader + SD) |

## Provenance

```
Source:  Adafruit_nRF52_Bootloader @ c67f0bcf0fa8e841426335b1bbde91cda6ca1f50 (tag 0.11.0)
Board:   src/boards/cid_mainboard  <-  ../board/cid_mainboard (this repo, copied in verbatim)
SD:      S140 6.1.1 (upstream in-tree lib/softdevice/s140_nrf52_6.1.1)
Built:   2026-11-21 on WSL2 Ubuntu 24.04
         arm-none-eabi-gcc 13.2.1 (Ubuntu 15:13.2.rel1-2), GNU Make 4.3,
         Python 3.12.3 venv with intelhex 2.3.0 + adafruit-nrfutil 0.5.3.post16
Command: PATH=<venv>/bin:$PATH make BOARD=cid_mainboard PYTHON=<venv>/bin/python3 all
sha256:  3eae2f146f801658b3207114ece3354b93bd98a2f30e74c0428fd6115865c06b  cid_mainboard_bootloader-0.11.0_s140_6.1.1.hex        (517612 bytes)
sha256:  8042410d82e9f14378d071d7d2347a7b5a5f3506dbf37ffc4b8e34b6badb0e77  update-cid_mainboard_bootloader-0.11.0_nosd.uf2       (75264 bytes)
sha256:  3dcf9ec29f098a9547ac21b9df1321f75d7a50c2a8f3d08c7fb60ac9c2e68e78  cid_mainboard_bootloader-0.11.0_s140_6.1.1.zip        (190874 bytes)
```

The disassembly of `main()` and `board_init()` reads the DFU buttons with
`button_pressed(7)` / `button_init(7)` (ESC, P0.07) and `(26)` (SHOT, P0.26).

## Verified

The merged hex parses as valid Intel HEX and spans exactly the expected regions:

```
0x00000000..0x00000B00    2816 B   MBR (from the S140 package)
0x00001000..0x00025DE8  151016 B   S140 6.1.1 SoftDevice (ends below 0x26000 = app link base)
0x000F4000..0x000FC5C4   34244 B   bootloader (high flash)
0x000FD800..0x000FD858      88 B   bootloader config block
0x10001014..0x1000101C       8 B   UICR NRFFW[0]/NRFFW[1] (bootloader addr, MBR params page)
```

Link map at build: FLASH 33580 B / 38 KB (86.30%), BOOTLOADER_CONFIG 88 B / 2 KB.
