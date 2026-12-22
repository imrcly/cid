#include "boards.h"
#include "uf2/configkeys.h"

/*
 * UF2 "CF2" bootloader-config block for the CID main board (nRF52840).
 * These values are nRF52840-generic (identical to the raytac_mdbt50q_rx
 * reference) except entry 208, which the macro fills from this board's
 * USB_DESC_VID / USB_DESC_UF2_PID (board.h) -> 0x239A010B. It is read back when
 * a bootloader self-update UF2 is applied, to verify the image targets this MCU.
 */
__attribute__((used, section(".bootloaderConfig")))
const uint32_t bootloaderConfig[] =
{
  /* CF2 START */
  CFG_MAGIC0, CFG_MAGIC1,                       // magic
  5, 100,                                       // used entries, total entries

  204, 0x100000,                                // FLASH_BYTES = 0x100000 (1 MB)
  205, 0x40000,                                 // RAM_BYTES   = 0x40000 (256 KB)
  208, (USB_DESC_VID << 16) | USB_DESC_UF2_PID, // BOOTLOADER_BOARD_ID = USB VID+PID
  209, 0xada52840,                              // UF2_FAMILY = 0xADA52840 (nRF52840)
  210, 0x20,                                    // PINS_PORT_SIZE = PA_32

  0, 0, 0, 0, 0, 0, 0, 0
  /* CF2 END */
};
