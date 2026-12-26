/***********************************************************************/
/*  This file is part of the ARM Toolchain package                     */
/*  Copyright (c) 2011 Keil - An ARM Company. All rights reserved.     */
/***********************************************************************/
/*                                                                     */
/*  FlashDev.c:  Device Description for ST STM32h7xx Flash             */
/*                                                                     */
/***********************************************************************/
/*
 * Based on the Arm CMSIS flash programming algorithm template (FlashDev.c).
 * Modified by DrGebb, 2026: device description for W25Q32 (4 MB, 0x90000000).
 * This is an altered version, not the original Arm software.
 */
#include "FlashOS.h"

#ifdef FLASH_MEM

struct FlashDevice const FlashDevice = {
    FLASH_DRV_VERS,                 // Driver version (do not modify)
    "W25Q32_STM32H523_SingleSPI",   // Algorithm name
    EXTSPI,                         // Memory type: external SPI Flash
    0x90000000,                     // Base address (OCTOSPI1 Memory-Mapped)
    0x00400000,                     // Size: 4 MB (32 Mbit)
    0x00001000,                     // Page transfer buffer: 4096 B (internally split into 256 B chunks — much faster!)
    0x00,                           // Reserved, always 0
    0xFF,                           // Value of erased memory
    500,                            // Timeout for programming 4 KB buffer (ms)
    2000,                           // Timeout for erasing 4 KB sector (ms)

    {
        { 0x001000, 0x000000 },     // 4 KB sectors (0x1000) starting at address 0x000000
        { SECTOR_END }
    }
};

#endif /* FLASH_MEM */
