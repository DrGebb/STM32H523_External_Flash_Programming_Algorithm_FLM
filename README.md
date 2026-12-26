# STM32H523 + W25Q32 External Flash Programming Algorithm (`.FLM`)

A standalone, bare-metal CMSIS-Pack Flash Programming Algorithm (`.FLM`) for external **Winbond W25Q32 (4 MB)** SPI NOR Flash connected to the **OCTOSPI1** peripheral of **STM32H523CET6** in **Single-SPI** mode (mapped at `0x90000000`).

Written entirely at the **CMSIS register level** with zero HAL, LL, RTOS, or `libc` dependencies. During programming/debugging, the flasher (`pyOCD`, Keil MDK, J-Link, etc.) loads this algorithm into internal SRAM to erase, program, and verify external Flash alongside internal Flash.

---

## Project Overview & Benefits

Having a custom `.FLM` algorithm makes external SPI Flash a seamless extension of the microcontroller's memory map at build and debug time:

1. **Single-Click Multi-Region Flashing:** Data and code linked for both internal Flash (`0x08000000`) and external Flash (`0x90000000`) are bundled into a single `.hex`/`.axf` image and flashed automatically by the debugger—no custom UART/USB loaders or manual flashing tools needed.
2. **Freeing Up Internal Flash:** Large assets (lookup tables, fonts, display graphics, audio samples, ML model weights, configuration blobs, or XIP functions) can be offloaded to the 4 MB external chip, preserving the MCU's 512 KB internal Flash for time-critical firmware.
3. **Section-Based Placement in C:** Variables, constant arrays, or functions only need a section attribute; the linker and `.FLM` handle placement and flashing automatically:

```c
/* Place a constant array or lookup table in external W25Q32 (0x90000000) */
__attribute__((used, section(".ext_flash")))
const uint8_t ext_lookup_table[4096] = {
    0xDE, 0xAD, 0xBE, 0xEF,
    /* ... */
};

/* For XIP (Execute In Place) — place a function directly in external Flash */
__attribute__((section(".ext_flash")))
uint32_t ext_xip_func(uint32_t a, uint32_t b)
{
    return (a + b) * 3U + 7U;
}
```

Once `OCTOSPI1` is switched to **Memory-Mapped** mode (`FMODE = 11`) at runtime, these arrays and functions are directly accessible via pointers or direct calls at `0x90000000`.

**Minimal Footprint:** By avoiding HAL/BSP and `libc`, the executable code section (`PrgCode`) takes only **3148 bytes** (~**3.1 KB** in SRAM)—over **100× smaller** than ST's HAL-based reference `.FLM` (`MX25LM51245G_STM32H573I-DK.FLM`, 349 KB).

---

## Toolchain & Environment

* **Environment:** VS Code (Keil Studio / MDK v6)
* **Toolchain:** Arm Compiler for Embedded 6.24 (`armclang` / `armlink`)
* **Build System:** CMSIS-Toolbox (`csolution` / `cbuild` 2.12.0)
* **Target MCU:** STM32H523CET6 (LQFP48, Arm Cortex-M33, 512 KB Internal Flash, 272 KB SRAM; algorithm executes from SRAM on internal HSI @ 32 MHz)
* **External Memory:** Winbond `W25Q32JV` (32 Mbit / 4 MB SPI NOR Flash, mapped at `0x90000000`, 4 KB sectors)
* **Drivers & Runtime:** Pure CMSIS Register-Level (`stm32h5xx.h`, zero HAL/LL, zero RTOS, zero `libc`)
* **CMSIS Packs:** `ARM::CMSIS@6.3.0` (`CMSIS:CORE@6.2.0`), `Keil::STM32H5xx_DFP@2.3.1` (`FlashOS.h`, `Target.lin`)
* **Debugger / Loader:** `pyOCD` (CMSIS-DAP / ST-Link over SWD @ 10 MHz)

---

## Technical Details

### 1. Pin Configuration (Single-SPI, 4 Signal Lines)

| W25Q32 Pin | STM32H523 Pin | Alternate Function | Role / Configuration |
| :--- | :--- | :--- | :--- |
| **`CLK`** | `PA3` | `AF3` (`OCTOSPI1_CLK`) | 16.0 MHz clock (`NoPull`, `High` speed) |
| **`CS`** | `PB10` | `AF9` (`OCTOSPI1_NCS`) | Chip select (`Pull-Up`, `High` speed) |
| **`DI`** | `PB1` | `AF6` (`OCTOSPI1_IO0`) | MOSI / `SO` (`NoPull`, `High` speed) |
| **`DO`** | `PB0` | `AF6` (`OCTOSPI1_IO1`) | MISO / `SI` (`NoPull`, `High` speed) |
| **`VCC` / `GND`** | `3.3V` / `GND` | — | 3.3 V supply + 100 nF ceramic decoupling capacitor |

*(In Single-SPI mode, `IO2`/`PA7` and `IO3`/`PA1` are not used; designed for a standard 6-pin W25Q32 module where `WP#` and `HOLD#` are tied high on the breakout board.)*

### 2. Deterministic Clock Startup & Bus Recovery

Because a debugger may invoke `.FLM` either right after a hardware reset or over an already running application (with PLL and Memory-Mapped mode active), `Init()` enforces a known clean hardware state:
* Forces internal `HSI` (64 MHz) on, switches `SYSCLK` to `HSI`, and disables `PLL1`/`PLL2` if active.
* Configures `HSIDIV = /2` → **`SYSCLK = HCLK = 32 MHz`** (safe reset-default frequency in `VOS3`) and resets bus prescalers (`RCC->CFGR2 = 0`).
* Routes `HCLK` to `octospi_ker_ck` (`RCC->CCIPR4`), enables `GPIOA`, `GPIOB`, and `OCTOSPI1` clocks.
* If `OCTOSPI1` is left `BUSY` (e.g., from an active Memory-Mapped session), issues a clean `ABORT` before reconfiguring `OCTOSPI1` with `PRESCALER = 1` (**16.0 MHz**, 50% duty cycle, SPI Mode 0, `DEVSIZE = 21` for 4 MB, `DLYBYP = 1`, `CSHT = 3`).

### 3. Implemented CMSIS Flash Algorithm API (`FlashPrg.c` & `FlashDev.c`)

* **`Init(adr, clk, fnc)`** — Configures HSI, GPIO, and `OCTOSPI1`; automatically enters Memory-Mapped mode when called with `fnc == 3` (*Verify*).
* **`UnInit(fnc)`** — Cleanly exits Memory-Mapped mode (`__DSB()` + `ABORT` + `BUSY == 0` wait per RM0481 Section 24.4.19) and disables `OCTOSPI1`.
* **`EraseSector(adr)`** — Issues `WREN (0x06)` + 4 KB Sector Erase (`0x20`) + hardware **Automatic Status-Polling** (`0x05` `WIP == 0` via `OCTOSPI_SR_SMF`).
* **`EraseChip()`** — Issues `WREN (0x06)` + Chip Erase (`0xC7`) + hardware status-polling.
* **`ProgramPage(adr, sz, buf)`** — Accepts up to **4096-byte** RAM transfer buffers (`szPage = 0x1000` in `FlashDev.c` to minimize SWD round-trip overhead) and splits writes internally into 256-byte physical flash pages (`0x02` Page Program + status-polling).
* **`BlankCheck(adr, sz, pat)`** — Verifies erased blocks using Indirect Fast Read (`0x0B`, 8 dummy cycles) in 64-byte stack chunks.
* **`Verify(adr, sz, buf)`** — Ensures Memory-Mapped mode (`0x0B` Fast Read) and performs byte-by-byte verification via `0x90000000`, returning the exact failing address (`adr + i`) on mismatch or `adr + sz` on success.
* **State Guards (`FLM_EnsureIndirect` / `FLM_EnsureMemoryMapped`):** Safely manages transitions between Indirect and Memory-Mapped modes regardless of the call sequence used by the host flasher.

---

## Key Compiler & Linker Flags (Arm Compiler 6.24)

To make the `.FLM` ELF fully **Position-Independent (PIC)** and free of C runtime startup dependencies:

* **Compiler Flags (`armclang`):**
  * `-DFLASH_MEM` — Enables the `FlashDevice` descriptor and Flash algorithm entry points in `FlashDev.c` / `FlashPrg.c`.
  * `-DSTM32H523xx` — Selects STM32H523 register definitions in `stm32h5xx.h`.
  * `-fropi -frwpi` — Generates Read-Only and Read-Write Position-Independent code/data so the debugger can relocate `PrgCode`/`PrgData` anywhere in SRAM using static base register `R9`.
  * `-ffreestanding -fno-builtin` — Prevents the compiler from replacing loops with `libc` calls (`memcpy`/`memset`) that may contain absolute addresses incompatible with `PRG 0 PI`.
  * `-fno-exceptions -fno-unwind-tables -fno-asynchronous-unwind-tables` — Strips exception/unwind metadata to keep the binary minimal.
  * `-Os` — Optimizes for code size.

* **Linker Flags (`armlink`):**
  * Scatter script `Target.lin` — Places all code and RW/ZI data into the `PRG 0 PI` region (`PrgCode`, `PrgData`) and `FlashDevice` (`FlashDev.o`) last in `DevDscr`.
  * `--no_scanlib` — Disables linking standard C runtime libraries and entry-point startup (`__main` / `Reset_Handler`).
  * `--diag_suppress=L6305,L6314W,L6914W` — Suppresses expected warnings for an entry-less, scatter-loaded Flash algorithm ELF (`Image Entry point: Not specified`).

---

## Memory Footprint & Verification

From the `fromelf` ELF report (`Debug` build):

| Section | Purpose | Size |
| :--- | :--- | :---: |
| **`PrgCode`** | Executable code & RO constants (`SHF_ALLOC \| SHF_EXECINSTR`) | **3148 bytes** |
| **`PrgData`** | RW/ZI data section (`SHF_ALLOC \| SHF_WRITE`) | **4 bytes** |
| **`DevDscr`** | `FlashDevice` descriptor table (`FlashDev.o`) | **4256 bytes** |

Verified on hardware with `pyOCD` (CMSIS-DAP, SWD @ 10 MHz): flashing a combined `.hex` image spanning internal Flash (`0x08000000`) and external `W25Q32` (`0x90000000`) succeeded at **11.35 kB/s** (4 sectors erased, 23 pages programmed), with runtime readback verification confirming **0 mismatches**.

## License

Copyright (c) 2026 DrGebb

My original code and documentation in this repository (the W25Q32 / OCTOSPI1 flash algorithm, build configuration and this README) are released under the **MIT License**, see [LICENSE](LICENSE).

### Third-party files

These files are not relicensed under MIT:

| File | Origin | License |
|---|---|---|
| `flash_flm/FlashOS.h` | Arm | Permissive, see the file header |
| `flash_flm/stm32h5xx.h`, `stm32h523xx.h` | STMicroelectronics | Apache-2.0 |
| `flash_flm/Target.lin` | `Keil::STM32H5xx_DFP` flash algorithm template | See the pack license |

CMSIS Packs are not included and are downloaded at build time under their own licenses.

### Toolchain notice

Built with Keil MDK v6 (CMSIS-Toolbox, Arm Compiler for Embedded 6.24) under the MDK-Community (non-commercial) license. Commercial use of the Arm tools requires a paid license (MDK Essential / Professional), see [Keil MDK](https://www.keil.arm.com/keil-mdk).

No prebuilt `.FLM` or firmware is distributed. This notice covers the build tools only.
