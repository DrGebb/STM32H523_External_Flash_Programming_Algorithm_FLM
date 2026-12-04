#include "FlashOS.h"
#include "stm32h5xx.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * Hardware configuration (HSI = 32 MHz -> OCTOSPI CLK = 16 MHz, Single-SPI)
 * Pins: PA3=CLK (AF3), PB10=NCS (AF9), PB1=IO0/DI (AF6), PB0=IO1/DO (AF6)
 * ============================================================================ */
#define FLM_FLASH_BASE          0x90000000UL
#define FLM_FLASH_SIZE          0x00400000UL    // 4 MB
#define FLM_PAGE_SIZE           256UL
#define FLM_SECTOR_SIZE         4096UL

#define FLM_OSPI_PRESCALER      1U              // 32 MHz / (1 + 1) = 16.0 MHz
#define FLM_OSPI_DEVSIZE        21U             // 2^(21 + 1) = 4 MB
#define FLM_OSPI_CSHT           3U              // 4 CS high cycles (250 ns)
#define FLM_TIMEOUT_LOOPS       2000000U
#define FLM_CHIP_ERASE_LOOPS    0x40000000UL    // With margin up to ~60+ sec for 0xC7

/* ============================================================================
 * Low-level hardware (without HAL, LL, and libc)
 * ============================================================================ */

static void FLM_GPIO_ConfigAF(GPIO_TypeDef *port, uint32_t pin_num,
                              uint32_t af, uint32_t speed, uint32_t pull)
{
    uint32_t pos2    = pin_num * 2U;
    uint32_t afr_idx = pin_num >> 3U;
    uint32_t afr_pos = (pin_num & 7U) * 4U;

    MODIFY_REG(port->MODER,   (3UL << pos2),   (2UL << pos2));
    CLEAR_BIT(port->OTYPER,   (1UL << pin_num));
    MODIFY_REG(port->OSPEEDR, (3UL << pos2),   (speed << pos2));
    MODIFY_REG(port->PUPDR,   (3UL << pos2),   (pull << pos2));
    MODIFY_REG(port->AFR[afr_idx], (0xFUL << afr_pos), (af << afr_pos));
}

static void FLM_Clock_Init_HSI_32MHz(void)
{
    SET_BIT(RCC->CR, RCC_CR_HSION);
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {}

    CLEAR_BIT(RCC->CFGR1, RCC_CFGR1_SW_Msk);
    while ((RCC->CFGR1 & RCC_CFGR1_SWS_Msk) != 0U) {}

    CLEAR_BIT(RCC->CR, RCC_CR_PLL1ON | RCC_CR_PLL2ON);
    while ((RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY)) != 0U) {}

    MODIFY_REG(RCC->CR, RCC_CR_HSIDIV_Msk, (1UL << RCC_CR_HSIDIV_Pos)); // 64/2 = 32 MHz
    while ((RCC->CR & RCC_CR_HSIDIVF) == 0U) {}

    RCC->CFGR2 = 0U;
}

static bool FLM_WaitNotBusy(uint32_t loops)
{
    while (OCTOSPI1->SR & OCTOSPI_SR_BUSY)
    {
        if (--loops == 0U) return false;
    }
    return true;
}

static void FLM_RecoverAbort(void)
{
    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF | OCTOSPI_FCR_CSMF | OCTOSPI_FCR_CTOF;
    if (OCTOSPI1->SR & OCTOSPI_SR_BUSY)
    {
        SET_BIT(OCTOSPI1->CR, OCTOSPI_CR_ABORT);
        (void)FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
        OCTOSPI1->FCR = OCTOSPI_FCR_CTCF;
    }
}

static bool FLM_EnsureIndirect(void)
{
    if (((OCTOSPI1->CR & OCTOSPI_CR_FMODE_Msk) >> OCTOSPI_CR_FMODE_Pos) == 3U)
    {
        __DSB();
        SET_BIT(OCTOSPI1->CR, OCTOSPI_CR_ABORT);
        if (!FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS)) return false;
        OCTOSPI1->FCR = OCTOSPI_FCR_CTCF;
        MODIFY_REG(OCTOSPI1->CR, OCTOSPI_CR_FMODE_Msk, 0U);
        __DSB();
    }
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

static bool FLM_EnsureMemoryMapped(void)
{
    if (((OCTOSPI1->CR & OCTOSPI_CR_FMODE_Msk) >> OCTOSPI_CR_FMODE_Pos) == 3U)
    {
        return true;
    }
    if (!FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS)) return false;

    OCTOSPI1->FCR  = OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF | OCTOSPI_FCR_CSMF | OCTOSPI_FCR_CTOF;
    OCTOSPI1->TCR  = (8U << OCTOSPI_TCR_DCYC_Pos);
    OCTOSPI1->CCR  = (1U << OCTOSPI_CCR_IMODE_Pos)
                   | (1U << OCTOSPI_CCR_ADMODE_Pos)
                   | (2U << OCTOSPI_CCR_ADSIZE_Pos)
                   | (1U << OCTOSPI_CCR_DMODE_Pos);
    OCTOSPI1->IR   = 0x0BU; // Fast Read (Single-SPI)
    OCTOSPI1->ABR  = 0U;
    OCTOSPI1->WTCR = 0U;
    OCTOSPI1->WCCR = 0U;
    OCTOSPI1->WIR  = 0U;
    OCTOSPI1->WABR = 0U;

    MODIFY_REG(OCTOSPI1->CR, OCTOSPI_CR_FMODE_Msk, (3U << OCTOSPI_CR_FMODE_Pos));
    __DSB();
    __ISB();
    return true;
}

static bool FLM_ExecNoData(uint8_t cmd, bool has_addr, uint32_t addr)
{
    if (!FLM_EnsureIndirect()) return false;

    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF;
    MODIFY_REG(OCTOSPI1->CR, OCTOSPI_CR_FMODE_Msk, 0U);
    OCTOSPI1->TCR = 0U;

    uint32_t ccr = (1U << OCTOSPI_CCR_IMODE_Pos);
    if (has_addr)
    {
        ccr |= (1U << OCTOSPI_CCR_ADMODE_Pos) | (2U << OCTOSPI_CCR_ADSIZE_Pos);
    }
    OCTOSPI1->CCR = ccr;
    OCTOSPI1->IR  = cmd;
    if (has_addr)
    {
        OCTOSPI1->AR = addr;
    }

    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while (!(OCTOSPI1->SR & (OCTOSPI_SR_TCF | OCTOSPI_SR_TEF)))
    {
        if (--timeout == 0U) { FLM_RecoverAbort(); return false; }
    }
    if (OCTOSPI1->SR & OCTOSPI_SR_TEF) { FLM_RecoverAbort(); return false; }

    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF;
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

static bool FLM_Read1Line(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if (!FLM_EnsureIndirect()) return false;

    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF;
    MODIFY_REG(OCTOSPI1->CR, OCTOSPI_CR_FMODE_Msk, (1U << OCTOSPI_CR_FMODE_Pos));
    OCTOSPI1->DLR = len - 1U;
    OCTOSPI1->TCR = (8U << OCTOSPI_TCR_DCYC_Pos);
    OCTOSPI1->CCR = (1U << OCTOSPI_CCR_IMODE_Pos)
                  | (1U << OCTOSPI_CCR_ADMODE_Pos)
                  | (2U << OCTOSPI_CCR_ADSIZE_Pos)
                  | (1U << OCTOSPI_CCR_DMODE_Pos);
    OCTOSPI1->IR  = 0x0BU;
    OCTOSPI1->AR  = addr;

    uint32_t idx = 0U;
    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while (idx < len)
    {
        uint32_t sr = OCTOSPI1->SR;
        if (sr & OCTOSPI_SR_TEF) { FLM_RecoverAbort(); return false; }
        if (sr & (OCTOSPI_SR_FTF | OCTOSPI_SR_TCF))
        {
            uint32_t flevel = (sr & OCTOSPI_SR_FLEVEL_Msk) >> OCTOSPI_SR_FLEVEL_Pos;
            while (flevel > 0U && idx < len)
            {
                buf[idx++] = *(volatile uint8_t *)&OCTOSPI1->DR;
                flevel--;
            }
            timeout = FLM_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U) { FLM_RecoverAbort(); return false; }
    }

    timeout = FLM_TIMEOUT_LOOPS;
    while (!(OCTOSPI1->SR & OCTOSPI_SR_TCF))
    {
        if (--timeout == 0U) { FLM_RecoverAbort(); return false; }
    }
    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF;
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

static bool FLM_WritePage1Line(uint32_t addr, const uint8_t *data, uint32_t len)
{
    if (!FLM_EnsureIndirect()) return false;

    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF;
    MODIFY_REG(OCTOSPI1->CR, OCTOSPI_CR_FMODE_Msk, 0U);
    OCTOSPI1->DLR = len - 1U;
    OCTOSPI1->TCR = 0U;
    OCTOSPI1->CCR = (1U << OCTOSPI_CCR_IMODE_Pos)
                  | (1U << OCTOSPI_CCR_ADMODE_Pos)
                  | (2U << OCTOSPI_CCR_ADSIZE_Pos)
                  | (1U << OCTOSPI_CCR_DMODE_Pos);
    OCTOSPI1->IR  = 0x02U; // Page Program (Single-SPI)
    OCTOSPI1->AR  = addr;

    uint32_t idx = 0U;
    uint32_t timeout = FLM_TIMEOUT_LOOPS;
    while (idx < len)
    {
        uint32_t sr = OCTOSPI1->SR;
        if (sr & OCTOSPI_SR_TEF) { FLM_RecoverAbort(); return false; }
        if (sr & OCTOSPI_SR_FTF)
        {
            *(volatile uint8_t *)&OCTOSPI1->DR = data[idx++];
            timeout = FLM_TIMEOUT_LOOPS;
        }
        else if (--timeout == 0U) { FLM_RecoverAbort(); return false; }
    }

    timeout = FLM_TIMEOUT_LOOPS;
    while (!(OCTOSPI1->SR & OCTOSPI_SR_TCF))
    {
        if (--timeout == 0U) { FLM_RecoverAbort(); return false; }
    }
    OCTOSPI1->FCR = OCTOSPI_FCR_CTCF;
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

static bool FLM_WaitFlashReady(uint32_t timeout_loops)
{
    if (!FLM_EnsureIndirect()) return false;

    OCTOSPI1->FCR = OCTOSPI_FCR_CSMF | OCTOSPI_FCR_CTEF;
    MODIFY_REG(OCTOSPI1->CR,
               OCTOSPI_CR_FMODE_Msk | OCTOSPI_CR_PMM_Msk | OCTOSPI_CR_APMS_Msk,
               (2U << OCTOSPI_CR_FMODE_Pos) | OCTOSPI_CR_APMS);

    OCTOSPI1->PSMKR = 0x01U;
    OCTOSPI1->PSMAR = 0x00U;
    OCTOSPI1->PIR   = 0x20U;
    OCTOSPI1->DLR   = 0U;
    OCTOSPI1->TCR   = 0U;
    OCTOSPI1->CCR   = (1U << OCTOSPI_CCR_IMODE_Pos) | (1U << OCTOSPI_CCR_DMODE_Pos);
    OCTOSPI1->IR    = 0x05U; // Read Status Reg 1

    while (!(OCTOSPI1->SR & (OCTOSPI_SR_SMF | OCTOSPI_SR_TEF)))
    {
        if (--timeout_loops == 0U) { FLM_RecoverAbort(); return false; }
    }
    if (OCTOSPI1->SR & OCTOSPI_SR_TEF) { FLM_RecoverAbort(); return false; }

    OCTOSPI1->FCR = OCTOSPI_FCR_CSMF;
    return FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS);
}

/* ============================================================================
 * Mandatory and optional CMSIS Flash Algorithm functions
 * ============================================================================ */

#if defined FLASH_MEM || defined FLASH_OTP

int Init(unsigned long adr, unsigned long clk, unsigned long fnc)
{
    (void)adr;
    (void)clk;

    FLM_Clock_Init_HSI_32MHz();

    SET_BIT(RCC->AHB2ENR, RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN);
    (void)RCC->AHB2ENR;

    FLM_GPIO_ConfigAF(GPIOA,  3U, 3U, 2U, 0U); // CLK: PA3  AF3
    FLM_GPIO_ConfigAF(GPIOB, 10U, 9U, 2U, 1U); // NCS: PB10 AF9 (Pull-Up)
    FLM_GPIO_ConfigAF(GPIOB,  1U, 6U, 2U, 0U); // IO0: PB1  AF6 (DI)
    FLM_GPIO_ConfigAF(GPIOB,  0U, 6U, 2U, 0U); // IO1: PB0  AF6 (DO)

    MODIFY_REG(RCC->CCIPR4, RCC_CCIPR4_OCTOSPISEL, 0U);
    SET_BIT(RCC->AHB4ENR, RCC_AHB4ENR_OCTOSPI1EN);
    (void)RCC->AHB4ENR;

    if (OCTOSPI1->SR & OCTOSPI_SR_BUSY)
    {
        SET_BIT(OCTOSPI1->CR, OCTOSPI_CR_ABORT);
        if (!FLM_WaitNotBusy(FLM_TIMEOUT_LOOPS)) return 1;
    }
    CLEAR_BIT(OCTOSPI1->CR, OCTOSPI_CR_EN);

    OCTOSPI1->CR   = 0U;
    OCTOSPI1->DCR1 = (0U << OCTOSPI_DCR1_MTYP_Pos)
                   | (FLM_OSPI_DEVSIZE << OCTOSPI_DCR1_DEVSIZE_Pos)
                   | (FLM_OSPI_CSHT    << OCTOSPI_DCR1_CSHT_Pos)
                   | OCTOSPI_DCR1_DLYBYP;
    OCTOSPI1->DCR2 = (FLM_OSPI_PRESCALER << OCTOSPI_DCR2_PRESCALER_Pos);
    OCTOSPI1->DCR3 = 0U;
    OCTOSPI1->DCR4 = 0U;
    OCTOSPI1->FCR  = OCTOSPI_FCR_CTOF | OCTOSPI_FCR_CSMF | OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF;
    SET_BIT(OCTOSPI1->CR, OCTOSPI_CR_EN);

    /* fnc == 3 (Verify): immediately switch to Memory-Mapped for reading/verification */
    if (fnc == 3UL)
    {
        if (!FLM_EnsureMemoryMapped()) return 1;
    }

    return 0;
}

int UnInit(unsigned long fnc)
{
    (void)fnc;
    (void)FLM_EnsureIndirect();
    CLEAR_BIT(OCTOSPI1->CR, OCTOSPI_CR_EN);
    return 0;
}

int EraseChip(void)
{
    if (!FLM_ExecNoData(0x06U, false, 0U)) return 1; // WREN
    if (!FLM_ExecNoData(0xC7U, false, 0U)) return 1; // Chip Erase
    if (!FLM_WaitFlashReady(FLM_CHIP_ERASE_LOOPS)) return 1;
    return 0;
}

int EraseSector(unsigned long adr)
{
    if (adr < FLM_FLASH_BASE) return 1;
    uint32_t offset = (uint32_t)(adr - FLM_FLASH_BASE);
    if (offset >= FLM_FLASH_SIZE) return 1;

    if (!FLM_ExecNoData(0x06U, false, 0U)) return 1;
    if (!FLM_ExecNoData(0x20U, true, offset & ~(FLM_SECTOR_SIZE - 1UL))) return 1;
    if (!FLM_WaitFlashReady(FLM_TIMEOUT_LOOPS * 10U)) return 1;
    return 0;
}

int ProgramPage(unsigned long adr, unsigned long sz, unsigned char *buf)
{
    if (adr < FLM_FLASH_BASE || buf == (unsigned char *)0 || sz == 0UL) return 1;
    uint32_t offset = (uint32_t)(adr - FLM_FLASH_BASE);
    uint32_t len    = (uint32_t)sz;
    if (offset + len > FLM_FLASH_SIZE) return 1;

    const uint8_t *src = (const uint8_t *)buf;
    while (len > 0U)
    {
        uint32_t page_rem = FLM_PAGE_SIZE - (offset & (FLM_PAGE_SIZE - 1UL));
        uint32_t chunk    = (len < page_rem) ? len : page_rem;

        if (!FLM_ExecNoData(0x06U, false, 0U)) return 1;
        if (!FLM_WritePage1Line(offset, src, chunk)) return 1;
        if (!FLM_WaitFlashReady(FLM_TIMEOUT_LOOPS)) return 1;

        offset += chunk;
        src    += chunk;
        len    -= chunk;
    }
    return 0;
}

int BlankCheck(unsigned long adr, unsigned long sz, unsigned char pat)
{
    if (adr < FLM_FLASH_BASE) return 1;
    uint32_t offset = (uint32_t)(adr - FLM_FLASH_BASE);
    uint32_t len    = (uint32_t)sz;
    if (offset + len > FLM_FLASH_SIZE) return 1;

    uint8_t tmp[64];
    while (len > 0U)
    {
        uint32_t chunk = (len > sizeof(tmp)) ? sizeof(tmp) : len;
        if (!FLM_Read1Line(offset, tmp, chunk)) return 1;
        for (uint32_t i = 0U; i < chunk; i++)
        {
            if (tmp[i] != pat) return 1; // Not blank
        }
        offset += chunk;
        len    -= chunk;
    }
    return 0; // Blank (matched pat)
}

unsigned long Verify(unsigned long adr, unsigned long sz, unsigned char *buf)
{
    if (!FLM_EnsureMemoryMapped()) return adr;

    const volatile uint8_t *flash = (const volatile uint8_t *)adr;
    for (unsigned long i = 0UL; i < sz; i++)
    {
        if (flash[i] != buf[i])
        {
            return (adr + i);
        }
    }
    return (adr + sz);
}

#endif /* FLASH_MEM || FLASH_OTP */