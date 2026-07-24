/**
 * @file flash_id.cpp
 * @brief Flash 设备 ID 读/写 — 直接寄存器地址
 */

#include "flash_id.h"
#include "ti_msp_dl_config.h"

/* FLASHCTL 寄存器绝对地址 (base=0x400CD000) */
#define FCTL_STAT      (*(volatile uint32_t *)(FLASHCTL_BASE + 0x10U))
#define FCTL_CMDADDR   (*(volatile uint32_t *)(FLASHCTL_BASE + 0x20U))
#define FCTL_CMDTYPE   (*(volatile uint32_t *)(FLASHCTL_BASE + 0x24U))
#define FCTL_CMDEXEC   (*(volatile uint32_t *)(FLASHCTL_BASE + 0x28U))
#define FCTL_CMDDATA0  (*(volatile uint32_t *)(FLASHCTL_BASE + 0x30U))
#define FCTL_CMDDATA1  (*(volatile uint32_t *)(FLASHCTL_BASE + 0x34U))
#define FCTL_PROTSTART (*(volatile uint32_t *)(FLASHCTL_BASE + 0x100U))
#define FCTL_PROTEND   (*(volatile uint32_t *)(FLASHCTL_BASE + 0x104U))
#define FCTL_PROTCLR   (*(volatile uint32_t *)(FLASHCTL_BASE + 0x10CU))

static void fctl_wait(void)
{
    while ((FCTL_STAT & 0x02U) == 0) { }
    FCTL_STAT |= 0x01U;
}

uint8_t flash_read_id(void)
{
    return *(volatile uint8_t *)FLASH_ID_ADDR;
}

void flash_write_id(uint8_t id)
{
    __disable_irq();

    uint32_t sec = FLASH_ID_ADDR >> 10;

    /* 解除保护 → 擦除 → 编程 → 恢复保护 */
    FCTL_PROTSTART = sec;  FCTL_PROTEND = sec;  FCTL_PROTCLR = 1;

    FCTL_CMDADDR = FLASH_ID_ADDR;
    FCTL_CMDTYPE = (0x02U << 16);
    FCTL_CMDEXEC = 1;
    fctl_wait();

    uint32_t addr = FLASH_ID_ADDR & ~7U;
    uint8_t  buf[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
    buf[FLASH_ID_ADDR - addr] = id;

    FCTL_CMDADDR  = addr;
    FCTL_CMDDATA0 = *(uint32_t *)&buf[0];
    FCTL_CMDDATA1 = *(uint32_t *)&buf[4];
    FCTL_CMDTYPE  = (0x01U << 16) | 1U;
    FCTL_CMDEXEC  = 1;
    fctl_wait();

    FCTL_PROTSTART = sec;  FCTL_PROTEND = sec;  FCTL_PROTCLR = 2;

    __enable_irq();
}
