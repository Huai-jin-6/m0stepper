/**
 * @file flash_id.h
 * @brief 设备 ID Flash 持久化 — 读/写单字节（Flash 末尾 1KB）
 *
 * Flash 地址: 0x0001FC00 (Sector 127, 1KB, 超出程序不会踩)
 * 空值 0xFF 表示未写过
 */

#ifndef __FLASH_ID_H__
#define __FLASH_ID_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLASH_ID_ADDR   0x0001FC00U    /* Flash 末尾 */
#define FLASH_ID_EMPTY  0xFFU          /* 擦除态 = 未写过 */

uint8_t flash_read_id(void);                        /* 读 ID */
void    flash_write_id(uint8_t id);                 /* 擦扇区 + 写 ID */

#ifdef __cplusplus
}
#endif

#endif
