/**
 ******************************************************************************
 * @file    crc32.h
 * @brief   整片固件 CRC32(与 Python zlib.crc32 完全一致) —— 三路共用
 *
 *  ---------------------------------------------------------------------------
 *  为什么提升成公共函数(需求 R4)
 *  ---------------------------------------------------------------------------
 *  原来 can_ota.c 有一份 static 的 CanOta_Crc32_Update / CanOta_Crc32_Image,
 *  wifi_ota.c 又抄了一份 WifiOta_Crc32_*。串口路要加整片校验时,
 *  如果再抄第三份, 将来"三路判据不一致"的 bug 会极难查。
 *  这里统一成 Ota_Crc32_*: 多项式 0xEDB88320(反射), 初值 0xFFFFFFFF, 末尾取反,
 *  与 zlib.crc32 逐位一致。
 *
 *  ★ 只能对"固件真实长度 size"计算, 不能算到 1 KB 对齐后的填充区,
 *    否则与上位机算出来的值必然不同(见需求 R3 尾部写入说明)。
 ******************************************************************************
 */

#ifndef _CRC32_H
#define _CRC32_H

#include "stm32f4xx.h"

/**
 * @brief  增量更新 CRC 寄存器(初值 0xFFFFFFFF), 不取反
 * @param  crc : 上一段的结果(首段传 0xFFFFFFFF)
 * @param  data: 数据
 * @param  len : 字节数
 * @return 更新后的寄存器值(全部喂完后由 Ota_Crc32_Image 统一取反)
 * @note   分块喂是必需的: 外部 Flash 不能被 CPU 直接寻址, 只能分段读回
 */
uint32_t Ota_Crc32_Update(uint32_t crc, const uint8_t *data, uint32_t len);

/**
 * @brief  计算一片固件的 CRC32
 * @param  base    : 起始地址(内部为 0x0800xxxx, 外部为 W25Q 偏移)
 * @param  size    : 固件真实字节数
 * @param  from_ext: 0=内部 Flash 直接寻址, 1=外部 Flash 分块读回
 * @return 与 zlib.crc32 一致的结果
 */
uint32_t Ota_Crc32_Image(uint32_t base, uint32_t size, uint8_t from_ext);

#endif /* _CRC32_H */
