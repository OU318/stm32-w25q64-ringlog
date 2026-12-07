/**
  ******************************************************************************
  * @file    w25q64.h
  * @brief   W25Q64 (8MB SPI NOR Flash) 驱动接口
  ******************************************************************************
  * 芯片参数：
  *   容量 8MB（64Mbit） | 页 256B | 扇区 4KB | 块 64KB | JEDEC ID 0xEF4017
  *
  * 使用前提：
  *   - CubeMX 已配置 SPI1 为全双工主机（8 位、Mode 0、软件 NSS）；
  *   - PA4 已配置为 GPIO 推挽输出，空闲为高电平（片选无效）；
  *   - 多任务访问时，由调用者用互斥量包住整次操作（本驱动内部不加锁）。
  *
  * 典型用法：
  *   W25Q64_Init();                         // 上电先校验 ID
  *   W25Q64_SectorErase(0x000000);          // 写之前先擦除 4KB 对齐地址
  *   W25Q64_Write(0x000000, buf, len);      // 自动按页拆分
  *   W25Q64_Read(0x000000, buf, len);       // 读任意长度
  *
  * 注意：NOR Flash 只能把 1 写成 0，写之前目标区域必须已擦除。
  ******************************************************************************
  */
#ifndef __W25Q64_H
#define __W25Q64_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "main.h"

/* SPI 句柄由 CubeMX 在 main.c 中定义：
 *   SPI_HandleTypeDef hspi1;
 * 驱动实现里直接使用这个全局句柄。 */
extern SPI_HandleTypeDef hspi1;

/* ------------------------------ 芯片参数 ------------------------------ */
#define W25Q64_JEDEC_ID        0xEF4017u               /* EF=Winbond，4017=64Mbit(8MB) */
#define W25Q64_PAGE_SIZE       256u                    /* 页编程最小/最大单元 256B */
#define W25Q64_SECTOR_SIZE     4096u                   /* 扇区擦除单元 4KB */
#define W25Q64_BLOCK_SIZE      65536u                  /* 块擦除单元 64KB */
#define W25Q64_FLASH_SIZE      (8u * 1024u * 1024u)    /* 总容量 8MB = 0x800000 */

/* ------------------------------ 片选定义 ------------------------------ */
/* 片选使用普通 GPIO 软件控制，原因：
 *   1) 一条 W25Q 指令由“命令 + 地址 + 数据”多段组成，必须共用一个 CS 周期；
 *   2) HAL 硬件 NSS 的时序不如手动控制直观、可控。
 * 如果以后改了 CS 引脚，只需要改这三行。 */
#define W25Q64_CS_GPIO_Port    GPIOA
#define W25Q64_CS_Pin          GPIO_PIN_4
#define W25Q64_CS_LOW()        HAL_GPIO_WritePin(W25Q64_CS_GPIO_Port, W25Q64_CS_Pin, GPIO_PIN_RESET)
#define W25Q64_CS_HIGH()       HAL_GPIO_WritePin(W25Q64_CS_GPIO_Port, W25Q64_CS_Pin, GPIO_PIN_SET)

/* ------------------------------ 返回状态 ------------------------------ */
typedef enum
{
  W25Q64_OK = 0,        /* 操作成功 */
  W25Q64_ERR_SPI,       /* SPI 传输失败（总线/引脚/超时） */
  W25Q64_ERR_TIMEOUT,   /* 等待 BUSY 置零超时（擦除/编程异常） */
  W25Q64_ERR_ID,        /* JEDEC ID 不是 0xEF4017（芯片未接好/型号不符） */
  W25Q64_ERR_PARAM      /* 地址越界、长度非法、未按扇区/页对齐等 */
} W25Q64_Status_t;

/* ------------------------------ 对外接口 ------------------------------ */

/**
  * @brief  初始化：等待上电、唤醒、校验 JEDEC ID、等待芯片空闲
  * @note   内部使用 HAL_Delay 约 6ms；调用前 GPIO 和 SPI1 必须已初始化。
  * @retval W25Q64_OK      芯片正常，可以开始读写
  * @retval W25Q64_ERR_ID  ID 不匹配，检查接线/供电/CS
  */
W25Q64_Status_t W25Q64_Init(void);

/**
  * @brief  读 JEDEC ID
  * @retval 24 位 ID；W25Q64 正常应为 0xEF4017
  */
uint32_t W25Q64_ReadJedecId(void);

/**
  * @brief  轮询状态寄存器 BUSY 位，等待芯片内部操作完成
  * @param  timeout_ms 最长等待毫秒数
  * @retval W25Q64_OK / W25Q64_ERR_TIMEOUT / W25Q64_ERR_SPI
  */
W25Q64_Status_t W25Q64_WaitReady(uint32_t timeout_ms);

/**
  * @brief  读任意长度数据
  * @param  addr 起始地址（0 ~ 0x7FFFFF）
  * @param  buf  接收缓冲区
  * @param  len  字节数（内部每 4KB 分块）
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / W25Q64_ERR_SPI
  */
W25Q64_Status_t W25Q64_Read(uint32_t addr, uint8_t *buf, uint32_t len);

/**
  * @brief  写任意长度数据（内部按 256B 页自动拆分）
  * @note   目标区域必须已擦除，否则写入结果不是覆盖而是按位与。
  * @param  addr 起始地址
  * @param  data 数据
  * @param  len  字节数
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / 底层错误码
  */
W25Q64_Status_t W25Q64_Write(uint32_t addr, const uint8_t *data, uint32_t len);

/**
  * @brief  页编程：一次 1~256 字节，不能跨页
  * @note   跨页会返回 W25Q64_ERR_PARAM；需要跨页请用 W25Q64_Write。
  * @param  addr 地址
  * @param  data 数据
  * @param  len  1~256
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / 底层错误码
  */
W25Q64_Status_t W25Q64_PageProgram(uint32_t addr, const uint8_t *data, uint16_t len);

/**
  * @brief  擦除 4KB 扇区
  * @note   地址必须 4KB 对齐；擦除后该区域全为 0xFF。
  * @param  addr 扇区起始地址
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / 底层错误码
  */
W25Q64_Status_t W25Q64_SectorErase(uint32_t addr);

/**
  * @brief  擦除 64KB 块
  * @note   地址必须 64KB 对齐；一次擦 16 个扇区。
  * @param  addr 块起始地址
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / 底层错误码
  */
W25Q64_Status_t W25Q64_BlockErase(uint32_t addr);

#ifdef __cplusplus
}
#endif

#endif /* __W25Q64_H */
