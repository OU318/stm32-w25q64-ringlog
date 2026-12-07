/**
  ******************************************************************************
  * @file    buzzer_log.h
  * @brief   蜂鸣器触发记录：基于 W25Q64 的扇区环形日志
  ******************************************************************************
  * 为什么不用“从 0 地址一直往后写”的简单方案？
  *   NOR Flash 写之前必须擦除，而擦除最小单位是 4KB 扇区。如果每次都擦同一块，
  *   寿命消耗快、而且一次擦除要几十毫秒。所以做成“追加 + 环形轮转”：
  *   顺序写满一个扇区，再擦下一个扇区继续写，64 个扇区写完后回到开头覆盖最旧数据。
  *
  * FLASH 布局（占用 W25Q64 前 64 个扇区 = 256KB）：
  *
  *   扇区 0        扇区 1                ...            扇区 63
  *   ┌──────────┐  ┌──────────┐                        ┌──────────┐
  *   │ 扇区头16B │  │ 扇区头16B │                        │ 扇区头16B │
  *   │ 记录 #1   │  │ 记录 #1   │                        │ 记录 #1   │
  *   │ 记录 #2   │  │ 记录 #2   │                        │ 记录 #2   │
  *   │   ...    │  │   ...    │                        │   ...    │
  *   │ 记录 #255 │  │ 记录 #255 │                        │ 记录 #255 │
  *   └──────────┘  └──────────┘                        └──────────┘
  *        每个扇区 = 16B 头 + 255 条 16B 记录 = 4096B
  *        总容量 = 64 × 255 = 16320 条记录
  *
  * 掉电安全：
  *   - 每条记录带 magic + CRC32，写了一半的记录会被识别为无效并跳过；
  *   - 扇区头带递增序号 seq，上电扫描可以判断哪个扇区最新；
  *   - 最坏情况只丢“正在写的那条记录”或“被环形覆盖的最旧扇区”，
  *     不会整片日志报废。
  *
  * 与 RTOS 的关系：
  *   本模块内部用 myMutex02 保护每次完整的 SPI 操作（Init/Append/Dump），
  *   所以可以安全地被多个任务调用；但不要在持有其他锁时长时间占用它。
  ******************************************************************************
  */
#ifndef __BUZZER_LOG_H
#define __BUZZER_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 使用的扇区数量。64 个扇区 = 256KB，足够记录 16320 次触发。
 * 如果要调整容量，改这里即可；不要超过 W25Q64 的 2048 个扇区。 */
#define BUZZER_LOG_SECTOR_COUNT   64u

/* 理论最大记录条数：每个扇区 256 个槽位，1 个给扇区头，剩 255 条记录 */
#define BUZZER_LOG_CAPACITY       (BUZZER_LOG_SECTOR_COUNT * 255u)

/* 返回状态 */
typedef enum
{
  BUZZER_LOG_OK = 0,        /* 成功 */
  BUZZER_LOG_ERR_IO,        /* FLASH 读写/擦除失败 */
  BUZZER_LOG_ERR_NOT_READY, /* 未初始化，或之前出错已停止写入 */
  BUZZER_LOG_ERR_LOCK,      /* 获取 myMutex02 失败 */
  BUZZER_LOG_ERR_PARAM      /* 参数非法（例如 visitor 为 NULL） */
} BuzzerLog_Status_t;

/**
  * @brief 遍历回调：按时间顺序逐条上报历史记录
  * @param tick_ms      触发时刻，来自 HAL_GetTick()，单位 ms。
  *                     注意它从上电开始计数，掉电清零，不是真实世界时间。
  * @param voltage_mv   触发瞬间的电压（毫伏）
  * @param threshold_mv 当时的蜂鸣器门限（毫伏）
  * @note  回调在“持有 SPI 互斥量”期间执行，不要在里面长时间阻塞或调用会
  *        反过来访问 FLASH 的函数。
  */
typedef void (*BuzzerLog_Visitor_t)(uint32_t tick_ms, uint16_t voltage_mv, uint16_t threshold_mv);

/**
  * @brief  初始化日志：扫描 FLASH、定位写指针
  * @note   必须在 FreeRTOS 调度器启动之后、在任务里调用（因为要用互斥量）。
  *         第一次上电会自动格式化扇区 0；之后每次上电都会恢复上次的写位置。
  *         初始化失败不会影响蜂鸣器功能，只是不记录。
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_IO / BUZZER_LOG_ERR_LOCK
  */
BuzzerLog_Status_t BuzzerLog_Init(void);

/**
  * @brief  追加一条触发记录
  * @note   应该在蜂鸣器“由关变开”的瞬间调用一次，避免持续超压时刷爆日志。
  *         当前扇区写满后会自动擦除下一个扇区并写新的扇区头。
  * @param  voltage_mv   触发时的电压
  * @param  threshold_mv 当前门限
  * @retval BUZZER_LOG_OK / 错误码
  */
BuzzerLog_Status_t BuzzerLog_Append(uint16_t voltage_mv, uint16_t threshold_mv);

/**
  * @brief  按时间顺序遍历所有有效记录
  * @note   内部按扇区序号排序，跳过掉电写坏/未使用的槽位。
  *         记录数量很大时（最多 16320 条）遍历会持续较久，期间一直持有
  *         SPI 互斥量，建议只在需要时调用，或在回调里限制打印数量。
  * @param  visitor 每条有效记录调用一次，不能为 NULL
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_IO / BUZZER_LOG_ERR_NOT_READY /
  *         BUZZER_LOG_ERR_LOCK / BUZZER_LOG_ERR_PARAM
  */
BuzzerLog_Status_t BuzzerLog_Dump(BuzzerLog_Visitor_t visitor);

#ifdef __cplusplus
}
#endif

#endif /* __BUZZER_LOG_H */
