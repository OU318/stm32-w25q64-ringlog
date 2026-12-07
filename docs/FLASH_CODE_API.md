# FLASH 代码函数说明文档

> 适用工程：`STM32_ADC`（STM32F103C8T6 + FreeRTOS + W25Q64）
> 涉及文件：`Core/Src/w25q64.c`、`Core/Inc/w25q64.h`、`Core/Src/buzzer_log.c`、`Core/Inc/buzzer_log.h`
> 外部依赖：HAL 库（SPI/GPIO/时基）、CMSIS-RTOS2 + FreeRTOS（互斥量）

---

## 1. 分层结构

```
业务层   RingContralTask（main.c）
             │ 电压越过门限（关 -> 开）
             ▼
日志层   buzzer_log.c  —— 环形扇区、seq、CRC、掉电恢复、互斥保护
             │
             ▼
驱动层   w25q64.c     —— SPI 指令时序、页编程、扇区擦除、状态轮询
             │
             ▼
硬件层   SPI1 + PA4(CS) + W25Q64
```

- **w25q64.c** 不认识“蜂鸣器”“记录”这些概念，只提供“读/写/擦/等空闲”这些通用操作。
- **buzzer_log.c** 决定数据怎么组织、怎么在掉电后恢复，不直接操作 SPI 寄存器。
- 两层之间通过 `W25Q64_Status_t` / `BuzzerLog_Status_t` 返回错误码。

---

## 2. 外部函数来源速查表

| 外部函数 | 声明位置（头文件） | 实现位置 | 用途 |
|---|---|---|---|
| `HAL_SPI_Transmit()` | `Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_spi.h` | `.../Src/stm32f1xx_hal_spi.c` | 阻塞发送 SPI 数据 |
| `HAL_SPI_Receive()` | `.../Inc/stm32f1xx_hal_spi.h` | `.../Src/stm32f1xx_hal_spi.c` | 阻塞接收 SPI 数据 |
| `HAL_GPIO_WritePin()` | `Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal_gpio.h` | `.../Src/stm32f1xx_hal_gpio.c` | 控制 PA4 片选电平 |
| `HAL_GetTick()` | `Drivers/STM32F1xx_HAL_Driver/Inc/stm32f1xx_hal.h` | `.../Src/stm32f1xx_hal.c` | 获取毫秒 tick，用于超时/时间戳 |
| `HAL_Delay()` | `.../Inc/stm32f1xx_hal.h` | `.../Src/stm32f1xx_hal.c` | 上电等待（tPUW） |
| `osMutexAcquire()` | `Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os.h` | `.../CMSIS_RTOS_V2/cmsis_os2.c`（封装 FreeRTOS `xSemaphoreTake`） | 获取 SPI 互斥量 |
| `osMutexRelease()` | `.../cmsis_os.h` | `.../cmsis_os2.c`（封装 FreeRTOS `xSemaphoreGive`） | 释放 SPI 互斥量 |
| `hspi1`（全局句柄） | `main.c` | `main.c` | CubeMX 生成的 SPI1 句柄 |

> `HAL_GetTick()` 的时基来自 SysTick（`stm32f1xx_it.c` 的 `SysTick_Handler`)，
> FreeRTOS 配置为 1000Hz，所以 1 tick = 1ms。

---

## 3. w25q64.c 函数说明

### 3.1 函数清单

| 函数 | 可见性 | 作用 | 主要调用的函数（来源） |
|---|---|---|---|
| `W25Q64_Send()` | static | 通过 SPI 发送若干字节 | `HAL_SPI_Transmit()`（HAL SPI 驱动） |
| `W25Q64_Recv()` | static | 通过 SPI 接收若干字节 | `HAL_SPI_Receive()`（HAL SPI 驱动） |
| `W25Q64_BuildAddrCmd()` | static | 组装“指令 + 24 位地址”的 4 字节头 | 无 |
| `W25Q64_ReadStatus1()` | static | 读状态寄存器 1（BUSY/WEL） | `W25Q64_Send/Recv()`（本文件）、`W25Q64_CS_LOW/HIGH`（w25q64.h） |
| `W25Q64_WriteEnable()` | static | 发送写使能指令 0x06 | `W25Q64_Send()`（本文件）、片选宏（w25q64.h） |
| `W25Q64_WaitReady()` | 公开 | 轮询 BUSY 位，等待芯片空闲 | `W25Q64_ReadStatus1()`（本文件）、`HAL_GetTick()`（HAL 基础驱动） |
| `W25Q64_ReadJedecId()` | 公开 | 读厂商+型号 ID | `W25Q64_Send/Recv()`（本文件）、片选宏 |
| `W25Q64_Init()` | 公开 | 上电延时、唤醒、ID 校验、等待空闲 | `HAL_Delay()`、`W25Q64_Send/Recv()`、`W25Q64_ReadJedecId()`、`W25Q64_WaitReady()` |
| `W25Q64_Read()` | 公开 | 读任意长度数据（内部 4KB 分块） | `W25Q64_BuildAddrCmd/Send/Recv()`（本文件）、片选宏 |
| `W25Q64_PageProgram()` | 公开 | 页编程 1~256 字节（不可跨页） | `W25Q64_WriteEnable/BuildAddrCmd/Send/WaitReady()`（本文件）、片选宏 |
| `W25Q64_Write()` | 公开 | 写任意长度，自动按页拆分 | `W25Q64_PageProgram()`（本文件） |
| `W25Q64_Erase()` | static | 4KB 扇区 / 64KB 块擦除的公共实现 | `W25Q64_WriteEnable/BuildAddrCmd/Send/WaitReady()`（本文件）、片选宏 |
| `W25Q64_SectorErase()` | 公开 | 擦除 4KB 扇区 | `W25Q64_Erase()`（本文件） |
| `W25Q64_BlockErase()` | 公开 | 擦除 64KB 块 | `W25Q64_Erase()`（本文件） |

### 3.2 关键函数详解

#### `W25Q64_Status_t W25Q64_WaitReady(uint32_t timeout_ms)`

- **作用**：页编程和擦除是芯片内部后台操作，期间 `BUSY=1` 且不接收新指令。本函数循环读状态寄存器，直到 BUSY 归零或超时。
- **参数**：`timeout_ms` 最长等待毫秒数。
- **返回**：`W25Q64_OK` / `W25Q64_ERR_TIMEOUT` / `W25Q64_ERR_SPI`。
- **调用链**：`W25Q64_ReadStatus1()` → `W25Q64_Send/Recv()` → `HAL_SPI_Transmit/Receive()`。
- **注意**：轮询期间不做延时，单次状态读取只有几微秒，72MHz 下 CPU 占用可接受；真正的扇区擦除典型 45ms。

#### `W25Q64_Status_t W25Q64_Init(void)`

- **作用**：完成芯片上电后的必要流程，通信是否正常由 JEDEC ID 判断。
- **流程**：
  1. `W25Q64_CS_HIGH()`：空闲时片选必须为高；
  2. `HAL_Delay(5)`：等待 tPUW（上电到可接收指令的时间）；
  3. 发 `0xAB` 退出掉电模式并读回一个哑字节；
  4. `W25Q64_ReadJedecId()` 必须等于 `0xEF4017`；
  5. `W25Q64_WaitReady(100)` 等芯片空闲。
- **返回**：`W25Q64_OK` / `ERR_ID` / `ERR_SPI` / `ERR_TIMEOUT`。
- **注意**：内部 `HAL_Delay` 会阻塞当前 FreeRTOS 任务约 6ms。

#### `W25Q64_Status_t W25Q64_Read(uint32_t addr, uint8_t *buf, uint32_t len)`

- **作用**：从任意地址连续读取数据。
- **本质事务**：`CS 低 → 0x03 → 3 字节地址 → 连续读 len 字节 → CS 高`。
- **调用**：`W25Q64_BuildAddrCmd()`、`W25Q64_Send()`、`W25Q64_Recv()`。
- **分块原因**：`HAL_SPI_Receive` 的 `Size` 参数是 `uint16_t`，长读会溢出；每块最多 4KB。
- **返回**：`OK` / `ERR_PARAM`（空指针、零长度、越界）/ `ERR_SPI`。

#### `W25Q64_Status_t W25Q64_PageProgram(uint32_t addr, const uint8_t *data, uint16_t len)`

- **作用**：向已擦除区域写入 1~256 字节。
- **限制**：
  - `len ≤ 256`；
  - `(addr % 256) + len ≤ 256`，否则跨页直接返回 `ERR_PARAM`（芯片跨页会回卷覆盖本页开头）；
  - 目标区域必须是擦除后的 0xFF，否则结果是按位与而不是覆盖。
- **事务**：`W25Q64_WriteEnable()` → `CS 低 → 0x02 + 地址 + 数据 → CS 高` → `W25Q64_WaitReady()`。
- **调用**：`W25Q64_WriteEnable/BuildAddrCmd/Send/WaitReady`。

#### `W25Q64_Status_t W25Q64_Write(uint32_t addr, const uint8_t *data, uint32_t len)`

- **作用**：对上层屏蔽页边界，自动拆分写入。
- **拆分公式**：`chunk = 256 - (addr % 256)`，再与剩余长度取较小值。
- **调用**：`W25Q64_PageProgram()`（本文件）。
- **注意**：任意一页失败即返回，前面已经写进去的页不会被回滚。

#### `W25Q64_Status_t W25Q64_SectorErase(uint32_t addr)` / `W25Q64_BlockErase(uint32_t addr)`

- **作用**：把目标区域擦成 0xFF。扇区 4KB，块 64KB。
- **要求**：地址必须分别按 4KB / 64KB 对齐。
- **事务**：`W25Q64_WriteEnable()` → `CS 低 → 0x20/0xD8 + 地址 → CS 高` → `W25Q64_WaitReady()`。
- **超时**：扇区 500ms（手册最大 400ms），块 2500ms（手册最大 2000ms）。
- **调用**：共同走 `W25Q64_Erase()`（本文件）。

### 3.3 w25q64.c 中的常量和宏

| 名称 | 值 | 说明 |
|---|---|---|
| `W25Q64_CMD_WRITE_ENABLE` | 0x06 | 写使能 |
| `W25Q64_CMD_READ_STATUS1` | 0x05 | 读状态寄存器 1 |
| `W25Q64_CMD_READ_DATA` | 0x03 | 读数据 |
| `W25Q64_CMD_PAGE_PROGRAM` | 0x02 | 页编程 |
| `W25Q64_CMD_SECTOR_ERASE` | 0x20 | 4KB 扇区擦除 |
| `W25Q64_CMD_BLOCK_ERASE` | 0xD8 | 64KB 块擦除 |
| `W25Q64_CMD_JEDEC_ID` | 0x9F | 读 JEDEC ID |
| `W25Q64_CMD_RELEASE_PD` | 0xAB | 退出掉电模式 |
| `W25Q64_STATUS_BUSY` | 0x01 | 状态寄存器 BUSY 位 |
| `W25Q64_SPI_TIMEOUT` | 100ms | 单次 SPI 传输超时 |
| `W25Q64_PROGRAM_TIMEOUT` | 100ms | 页编程等待超时 |
| `W25Q64_SECTOR_ERASE_TIMEOUT` | 500ms | 4KB 扇区擦除等待 |
| `W25Q64_BLOCK_ERASE_TIMEOUT` | 2500ms | 64KB 块擦除等待 |
| `W25Q64_READ_CHUNK` | 4096 | 单次读最大字节数 |

`w25q64.h` 中还有：`W25Q64_JEDEC_ID(0xEF4017)`、页/扇区/块大小、总容量、片选引脚宏、
`W25Q64_Status_t` 枚举（OK / ERR_SPI / ERR_TIMEOUT / ERR_ID / ERR_PARAM）。

---

## 4. buzzer_log.c 函数说明

### 4.1 函数清单

| 函数 | 可见性 | 作用 | 主要调用的函数（来源） |
|---|---|---|---|
| `BuzzerLog_Crc32()` | static | 软件 CRC32 计算 | 无（纯算法） |
| `BuzzerLog_SlotErased()` | static | 判断 16 字节槽位是否全 0xFF | 无 |
| `BuzzerLog_SectorHdrValid()` | static | 校验扇区头 magic + CRC | `BuzzerLog_Crc32()`（本文件） |
| `BuzzerLog_RecordValid()` | static | 校验记录 magic + CRC | `BuzzerLog_Crc32()`（本文件） |
| `BuzzerLog_Lock()` | static | 获取 `myMutex02` 互斥量 | `osMutexAcquire()`（CMSIS-RTOS2/FreeRTOS） |
| `BuzzerLog_Unlock()` | static | 释放互斥量 | `osMutexRelease()`（CMSIS-RTOS2/FreeRTOS） |
| `BuzzerLog_FormatSector()` | static | 擦除指定扇区并写入新扇区头 | `BuzzerLog_Crc32()`、`W25Q64_SectorErase()`、`W25Q64_Write()` |
| `BuzzerLog_AdvanceSector()` | static | 环形切到下一个扇区 | `BuzzerLog_FormatSector()`（本文件） |
| `BuzzerLog_Init()` | 公开 | 上电扫描扇区头，恢复写指针 | `BuzzerLog_Lock/Unlock()`、`W25Q64_Read()`、`BuzzerLog_SectorHdrValid()`、`BuzzerLog_SlotErased()`、`BuzzerLog_FormatSector()`、`BuzzerLog_AdvanceSector()` |
| `BuzzerLog_Append()` | 公开 | 追加一条触发记录 | `BuzzerLog_Lock/Unlock()`、`BuzzerLog_AdvanceSector()`、`HAL_GetTick()`、`BuzzerLog_Crc32()`、`W25Q64_Write()` |
| `BuzzerLog_Dump()` | 公开 | 按时间顺序遍历所有有效记录 | `BuzzerLog_Lock/Unlock()`、`W25Q64_Read()`、`BuzzerLog_SectorHdrValid()`、`BuzzerLog_SlotErased()`、`BuzzerLog_RecordValid()`、用户 `visitor` 回调 |

### 4.2 关键函数详解

#### `BuzzerLog_Status_t BuzzerLog_Init(void)`

- **作用**：上电时恢复日志状态，后续 Append 才知道该写到哪里。
- **算法**：
  1. 读 64 个扇区头，取 `seq` 最大的有效扇区作为“最新扇区”；
  2. 一个有效头都没有 → `FormatSector(0, 0)`，从 0 号扇区槽位 1 开始；
  3. 有最新扇区 → 从槽位 1 开始扫描，遇到第一个全 0xFF 的槽位停下，
     它就是下一个可写位置；
  4. 255 个槽位全满 → 调 `AdvanceSector()` 切到下一扇区。
- **为什么跳过非 0xFF 槽位**：掉电写了一半的槽位不能覆盖（NOR 无法 0→1），
  只能跳过，从后面的空白槽继续。
- **调用来源**：`osMutexAcquire()`（CMSIS-RTOS2）、`W25Q64_Read()`（w25q64.c）、
  `BuzzerLog_*` 内部函数（本文件）。
- **返回**：`BUZZER_LOG_OK` / `ERR_IO` / `ERR_LOCK`。

#### `BuzzerLog_Status_t BuzzerLog_Append(uint16_t voltage_mv, uint16_t threshold_mv)`

- **作用**：记录一次“蜂鸣器由关变开”的事件。
- **流程**：
  1. 未就绪直接返回 `ERR_NOT_READY`；
  2. `BuzzerLog_Lock()` 获取 SPI 互斥量；
  3. 如果 `s_slot >= 256`，先 `AdvanceSector()`；
  4. 填记录：magic、`HAL_GetTick()`、电压、门限、CRC32；
  5. `W25Q64_Write()` 写到 `扇区号×4096 + 槽位×16`；
  6. 成功 `s_slot++`；任何失败 `s_ready = false`（失败关闭）。
- **调用来源**：`osMutexAcquire/Release()`、`HAL_GetTick()`（HAL）、
  `W25Q64_Write()`（w25q64.c）、`BuzzerLog_Crc32()`/`BuzzerLog_AdvanceSector()`（本文件）。
- **注意**：只在边沿调用一次，持续超压不会刷记录。

#### `BuzzerLog_Status_t BuzzerLog_Dump(BuzzerLog_Visitor_t visitor)`

- **作用**：按真实写入顺序遍历所有有效记录，交给回调处理。
- **流程**：
  1. 收集所有有效扇区头（物理号 + seq）；
  2. 按 seq 升序插入排序（最多 64 项，使用静态数组 `s_refs`，不占任务栈）；
  3. 逐扇区、逐槽位读取：全 0xFF 停止本扇区；CRC 无效的残片跳过；
     有效记录调用 `visitor(tick_ms, voltage_mv, threshold_mv)`。
- **调用来源**：`W25Q64_Read()`（w25q64.c）、`osMutexAcquire/Release()`、用户回调。
- **注意**：回调在持有 SPI 互斥量期间执行，不要在回调里做长时间阻塞操作。
- **返回**：`OK` / `ERR_PARAM`（visitor 为空）/ `ERR_NOT_READY` / `ERR_LOCK` / `ERR_IO`。

#### `static BuzzerLog_Status_t BuzzerLog_FormatSector(uint32_t idx, uint32_t seq)`

- **作用**：把指定扇区擦成空白并写入新的扇区头（magic + seq + CRC）。
- **调用来源**：`W25Q64_SectorErase()`、`W25Q64_Write()`（w25q64.c）、`BuzzerLog_Crc32()`（本文件）。
- **掉电分析**：若擦除后、写头前掉电，扇区头无效，下次 Init 会重新选中它并重新格式化，不影响其他扇区。

#### `static BuzzerLog_Status_t BuzzerLog_AdvanceSector(void)`

- **作用**：`next = (当前 + 1) % 64`，擦除并格式化下一个扇区，然后更新 `s_sector/s_seq/s_slot`。
- **调用来源**：`BuzzerLog_FormatSector()`（本文件）。
- **环形语义**：64 个扇区写完后，下一个正好是最旧的扇区，擦除它等于丢弃最旧记录。

### 4.3 buzzer_log.c 中的常量和数据结构

| 名称 | 值 | 说明 |
|---|---|---|
| `BUZZER_LOG_SECTOR_MAGIC` | 0x425A4C47 | 扇区头标识 |
| `BUZZER_LOG_RECORD_MAGIC` | 0x425A5245 | 记录标识 |
| `BUZZER_LOG_RECORD_SIZE` | 16 | 一条记录 / 一个头的字节数 |
| `BUZZER_LOG_SLOTS_PER_SEC` | 256 | 每扇区槽位数（4096/16） |
| `BUZZER_LOG_FIRST_SLOT` | 1 | 记录从 1 号槽开始，0 号放扇区头 |
| `BUZZER_LOG_BASE_ADDR` | 0 | 日志起始地址 |
| `BUZZER_LOG_SECTOR_ADDR(idx)` | idx×4096 | 扇区地址宏 |
| `BUZZER_LOG_SLOT_ADDR(idx, slot)` | 扇区地址 + slot×16 | 槽位地址宏 |

数据结构：

| 结构体 | 大小 | 字段说明 |
|---|---|---|
| `buzzer_log_sector_hdr_t` | 16B | magic、seq、crc、reserved（0xFFFFFFFF） |
| `buzzer_log_record_t` | 16B | magic、tick_ms、voltage_mv、threshold_mv、crc |
| `buzzer_log_sector_ref_t` | 8B | Dump 排序用的 {物理扇区号, seq} |

> `buzzer_log.c` 里用 `typedef char ...[(sizeof(...) == 16) ? 1 : -1];` 做了编译期断言，
> 如果结构体被编译器加 padding 导致不是 16 字节，会直接编译失败。

`buzzer_log.h` 中：`BUZZER_LOG_SECTOR_COUNT = 64`、`BUZZER_LOG_CAPACITY = 16320`、
`BuzzerLog_Status_t` 枚举、`BuzzerLog_Visitor_t` 回调类型。

---

## 5. 调用关系图

```
RingContralTask (main.c)
 ├─ BuzzerLog_Init()
 │    ├─ BuzzerLog_Lock() → osMutexAcquire() [CMSIS-RTOS2]
 │    ├─ W25Q64_Read()
 │    │    ├─ W25Q64_BuildAddrCmd()
 │    │    ├─ W25Q64_Send()  → HAL_SPI_Transmit() [HAL]
 │    │    └─ W25Q64_Recv()  → HAL_SPI_Receive()  [HAL]
 │    ├─ BuzzerLog_SectorHdrValid() → BuzzerLog_Crc32()
 │    ├─ BuzzerLog_SlotErased()
 │    ├─ BuzzerLog_FormatSector()
 │    │    ├─ BuzzerLog_Crc32()
 │    │    ├─ W25Q64_SectorErase()
 │    │    │    └─ W25Q64_Erase()
 │    │    │         ├─ W25Q64_WriteEnable()
 │    │    │         ├─ W25Q64_BuildAddrCmd()
 │    │    │         ├─ W25Q64_Send()
 │    │    │         └─ W25Q64_WaitReady()
 │    │    │              ├─ W25Q64_ReadStatus1() → W25Q64_Send/Recv()
 │    │    │              └─ HAL_GetTick() [HAL]
 │    │    └─ W25Q64_Write() → W25Q64_PageProgram()
 │    └─ BuzzerLog_Unlock() → osMutexRelease()
 │
 ├─ BuzzerLog_Append()  （电压由低变高时）
 │    ├─ BuzzerLog_Lock()
 │    ├─ BuzzerLog_AdvanceSector() → BuzzerLog_FormatSector()
 │    ├─ HAL_GetTick() [HAL]
 │    ├─ BuzzerLog_Crc32()
 │    ├─ W25Q64_Write() → W25Q64_PageProgram() → ... 
 │    └─ BuzzerLog_Unlock()
 │
 └─ BuzzerLog_Dump()  （需要读取历史时调用）
      ├─ BuzzerLog_Lock()
      ├─ W25Q64_Read() × N
      ├─ BuzzerLog_SectorHdrValid / SlotErased / RecordValid
      ├─ visitor(...)  用户回调
      └─ BuzzerLog_Unlock()
```

片选宏 `W25Q64_CS_LOW/HIGH()` 定义在 `w25q64.h`，展开后调用
`HAL_GPIO_WritePin()`（`stm32f1xx_hal_gpio.c`）。

---

## 6. 使用顺序与注意事项

1. **初始化顺序**
   `HAL_Init → 时钟 → MX_GPIO_Init → MX_SPI1_Init → W25Q64_Init`
   （GPIO 必须先于 SPI，保证 CS 上电为高）。

2. **任务中初始化日志**
   在 FreeRTOS 调度器启动后的任务里调用 `BuzzerLog_Init()`，因为它要获取互斥量。

3. **写入时机**
   只在蜂鸣器“关→开”的瞬间调用 `BuzzerLog_Append()`，不要在持续超压时循环调用。

4. **并发**
   - w25q64.c 本身不加锁；
   - buzzer_log.c 的每个公开接口内部都用 `myMutex02` 包住完整操作；
   - 不要和 printf 的 `myMutex01` 混用，避免长时间持锁和锁顺序问题。

5. **写前必须擦除**
   `W25Q64_Write()` 不做擦除，也不做读-改-写；只能写已擦除区域。
   日志层通过“顺序追加 + 换扇区才擦除”保证这一点。

6. **错误处理**
   - 驱动层：任何 SPI/超时错误都会向上返回；
   - 日志层：`BuzzerLog_Append()` 失败后 `s_ready = false`，停止写入直到重新上电恢复。
