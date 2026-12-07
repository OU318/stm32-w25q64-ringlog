# stm32-w25q64-ringlog

基于 W25Q64 SPI NOR Flash 的嵌入式环形日志系统，支持掉电恢复、CRC 校验、自动扇区轮转。适用于 STM32 + HAL + FreeRTOS 环境。

## 特性

- **环形写入**：64 个扇区（256KB）轮转使用，写满后自动覆盖最旧数据，无需手动管理空间
- **掉电安全**：每条记录带 magic + CRC32，掉电写坏的记录会被自动识别并跳过，不会破坏后续数据
- **上电恢复**：通过扇区头的递增序号（seq）自动定位写指针，断电重启后无缝续写
- **分层设计**：驱动层（w25q64）只管 SPI 时序，日志层（buzzer_log）管数据组织，职责清晰
- **RTOS 友好**：内置互斥量保护，多任务安全调用
- **容量**：最多 16320 条 16 字节记录

## 硬件要求

| 项目 | 说明 |
|------|------|
| MCU | STM32F1 系列（其他系列需适配 HAL） |
| Flash | W25Q64（8MB / 64Mbit SPI NOR Flash） |
| 接口 | SPI1（Mode 0, 全双工, 软件 NSS） |
| 片选 | PA4（GPIO 推挽输出，可修改） |

### 接线

```
PA4  -> /CS   片选（低电平有效）
PA5  -> CLK   SPI1_SCK
PA6  -> DO    SPI1_MISO
PA7  -> DI    SPI1_MOSI
3.3V -> VCC
GND  -> GND
```

## 快速开始

### 1. CubeMX 配置

- 启用 SPI1：全双工主机、8 位、Mode 0（CPOL=0, CPHA=0）、MSB First、软件 NSS
- 配置 PA4 为 GPIO 推挽输出，默认高电平
- 启用 FreeRTOS（CMSIS-RTOS2）

### 2. 添加文件

将 `src/` 和 `inc/` 目录下的 4 个文件加入你的 Keil/GCC 工程：

```
src/w25q64.c
src/buzzer_log.c
inc/w25q64.h
inc/buzzer_log.h
```

### 3. 创建互斥量

在 FreeRTOS 任务中创建用于保护 SPI 总线的互斥量：

```c
osMutexId_t myMutex02Handle;

void MX_FREERTOS_Init(void) {
    myMutex02Handle = osMutexNew(NULL);
}
```

### 4. 使用

```c
#include "buzzer_log.h"

// 初始化（在 FreeRTOS 任务里调用）
BuzzerLog_Init();

// 记录一条事件（例如电压越过门限）
BuzzerLog_Append(3300, 3000);  // 电压 3300mV，门限 3000mV

// 读取全部历史记录
void on_record(uint32_t tick_ms, uint16_t voltage_mv, uint16_t threshold_mv) {
    printf("[%lu ms] V=%umV, TH=%umV\n", tick_ms, voltage_mv, threshold_mv);
}
BuzzerLog_Dump(on_record);
```

## API 说明

### w25q64.h — Flash 驱动

| 函数 | 说明 |
|------|------|
| `W25Q64_Init()` | 初始化：唤醒芯片、校验 JEDEC ID |
| `W25Q64_Read(addr, buf, len)` | 读任意长度数据 |
| `W25Q64_Write(addr, data, len)` | 写任意长度（自动按页拆分） |
| `W25Q64_SectorErase(addr)` | 擦除 4KB 扇区（地址需 4KB 对齐） |
| `W25Q64_BlockErase(addr)` | 擦除 64KB 块（地址需 64KB 对齐） |
| `W25Q64_ReadJedecId()` | 读芯片 ID（应返回 0xEF4017） |

### buzzer_log.h — 环形日志

| 函数 | 说明 |
|------|------|
| `BuzzerLog_Init()` | 初始化日志，恢复写指针 |
| `BuzzerLog_Append(v, th)` | 追加一条记录 |
| `BuzzerLog_Dump(visitor)` | 按时间顺序遍历所有记录 |

## 设计原理

### FLASH 布局

```
扇区 0        扇区 1       ...      扇区 63
┌──────────┐  ┌──────────┐         ┌──────────┐
│ 扇区头16B │  │ 扇区头16B │         │ 扇区头16B │
│ 记录 #1   │  │ 记录 #1   │         │ 记录 #1   │
│ 记录 #2   │  │ 记录 #2   │         │ 记录 #2   │
│   ...    │  │   ...    │   ...   │   ...    │
│ 记录 #255 │  │ 记录 #255 │         │ 记录 #255 │
└──────────┘  └──────────┘         └──────────┘
```

### 掉电恢复

1. 上电扫描 64 个扇区头，取 seq 最大的为"最新扇区"
2. 在最新扇区里找到第一个全 0xFF 的槽位 → 下一个可写位置
3. 掉电写坏的槽位（非 0xFF 且 CRC 无效）会被跳过

### 为什么用环形而不是顺序写？

NOR Flash 写前必须擦除，擦除最小单位是 4KB。如果反复擦同一块，寿命消耗快且一次擦除要几十毫秒。环形方案：顺序写满一个扇区再擦下一个，磨损均匀，写入延迟低。

## 文件结构

```
stm32-w25q64-ringlog/
├── src/
│   ├── w25q64.c          # W25Q64 SPI 驱动
│   └── buzzer_log.c      # 环形日志系统
├── inc/
│   ├── w25q64.h          # 驱动接口
│   └── buzzer_log.h      # 日志接口
├── docs/
│   └── FLASH_CODE_API.md # 详细设计文档
├── README.md
└── LICENSE
```

## 注意事项

- **写前必须擦除**：`W25Q64_Write()` 不做擦除，目标区域必须是 0xFF
- **互斥量**：多任务访问时必须用互斥量包住完整操作（本库内部已处理）
- **回调限制**：`BuzzerLog_Dump()` 的回调在持锁期间执行，不要长时间阻塞
- **SPI 速率**：当前配置 9MHz，杜邦线质量差时可降到 4.5MHz

## License

**仅供个人学习使用，禁止商用。** 详见 [LICENSE](LICENSE)。
