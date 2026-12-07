/**
  ******************************************************************************
  * @file    w25q64.c
  * @brief   W25Q64 (8MB / 64Mbit SPI NOR Flash) 轮询驱动，挂载在 SPI1 上
  ******************************************************************************
  * 硬件连接（以当前工程为例）：
  *   PA4 -> /CS   片选，低电平有效（GPIO 软件控制）
  *   PA5 -> CLK   SPI1_SCK
  *   PA6 -> DO    SPI1_MISO（模块上常标 MISO/DO）
  *   PA7 -> DI    SPI1_MOSI（模块上常标 MOSI/DI）
  *   3.3V / GND 供电，/WP 和 /HOLD 必须为高电平
  *
  * SPI 配置：主机、全双工、8 位、Mode 0（CPOL=0, CPHA=0）、MSB First、
  *           软件 NSS，当前 72MHz/8 = 9MHz（模块和杜邦线质量差时可降到 4.5MHz）。
  *
  * NOR Flash 的两条铁律：
  *   1. 写入只能把 bit 从 1 变成 0，想把 0 变回 1 必须先擦除；
  *   2. 擦除的最小单位是扇区（4KB），不是单个字节。
  *   因此本驱动要求：Write/PageProgram 的目标区域必须已经擦除过。
  *
  * 一次 SPI 事务的固定格式（所有指令都遵守）：
  *   拉低 CS -> 发送指令字节 -> [发送 24 位地址] -> [收发数据] -> 拉高 CS
  *   CS 的下降沿开始事务，上升沿结束事务；片选必须全程保持低电平。
  *
  * 本文件只做“和芯片对话”，不含任何 RTOS 代码，也不带互斥保护。
  * 多任务同时访问同一片 FLASH 时，请在上层用互斥量包住一次完整操作。
  ******************************************************************************
  */
#include "w25q64.h"

/* ============================ W25Q64 指令表 ============================ */
/* 指令都是 1 字节，紧跟 0~3 字节地址或数据，具体见每个函数的注释 */
#define W25Q64_CMD_WRITE_ENABLE   0x06u   /* 写使能：置 WEL=1，写/擦除前必须发 */
#define W25Q64_CMD_READ_STATUS1   0x05u   /* 读状态寄存器 1（bit0=BUSY） */
#define W25Q64_CMD_READ_DATA      0x03u   /* 读数据：指令 + 24 位地址 + 连续读出 */
#define W25Q64_CMD_PAGE_PROGRAM   0x02u   /* 页编程：指令 + 24 位地址 + 1~256 字节 */
#define W25Q64_CMD_SECTOR_ERASE   0x20u   /* 擦除 4KB 扇区：指令 + 24 位地址 */
#define W25Q64_CMD_BLOCK_ERASE    0xD8u   /* 擦除 64KB 块：指令 + 24 位地址 */
#define W25Q64_CMD_JEDEC_ID       0x9Fu   /* 读 JEDEC ID：返回厂商 + 型号 3 字节 */
#define W25Q64_CMD_RELEASE_PD     0xABu   /* 退出掉电模式并读设备 ID */

/* 状态寄存器 1 的 bit0 是 BUSY：1 表示芯片正在内部编程/擦除，此时除读状态外
   不接受新指令。写/擦除指令发出后必须轮询这一位直到它变 0。 */
#define W25Q64_STATUS_BUSY        0x01u

/* 各类操作的等待时间（单位 ms）
 * - SPI 单次传输：一次最多几十字节，100ms 已经非常宽裕
 * - 页编程：手册最大 3ms，取 100ms 留足余量
 * - 扇区擦除 4KB：手册典型 45ms，最大 400ms
 * - 块擦除 64KB：手册典型 150ms，最大 2000ms
 * 超时后返回错误，避免总线异常时死等 */
#define W25Q64_SPI_TIMEOUT            100u
#define W25Q64_PROGRAM_TIMEOUT        100u
#define W25Q64_SECTOR_ERASE_TIMEOUT   500u
#define W25Q64_BLOCK_ERASE_TIMEOUT    2500u

/* HAL_SPI_xxx 的 Size 参数是 uint16_t，单次读最多 65535 字节。
   这里限制每次最多读 4KB，既避开长度溢出，也让长读操作可被打断。 */
#define W25Q64_READ_CHUNK             4096u

/* ============================ 底层收发原语 ============================ */

/**
  * @brief  只发不收：把 len 字节通过 SPI 发出去
  * @note   CS 的拉低/拉高由调用者负责，因为一条 W25Q 指令通常由
  *         “指令 + 地址 + 数据”多段组成，必须共用一个 CS 低电平周期。
  *         如果在这里面开关 CS，芯片会把每一段当成一条独立指令。
  * @param  buf 待发送数据
  * @param  len 字节数（HAL 接口限制为 uint16_t）
  * @retval W25Q64_OK / W25Q64_ERR_SPI
  */
static W25Q64_Status_t W25Q64_Send(const uint8_t *buf, uint16_t len)
{
  /* 注意：HAL 的参数不是 const，这里强转只是去掉只读属性，
     函数内部只会读取 buf，不会修改内容 */
  if (HAL_SPI_Transmit(&hspi1, (uint8_t *)buf, len, W25Q64_SPI_TIMEOUT) != HAL_OK)
  {
    return W25Q64_ERR_SPI;
  }
  return W25Q64_OK;
}

/**
  * @brief  只收不发：通过 SPI 读入 len 字节
  * @note   SPI 是全双工，主机“读”时 MOSI 上会自然发出 0xFF/0x00 之类的哑字节，
  *         芯片忽略这些字节，只在 MISO 上回传数据。HAL_SPI_Receive 内部
  *         自动完成这个动作，所以这里不需要手动提供输出缓冲。
  * @param  buf 接收缓冲区
  * @param  len 字节数
  * @retval W25Q64_OK / W25Q64_ERR_SPI
  */
static W25Q64_Status_t W25Q64_Recv(uint8_t *buf, uint16_t len)
{
  if (HAL_SPI_Receive(&hspi1, buf, len, W25Q64_SPI_TIMEOUT) != HAL_OK)
  {
    return W25Q64_ERR_SPI;
  }
  return W25Q64_OK;
}

/**
  * @brief  组装“1 字节指令 + 24 位地址”的 4 字节头
  * @note   W25Q64 容量 8MB = 2^23 字节，用 24 位地址足够。
  *         地址按高字节在前（大端）发送，例如 0x001234：
  *         out[1]=0x00, out[2]=0x12, out[3]=0x34
  * @param  out  输出缓冲区，至少 4 字节
  * @param  cmd  指令码
  * @param  addr 24 位地址（0 ~ 0x7FFFFF）
  */
static void W25Q64_BuildAddrCmd(uint8_t *out, uint8_t cmd, uint32_t addr)
{
  out[0] = cmd;
  out[1] = (uint8_t)(addr >> 16);   /* A23~A16 */
  out[2] = (uint8_t)(addr >> 8);    /* A15~A8  */
  out[3] = (uint8_t)(addr);         /* A7~A0   */
}

/**
  * @brief  读状态寄存器 1
  * @note   完整事务：CS 低 -> 发 0x05 -> 收 1 字节 -> CS 高。
  *         返回值只有 bit0(BUSY) 和 bit1(WEL) 对本驱动有意义：
  *           BUSY=1：内部编程/擦除进行中
  *           WEL=1 ：写使能已置位，下一条写/擦除指令有效
  * @param  status 输出：状态寄存器原始值
  * @retval W25Q64_OK / W25Q64_ERR_SPI
  */
static W25Q64_Status_t W25Q64_ReadStatus1(uint8_t *status)
{
  uint8_t cmd = W25Q64_CMD_READ_STATUS1;
  W25Q64_Status_t st;

  W25Q64_CS_LOW();
  st = W25Q64_Send(&cmd, 1);
  if (st == W25Q64_OK)
  {
    st = W25Q64_Recv(status, 1);
  }
  W25Q64_CS_HIGH();

  return st;
}

/**
  * @brief  发送写使能指令（0x06），把 WEL 位置 1
  * @note   W25Q 的规则：每次 PageProgram / SectorErase / BlockErase 之前
  *         都必须先发一次 WREN，否则芯片会直接忽略写/擦命令。
  *         WEL 在写/擦操作完成后由芯片自动清零，所以不能“发一次管多次”。
  * @retval W25Q64_OK / W25Q64_ERR_SPI
  */
static W25Q64_Status_t W25Q64_WriteEnable(void)
{
  uint8_t cmd = W25Q64_CMD_WRITE_ENABLE;

  W25Q64_CS_LOW();
  W25Q64_Status_t st = W25Q64_Send(&cmd, 1);
  W25Q64_CS_HIGH();

  return st;
}

/* ============================== 对外接口 ============================== */

/**
  * @brief  等待芯片内部操作完成（轮询状态寄存器 BUSY 位）
  * @note   页编程和擦除都是“发出命令后芯片自己在后台干活”，
  *         期间 BUSY=1、不响应新指令。必须等 BUSY=0 才能发下一条指令。
  *         用 HAL_GetTick() 做超时，避免芯片/接线异常时死循环。
  * @param  timeout_ms 最长等待时间（毫秒）
  * @retval W25Q64_OK          芯片已空闲
  * @retval W25Q64_ERR_TIMEOUT 超时
  * @retval W25Q64_ERR_SPI     读状态失败
  */
W25Q64_Status_t W25Q64_WaitReady(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  uint8_t status;

  for (;;)
  {
    if (W25Q64_ReadStatus1(&status) != W25Q64_OK)
    {
      return W25Q64_ERR_SPI;
    }
    if ((status & W25Q64_STATUS_BUSY) == 0u)
    {
      return W25Q64_OK;   /* BUSY 清零，芯片空闲 */
    }
    if ((HAL_GetTick() - start) >= timeout_ms)
    {
      return W25Q64_ERR_TIMEOUT;
    }
  }
}

/**
  * @brief  读 JEDEC ID（厂商 + 型号）
  * @note   事务：CS 低 -> 0x9F -> 连续读 3 字节 -> CS 高。
  *         W25Q64 正常返回 0xEF4017：
  *           EF   = Winbond 厂商号
  *           4017 = 64Mbit（8MB）型号
  *         读回 0x000000 / 0xFFFFFF 通常表示 MISO 没接、CS 没拉低或芯片没供电。
  * @retval 24 位 ID（高 8 位厂商，低 16 位型号）；SPI 失败时可能返回 0
  */
uint32_t W25Q64_ReadJedecId(void)
{
  uint8_t cmd = W25Q64_CMD_JEDEC_ID;
  uint8_t id[3] = {0};

  W25Q64_CS_LOW();
  if (W25Q64_Send(&cmd, 1) == W25Q64_OK)
  {
    (void)W25Q64_Recv(id, 3);
  }
  W25Q64_CS_HIGH();

  return ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | (uint32_t)id[2];
}

/**
  * @brief  初始化：唤醒芯片、校验 ID、等待空闲
  * @note   上电流程：
  *         1) CS 默认拉高，防止上电瞬间被误当成片选；
  *         2) 等待 tPUW（W25Q64 约 5ms），期间芯片不接受指令；
  *         3) 发 0xAB 退出掉电模式（如果之前被 0xB9 掉电指令休眠）；
  *         4) 读 JEDEC ID，必须等于 0xEF4017；
  *         5) 等待 BUSY 清零。
  *         本函数内部用了 HAL_Delay，在 FreeRTOS 任务里调用会阻塞当前任务，
  *         但阻塞时间很短（约 6ms），可接受。
  * @retval W25Q64_OK / W25Q64_ERR_ID / W25Q64_ERR_SPI / W25Q64_ERR_TIMEOUT
  */
W25Q64_Status_t W25Q64_Init(void)
{
  uint8_t cmd = W25Q64_CMD_RELEASE_PD;
  uint8_t dummy;

  W25Q64_CS_HIGH();   /* 空闲时 CS 必须为高 */

  /* tPUW：上电到芯片可以接收指令需要几毫秒，手册给的是 5ms */
  HAL_Delay(5);

  /* 发 0xAB 唤醒。0xAB 后芯片会返回一个设备 ID 字节，
     这里随便读一个字节把它“冲掉”，维持事务完整 */
  W25Q64_CS_LOW();
  if (W25Q64_Send(&cmd, 1) == W25Q64_OK)
  {
    (void)W25Q64_Recv(&dummy, 1);
  }
  W25Q64_CS_HIGH();
  HAL_Delay(1);   /* 给芯片一点时间退出低功耗状态 */

  /* 用 JEDEC ID 判断“是不是真的连上了 W25Q64” */
  if (W25Q64_ReadJedecId() != W25Q64_JEDEC_ID)
  {
    return W25Q64_ERR_ID;
  }

  return W25Q64_WaitReady(100);
}

/**
  * @brief  从任意地址读任意长度数据
  * @note   事务：CS 低 -> 0x03 -> 24 位地址 -> 连续读 len 字节 -> CS 高。
  *         0x03 指令没有 dummy 周期，且 W25Q64 在 50MHz 以下都支持，
  *         当前 SPI 是 9MHz，所以直接用 0x03 即可（不需要 0x0B 快读）。
  *         HAL 的长度参数是 uint16_t，长读要分块：这里每块最多 4KB。
  * @param  addr 起始地址（0 ~ FLASH_SIZE-1）
  * @param  buf  接收缓冲区
  * @param  len  读取字节数
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / W25Q64_ERR_SPI
  */
W25Q64_Status_t W25Q64_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
  /* 参数检查：空指针、零长度、地址越界、长度超过芯片末尾 */
  if (buf == NULL || len == 0u)
  {
    return W25Q64_ERR_PARAM;
  }
  if (addr >= W25Q64_FLASH_SIZE || len > (W25Q64_FLASH_SIZE - addr))
  {
    return W25Q64_ERR_PARAM;
  }

  while (len > 0u)
  {
    /* 本次最多读 4KB，避免 HAL 的 uint16_t 长度溢出 */
    uint16_t chunk = (len > W25Q64_READ_CHUNK) ? (uint16_t)W25Q64_READ_CHUNK : (uint16_t)len;
    uint8_t hdr[4];

    W25Q64_BuildAddrCmd(hdr, W25Q64_CMD_READ_DATA, addr);

    W25Q64_CS_LOW();
    if (W25Q64_Send(hdr, 4) != W25Q64_OK || W25Q64_Recv(buf, chunk) != W25Q64_OK)
    {
      W25Q64_CS_HIGH();
      return W25Q64_ERR_SPI;
    }
    W25Q64_CS_HIGH();

    addr += chunk;
    buf  += chunk;
    len  -= chunk;
  }

  return W25Q64_OK;
}

/**
  * @brief  页编程：一次最多 256 字节，且不能跨页
  * @note   页大小 256B，页内地址 = addr & 0xFF。
  *         如果一次写入超过页尾，芯片内部会回卷到本页开头，
  *         把前面的数据覆盖掉（不是顺延到下一页），所以必须由调用者保证不跨页；
  *         需要写更多请使用 W25Q64_Write，它会自动按页拆分。
  *
  *         完整流程：WREN -> CS 低 -> 0x02 + 地址 + 数据 -> CS 高 -> 等 BUSY
  *         CS 上升沿才是真正触发芯片内部编程的时刻。
  *
  *         前提：目标区域必须已擦除（内容为 0xFF），否则写入只会把 1 变 0，
  *         结果变成“新旧数据按位与”，不是覆盖。
  * @param  addr 起始地址
  * @param  data 待写数据
  * @param  len  1 ~ 256 字节
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / W25Q64_ERR_SPI / W25Q64_ERR_TIMEOUT
  */
W25Q64_Status_t W25Q64_PageProgram(uint32_t addr, const uint8_t *data, uint16_t len)
{
  uint8_t hdr[4];

  if (data == NULL || len == 0u || len > W25Q64_PAGE_SIZE)
  {
    return W25Q64_ERR_PARAM;
  }
  if (addr >= W25Q64_FLASH_SIZE)
  {
    return W25Q64_ERR_PARAM;
  }
  /* 页内偏移 + 长度不能超过 256，否则跨页 */
  if (((addr % W25Q64_PAGE_SIZE) + len) > W25Q64_PAGE_SIZE)
  {
    return W25Q64_ERR_PARAM;   /* 跨页，请用 W25Q64_Write */
  }

  /* 第 1 步：写使能，否则后面的 0x02 会被芯片忽略 */
  if (W25Q64_WriteEnable() != W25Q64_OK)
  {
    return W25Q64_ERR_SPI;
  }

  W25Q64_BuildAddrCmd(hdr, W25Q64_CMD_PAGE_PROGRAM, addr);

  /* 第 2 步：指令 + 地址 + 数据必须在同一个 CS 低电平周期内完成 */
  W25Q64_CS_LOW();
  if (W25Q64_Send(hdr, 4) != W25Q64_OK || W25Q64_Send(data, len) != W25Q64_OK)
  {
    W25Q64_CS_HIGH();
    return W25Q64_ERR_SPI;
  }
  W25Q64_CS_HIGH();   /* 上升沿触发内部编程 */

  /* 第 3 步：等待内部编程完成（典型不到 1ms） */
  return W25Q64_WaitReady(W25Q64_PROGRAM_TIMEOUT);
}

/**
  * @brief  写任意长度数据，内部按 256 字节页自动拆分
  * @note   页边界计算公式：
  *           chunk = 256 - (addr % 256)
  *         例：addr=0x0F0，页内偏移 240，则本次最多写 16 字节，
  *         剩下的从下一页 0x100 继续。
  *         调用前目标区域必须已经擦除。
  * @param  addr 起始地址
  * @param  data 数据
  * @param  len  字节数
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / 底层错误码
  */
W25Q64_Status_t W25Q64_Write(uint32_t addr, const uint8_t *data, uint32_t len)
{
  if (data == NULL || len == 0u)
  {
    return W25Q64_ERR_PARAM;
  }
  if (addr >= W25Q64_FLASH_SIZE || len > (W25Q64_FLASH_SIZE - addr))
  {
    return W25Q64_ERR_PARAM;
  }

  while (len > 0u)
  {
    /* 本次最多写到当前页末尾 */
    uint16_t chunk = (uint16_t)(W25Q64_PAGE_SIZE - (addr % W25Q64_PAGE_SIZE));

    /* 剩余长度比“到页尾的距离”还短时，只写剩余部分 */
    if (chunk > len)
    {
      chunk = (uint16_t)len;
    }

    W25Q64_Status_t st = W25Q64_PageProgram(addr, data, chunk);
    if (st != W25Q64_OK)
    {
      return st;   /* 任意一页失败就整体返回，已写入的部分保留 */
    }

    addr += chunk;
    data += chunk;
    len  -= chunk;
  }

  return W25Q64_OK;
}

/**
  * @brief  擦除操作的公共实现（4KB 扇区 / 64KB 块）
  * @note   流程：参数检查 -> WREN -> CS 低 -> 命令+地址 -> CS 高 -> 等 BUSY。
  *         擦除后该区域全部变为 0xFF。
  *         align 参数用于检查地址是否按擦除单位对齐：
  *           - 4KB 扇区擦除要求 addr % 4096 == 0
  *           - 64KB 块擦除要求 addr % 65536 == 0
  * @param  addr       起始地址
  * @param  cmd        0x20（扇区）或 0xD8（块）
  * @param  align      擦除单位
  * @param  timeout_ms 等待时间
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / W25Q64_ERR_SPI / W25Q64_ERR_TIMEOUT
  */
static W25Q64_Status_t W25Q64_Erase(uint32_t addr, uint8_t cmd, uint32_t align, uint32_t timeout_ms)
{
  uint8_t hdr[4];

  if (addr >= W25Q64_FLASH_SIZE || (addr % align) != 0u)
  {
    return W25Q64_ERR_PARAM;
  }

  /* 擦除前同样必须先写使能 */
  if (W25Q64_WriteEnable() != W25Q64_OK)
  {
    return W25Q64_ERR_SPI;
  }

  W25Q64_BuildAddrCmd(hdr, cmd, addr);

  W25Q64_CS_LOW();
  W25Q64_Status_t st = W25Q64_Send(hdr, 4);
  W25Q64_CS_HIGH();   /* 上升沿触发内部擦除 */

  if (st != W25Q64_OK)
  {
    return st;
  }

  /* 擦除期间 BUSY=1，典型 45ms（4KB），最多 400ms；64KB 块最多 2s */
  return W25Q64_WaitReady(timeout_ms);
}

/**
  * @brief  擦除 4KB 扇区
  * @note   最小的擦除单位；日志系统按扇区轮转就是靠这个函数。
  *         擦除后整片 4096 字节变为 0xFF，期间芯片处于 BUSY。
  * @param  addr 扇区起始地址，必须 4KB 对齐
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / W25Q64_ERR_SPI / W25Q64_ERR_TIMEOUT
  */
W25Q64_Status_t W25Q64_SectorErase(uint32_t addr)
{
  return W25Q64_Erase(addr, W25Q64_CMD_SECTOR_ERASE,
                      W25Q64_SECTOR_SIZE, W25Q64_SECTOR_ERASE_TIMEOUT);
}

/**
  * @brief  擦除 64KB 块
  * @note   比扇区擦除快（单位容量），一次擦 16 个扇区。
  *         适合整片清除；日志系统不用它，因为粒度太大会丢失过多历史数据。
  * @param  addr 块起始地址，必须 64KB 对齐
  * @retval W25Q64_OK / W25Q64_ERR_PARAM / W25Q64_ERR_SPI / W25Q64_ERR_TIMEOUT
  */
W25Q64_Status_t W25Q64_BlockErase(uint32_t addr)
{
  return W25Q64_Erase(addr, W25Q64_CMD_BLOCK_ERASE,
                      W25Q64_BLOCK_SIZE, W25Q64_BLOCK_ERASE_TIMEOUT);
}
