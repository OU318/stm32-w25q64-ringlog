/**
  ******************************************************************************
  * @file    buzzer_log.c
  * @brief   蜂鸣器触发记录：W25Q64 扇区环形日志实现
  ******************************************************************************
  * 分层关系：
  *
  *   RingContralTask
  *        │ 检测到电压越过门限（关 -> 开）
  *        ▼
  *   BuzzerLog_Append()          ← 本文件：业务逻辑（环形、序号、CRC、掉电恢复）
  *        │  加锁 myMutex02
  *        ▼
  *   W25Q64_Write() / Read()    ← w25q64.c：只负责 SPI 指令时序
  *
  * 记录为什么是 16 字节：
  *   - 恰好能被 4096 整除：每个扇区 256 个槽位，地址计算就是
  *     “扇区号 × 4096 + 槽位号 × 16”，没有碎片；
  *   - magic + CRC 占 8 字节，剩下的空间够放时间戳和电压。
  *
  * 上电恢复的核心思想：
  *   扇区头里的 seq 是单调递增的，谁大谁就是“最新写的扇区”；
  *   在最新扇区里从头扫描，第一条“全 0xFF”的槽位就是下一个可写位置。
  *   掉电写坏的槽位不是 0xFF，所以会被跳过，而不会被误当成空白覆盖。
  ******************************************************************************
  */
#include <stdbool.h>
#include "buzzer_log.h"
#include "w25q64.h"
#include "cmsis_os.h"

/* ============================== 私有常量 ============================== */

/* 扇区头标识和记录标识：用来区分“有效数据”和“空白/随机数据”。
   如果上电时 FLASH 里是 0xFF（新芯片）或其它内容，magic 对不上就认为无效。 */
#define BUZZER_LOG_SECTOR_MAGIC   0x425A4C47u   /* 扇区头标识 */
#define BUZZER_LOG_RECORD_MAGIC   0x425A5245u   /* 记录标识 */

/* 一条记录（也是扇区头）占用的字节数 */
#define BUZZER_LOG_RECORD_SIZE    16u

/* 每个扇区的槽位数量：4096 / 16 = 256，其中 0 号槽位给扇区头 */
#define BUZZER_LOG_SLOTS_PER_SEC  (W25Q64_SECTOR_SIZE / BUZZER_LOG_RECORD_SIZE)

/* 记录从 1 号槽位开始；0 号槽位固定放扇区头 */
#define BUZZER_LOG_FIRST_SLOT     1u

/* 日志从 0 号扇区开始，占用连续的 64 个扇区 */
#define BUZZER_LOG_BASE_ADDR      0u

/* 地址计算宏：让下面的代码不用到处写 4096 / 16 */
#define BUZZER_LOG_SECTOR_ADDR(idx)      (BUZZER_LOG_BASE_ADDR + (idx) * W25Q64_SECTOR_SIZE)
#define BUZZER_LOG_SLOT_ADDR(idx, slot)  (BUZZER_LOG_SECTOR_ADDR(idx) + (slot) * BUZZER_LOG_RECORD_SIZE)

/* myMutex02 在 main.c 中创建（专门保护 SPI 总线/FLASH 事务）。
   注意不要和 printf 用的 myMutex01 混用：串口打印动辄 2ms，而扇区擦除
   可能需要几十毫秒，共用一把锁会让两个任务互相拖慢，也容易埋下锁顺序问题。 */
extern osMutexId_t myMutex02Handle;

/* ============================== 数据结构 ============================== */

/**
  * @brief 扇区头：每个扇区的第 0 个槽位
  * @note  seq 越大表示这个扇区越新。环形写过一圈后，物理上 0 号扇区不一定
  *        是最旧的，只能靠 seq 判断顺序。
  */
typedef struct
{
  uint32_t magic;       /* 固定为 BUZZER_LOG_SECTOR_MAGIC */
  uint32_t seq;         /* 扇区序号，从 0 开始每次换扇区 +1 */
  uint32_t crc;         /* 对 magic + seq（前 8 字节）计算 CRC32 */
  uint32_t reserved;    /* 保留，固定写 0xFFFFFFFF */
} buzzer_log_sector_hdr_t;

/**
  * @brief 一条蜂鸣器触发记录
  * @note  字段顺序和大小是刻意安排的，正好 16 字节；下面的编译期检查会
  *        阻止编译器插入 padding 导致布局变化。
  */
typedef struct
{
  uint32_t magic;         /* 固定为 BUZZER_LOG_RECORD_MAGIC */
  uint32_t tick_ms;       /* 触发时刻 HAL_GetTick()，单位 ms（上电清零） */
  uint16_t voltage_mv;    /* 触发瞬间电压（毫伏） */
  uint16_t threshold_mv;  /* 当时的门限（毫伏） */
  uint32_t crc;           /* 对前 12 字节计算 CRC32 */
} buzzer_log_record_t;

/* 编译期断言：如果 sizeof 不是 16，下面这个 typedef 的数组长度会变成 -1，
   编译直接报错。这样可以防止换编译器/改结构体后 FLASH 布局被悄悄破坏。 */
typedef char buzzer_log_record_size_check[(sizeof(buzzer_log_record_t) == BUZZER_LOG_RECORD_SIZE) ? 1 : -1];
typedef char buzzer_log_hdr_size_check[(sizeof(buzzer_log_sector_hdr_t) == BUZZER_LOG_RECORD_SIZE) ? 1 : -1];

/* 遍历时用于排序的扇区引用 */
typedef struct
{
  uint32_t idx;   /* 物理扇区号 */
  uint32_t seq;   /* 扇区头里的序号 */
} buzzer_log_sector_ref_t;

/* ============================== 私有变量 ============================== */

/* 日志当前状态，全部由 myMutex02 保护 */
static bool     s_ready;    /* 初始化成功且没有出错时才会写 */
static uint32_t s_sector;   /* 当前正在写的扇区号 */
static uint32_t s_seq;      /* 当前扇区的 seq */
static uint32_t s_slot;     /* 下一个可写的槽位（1~255，256 表示已满） */

/* Dump 排序用的静态数组：64 项 × 8 字节 = 512 字节。
   放静态区是为了不占用任务栈——三个任务栈都只有 1KB 左右。 */
static buzzer_log_sector_ref_t s_refs[BUZZER_LOG_SECTOR_COUNT];

/* ============================== 内部工具 ============================== */

/**
  * @brief  软件 CRC32（多项式 0xEDB88320，反射算法）
  * @note   没有查表，逐位计算。只在写记录、校验、上电扫描时调用，
  *         每 16 字节约 8×16 次循环，对 72MHz 来说微不足道。
  *         掉电时写了一半的数据用 CRC 很容易识别出来（概率约 2^-32）。
  * @param  data 数据首地址
  * @param  len  字节数
  * @retval CRC32 结果
  */
static uint32_t BuzzerLog_Crc32(const void *data, uint32_t len)
{
  const uint8_t *p = (const uint8_t *)data;
  uint32_t crc = 0xFFFFFFFFu;
  uint32_t i;
  uint8_t  bit;

  for (i = 0; i < len; i++)
  {
    crc ^= (uint32_t)p[i];
    for (bit = 0; bit < 8u; bit++)
    {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

/**
  * @brief  判断一个槽位是否“完全空白”
  * @note   擦除后的 NOR Flash 每个 bit 都是 1，即所有字节都是 0xFF。
  *         只有全 0xFF 的槽位才能安全地直接页编程；
  *         非 0xFF 的槽位要么是有效记录，要么是掉电写坏的残片，必须跳过。
  * @param  p 槽位首地址（16 字节）
  * @retval true 表示全 0xFF（可写）
  */
static bool BuzzerLog_SlotErased(const uint8_t *p)
{
  uint32_t i;
  for (i = 0; i < BUZZER_LOG_RECORD_SIZE; i++)
  {
    if (p[i] != 0xFFu)
    {
      return false;
    }
  }
  return true;
}

/**
  * @brief  校验扇区头是否有效
  * @note   magic 对 + CRC 对，两个条件都满足才认为这个扇区是日志系统写过的。
  *         这样上电时即使 FLASH 里有其它程序的残留数据，也不会被误认。
  */
static bool BuzzerLog_SectorHdrValid(const buzzer_log_sector_hdr_t *h)
{
  return (h->magic == BUZZER_LOG_SECTOR_MAGIC) &&
         (h->crc == BuzzerLog_Crc32(h, 8u));
}

/**
  * @brief  校验一条记录是否有效
  * @note   掉电写了一半的记录 CRC 通不过，会被 Dump 跳过。
  */
static bool BuzzerLog_RecordValid(const buzzer_log_record_t *r)
{
  return (r->magic == BUZZER_LOG_RECORD_MAGIC) &&
         (r->crc == BuzzerLog_Crc32(r, 12u));
}

/**
  * @brief  获取 SPI/FLASH 互斥量
  * @note   osWaitForever：一直等待。因为每次操作时间可控（最长是一次扇区擦除
  *         约几十毫秒），偶尔等待可以接受。
  *         myMutex02Handle 为 NULL（还没创建）时直接失败，避免空指针。
  * @retval true 获取成功
  */
static bool BuzzerLog_Lock(void)
{
  return (myMutex02Handle != NULL) &&
         (osMutexAcquire(myMutex02Handle, osWaitForever) == osOK);
}

/**
  * @brief  释放互斥量
  * @note   必须和 BuzzerLog_Lock() 成对调用，包括所有错误返回路径。
  */
static void BuzzerLog_Unlock(void)
{
  osMutexRelease(myMutex02Handle);
}

/**
  * @brief  擦除指定扇区并写入新的扇区头
  * @note   换扇区时调用，是日志里唯一会触发“4KB 擦除”的地方。
  *         顺序很重要：先擦除（整片变 0xFF），再写头。如果擦除后掉电，
  *         这个扇区没有有效头，下次上电会被重新格式化，不会破坏别的扇区。
  * @param  idx 扇区号（0 ~ 63）
  * @param  seq 新扇区的序号
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_IO
  */
static BuzzerLog_Status_t BuzzerLog_FormatSector(uint32_t idx, uint32_t seq)
{
  buzzer_log_sector_hdr_t h;

  /* 先构造头，再擦除；CRC 只覆盖 magic + seq 这 8 字节 */
  h.magic    = BUZZER_LOG_SECTOR_MAGIC;
  h.seq      = seq;
  h.crc      = BuzzerLog_Crc32(&h, 8u);
  h.reserved = 0xFFFFFFFFu;

  /* 擦除 4KB 扇区，典型 45ms */
  if (W25Q64_SectorErase(BUZZER_LOG_SECTOR_ADDR(idx)) != W25Q64_OK)
  {
    return BUZZER_LOG_ERR_IO;
  }
  /* 头占 0 号槽位，16 字节，写在刚擦干净的扇区开头 */
  if (W25Q64_Write(BUZZER_LOG_SECTOR_ADDR(idx), (const uint8_t *)&h, sizeof(h)) != W25Q64_OK)
  {
    return BUZZER_LOG_ERR_IO;
  }
  return BUZZER_LOG_OK;
}

/**
  * @brief  切换到下一个扇区（环形，写满后覆盖最旧数据）
  * @note   next = (current + 1) % 64。当 64 个扇区都写过一遍后，
  *         next 正好是最旧的那个扇区，擦掉它不会丢失“最新”的数据。
  *         只有格式化成功后才更新 RAM 里的状态，失败时保持原状态。
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_IO
  */
static BuzzerLog_Status_t BuzzerLog_AdvanceSector(void)
{
  uint32_t next = (s_sector + 1u) % BUZZER_LOG_SECTOR_COUNT;
  BuzzerLog_Status_t st = BuzzerLog_FormatSector(next, s_seq + 1u);

  if (st == BUZZER_LOG_OK)
  {
    s_sector = next;
    s_seq++;
    s_slot = BUZZER_LOG_FIRST_SLOT;   /* 新扇区的记录从 1 号槽位开始 */
  }
  return st;
}

/* ============================== 对外接口 ============================== */

/**
  * @brief  初始化日志：扫描所有扇区头，恢复写指针
  *
  * 算法步骤：
  *   1. 逐个读 64 个扇区头，选出 seq 最大的有效扇区（最“新”的扇区）；
  *   2. 如果一个有效头都没有（新芯片/全片擦除/首次使用）：
  *        擦除扇区 0，写 seq=0 的头，写指针 = 槽位 1；
  *   3. 如果有最新扇区：
  *        从槽位 1 开始逐条读，遇到第一个“全 0xFF”的槽位就停下；
  *        这个位置就是下一个可写槽位；
  *   4. 如果 255 个槽位全部被占用（没有空白）：
  *        说明该扇区写满了，切到下一个扇区（会自动擦除并写头）。
  *
  * 为什么要“遇到非 0xFF 就继续、遇到 0xFF 才停”：
  *   掉电可能把某条记录写了一半，这个槽位就不是全 0xFF，CRC 也无效。
  *   它不是空白、不能覆盖，只能跳过，从它后面继续找第一个真正空白的槽。
  *
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_IO / BUZZER_LOG_ERR_LOCK
  */
BuzzerLog_Status_t BuzzerLog_Init(void)
{
  buzzer_log_sector_hdr_t h;
  union
  {
    buzzer_log_record_t rec;
    uint8_t raw[BUZZER_LOG_RECORD_SIZE];
  } u;
  uint32_t i;
  uint32_t best = 0u;       /* 最新扇区的物理编号 */
  uint32_t best_seq = 0u;   /* 最新扇区的序号 */
  uint32_t slot;            /* 扫描用的槽位号 */
  bool found = false;       /* 是否找到至少一个有效扇区头 */

  s_ready = false;          /* 初始化完成前禁止写入 */

  /* 整个扫描过程持有 SPI 锁，防止别的任务同时访问 FLASH */
  if (!BuzzerLog_Lock())
  {
    return BUZZER_LOG_ERR_LOCK;
  }

  /* ---------- 第 1 步：遍历 64 个扇区头，找 seq 最大的 ---------- */
  for (i = 0; i < BUZZER_LOG_SECTOR_COUNT; i++)
  {
    if (W25Q64_Read(BUZZER_LOG_SECTOR_ADDR(i), (uint8_t *)&h, sizeof(h)) != W25Q64_OK)
    {
      BuzzerLog_Unlock();
      return BUZZER_LOG_ERR_IO;
    }
    if (BuzzerLog_SectorHdrValid(&h))
    {
      /* seq 是 uint32，直接比较大小在溢出回绕时会出错，
         用有符号差值 (int32_t)(a-b) > 0 才能正确处理回绕 */
      if (!found || ((int32_t)(h.seq - best_seq) > 0))
      {
        found = true;
        best = i;
        best_seq = h.seq;
      }
    }
  }

  if (!found)
  {
    /* ---------- 情况 A：全片没有有效日志，从 0 号扇区开始 ---------- */
    if (BuzzerLog_FormatSector(0u, 0u) != BUZZER_LOG_OK)
    {
      BuzzerLog_Unlock();
      return BUZZER_LOG_ERR_IO;
    }
    s_sector = 0u;
    s_seq    = 0u;
    s_slot   = BUZZER_LOG_FIRST_SLOT;
  }
  else
  {
    /* ---------- 情况 B：找到了最新扇区，定位写指针 ---------- */
    s_sector = best;
    s_seq    = best_seq;

    /* 从 1 号槽位往后读，直到遇到全 0xFF 的空白槽位。
       非 0xFF 的槽位无论是有效记录还是掉电残片，都继续往后找。 */
    for (slot = BUZZER_LOG_FIRST_SLOT; slot < BUZZER_LOG_SLOTS_PER_SEC; slot++)
    {
      if (W25Q64_Read(BUZZER_LOG_SLOT_ADDR(best, slot), u.raw, BUZZER_LOG_RECORD_SIZE) != W25Q64_OK)
      {
        BuzzerLog_Unlock();
        return BUZZER_LOG_ERR_IO;
      }
      if (BuzzerLog_SlotErased(u.raw))
      {
        break;   /* 找到空白槽位，循环结束时 slot 就是它 */
      }
    }
    s_slot = slot;   /* 可能是 1~255，也可能是 256（表示扇区满） */

    /* 槽位 256 表示 255 条记录全写满了，直接切到下一个扇区 */
    if (s_slot >= BUZZER_LOG_SLOTS_PER_SEC)
    {
      if (BuzzerLog_AdvanceSector() != BUZZER_LOG_OK)
      {
        BuzzerLog_Unlock();
        return BUZZER_LOG_ERR_IO;
      }
    }
  }

  s_ready = true;   /* 从这里开始允许 Append */
  BuzzerLog_Unlock();
  return BUZZER_LOG_OK;
}

/**
  * @brief  追加一条蜂鸣器触发记录
  *
  * 流程：
  *   1. 检查是否已初始化；
  *   2. 加锁；
  *   3. 如果当前扇区已满（s_slot == 256），先切到下一个扇区；
  *   4. 组装 16 字节记录（含 CRC），写到当前槽位；
  *   5. 成功则槽位 +1；失败则 s_ready=false，停止继续写，等待下次上电恢复。
  *
  * 为什么失败要“失败关闭”：
  *   SPI 总线出现异常时继续写只会产生更多坏数据；停止写入后，下次上电
  *   Init 会重新扫描，跳过坏槽位，从最后一个有效位置继续。
  *
  * @param  voltage_mv   触发电压
  * @param  threshold_mv 当前门限
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_NOT_READY / BUZZER_LOG_ERR_LOCK /
  *         BUZZER_LOG_ERR_IO
  */
BuzzerLog_Status_t BuzzerLog_Append(uint16_t voltage_mv, uint16_t threshold_mv)
{
  buzzer_log_record_t rec;
  BuzzerLog_Status_t st = BUZZER_LOG_OK;

  if (!s_ready)
  {
    return BUZZER_LOG_ERR_NOT_READY;
  }
  if (!BuzzerLog_Lock())
  {
    return BUZZER_LOG_ERR_LOCK;
  }

  /* 当前扇区写满：延迟到真正需要写的时候才擦除下一个扇区，
     避免上电初始化时无故做一次几十毫秒的擦除 */
  if (s_slot >= BUZZER_LOG_SLOTS_PER_SEC)
  {
    st = BuzzerLog_AdvanceSector();
  }

  if (st == BUZZER_LOG_OK)
  {
    /* 组装记录：magic 用于识别，CRC 覆盖前 12 字节（magic+时间+电压+门限） */
    rec.magic        = BUZZER_LOG_RECORD_MAGIC;
    rec.tick_ms      = HAL_GetTick();
    rec.voltage_mv   = voltage_mv;
    rec.threshold_mv = threshold_mv;
    rec.crc          = BuzzerLog_Crc32(&rec, 12u);

    /* 写到“扇区地址 + 槽位 × 16”，目标槽位必须已经擦除（全 0xFF）。
       日志是纯追加，永远不会对已写过的槽位做读-改-写。 */
    if (W25Q64_Write(BUZZER_LOG_SLOT_ADDR(s_sector, s_slot),
                     (const uint8_t *)&rec, BUZZER_LOG_RECORD_SIZE) != W25Q64_OK)
    {
      st = BUZZER_LOG_ERR_IO;
    }
    else
    {
      s_slot++;   /* 下一次写下一条 */
    }
  }

  /* 出错后停止写入，避免在不可靠的总线上越写越乱；重新上电会重新扫描恢复 */
  if (st != BUZZER_LOG_OK)
  {
    s_ready = false;
  }

  BuzzerLog_Unlock();
  return st;
}

/**
  * @brief  按时间顺序遍历所有有效记录
  *
  * 为什么需要“排序”：
  *   64 个扇区是环形使用的，物理编号 0~63 不代表时间顺序。每个扇区头里
  *   的 seq 才是真实顺序。这里先把所有有效扇区按 seq 升序排序，再依序读记录。
  *
  * 为什么用静态数组 s_refs：
  *   最多 64 项，放栈上要 512 字节；任务的栈只有 1KB 左右，放静态区更安全。
  *
  * 遍历规则：
  *   每个扇区从槽位 1 开始，遇到全 0xFF 的空白槽就结束（后面都是空白）；
  *   非空但 CRC 无效的槽位（掉电残片）跳过，继续读后面的有效记录。
  *
  * @param  visitor 每条有效记录回调一次；在持锁期间执行，不要长时间阻塞
  * @retval BUZZER_LOG_OK / BUZZER_LOG_ERR_PARAM / BUZZER_LOG_ERR_NOT_READY /
  *         BUZZER_LOG_ERR_LOCK / BUZZER_LOG_ERR_IO
  */
BuzzerLog_Status_t BuzzerLog_Dump(BuzzerLog_Visitor_t visitor)
{
  buzzer_log_sector_hdr_t h;
  union
  {
    buzzer_log_record_t rec;
    uint8_t raw[BUZZER_LOG_RECORD_SIZE];
  } u;
  buzzer_log_sector_ref_t key;
  uint32_t i;
  uint32_t n = 0u;       /* 收集到的有效扇区数量 */
  uint32_t a;
  uint32_t b;
  uint32_t slot;

  if (visitor == NULL)
  {
    return BUZZER_LOG_ERR_PARAM;
  }
  if (!s_ready)
  {
    return BUZZER_LOG_ERR_NOT_READY;
  }
  if (!BuzzerLog_Lock())
  {
    return BUZZER_LOG_ERR_LOCK;
  }

  /* ---------- 第 1 步：收集所有有效扇区（物理号 + seq） ---------- */
  for (i = 0; i < BUZZER_LOG_SECTOR_COUNT; i++)
  {
    if (W25Q64_Read(BUZZER_LOG_SECTOR_ADDR(i), (uint8_t *)&h, sizeof(h)) != W25Q64_OK)
    {
      BuzzerLog_Unlock();
      return BUZZER_LOG_ERR_IO;
    }
    if (BuzzerLog_SectorHdrValid(&h))
    {
      s_refs[n].idx = i;
      s_refs[n].seq = h.seq;
      n++;
    }
  }

  /* ---------- 第 2 步：按 seq 升序插入排序（最多 64 项，足够快） ---------- */
  for (a = 1u; a < n; a++)
  {
    key = s_refs[a];
    b = a;
    /* 同样用有符号差值比较，避免 seq 回绕时排错 */
    while ((b > 0u) && ((int32_t)(s_refs[b - 1u].seq - key.seq) > 0))
    {
      s_refs[b] = s_refs[b - 1u];
      b--;
    }
    s_refs[b] = key;
  }

  /* ---------- 第 3 步：按时间顺序逐扇区、逐槽位遍历 ---------- */
  for (a = 0u; a < n; a++)
  {
    for (slot = BUZZER_LOG_FIRST_SLOT; slot < BUZZER_LOG_SLOTS_PER_SEC; slot++)
    {
      if (W25Q64_Read(BUZZER_LOG_SLOT_ADDR(s_refs[a].idx, slot), u.raw,
                      BUZZER_LOG_RECORD_SIZE) != W25Q64_OK)
      {
        BuzzerLog_Unlock();
        return BUZZER_LOG_ERR_IO;
      }
      if (BuzzerLog_SlotErased(u.raw))
      {
        break;   /* 本扇区后续都是空白，不用再读 */
      }
      if (BuzzerLog_RecordValid(&u.rec))
      {
        /* 回调里禁止 printf/禁止获取 myMutex01，只做内存操作 */
        visitor(u.rec.tick_ms, u.rec.voltage_mv, u.rec.threshold_mv);
      }
      /* 非空但 CRC 无效 = 掉电写坏的残片，直接跳过，继续看后面的记录 */
    }
  }

  BuzzerLog_Unlock();
  return BUZZER_LOG_OK;
}
