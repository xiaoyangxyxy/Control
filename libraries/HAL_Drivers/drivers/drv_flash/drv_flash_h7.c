/*
 * STM32H7 内部 Flash FAL 驱动（支持 2MB, Bank0 + Bank1）
 */

#include <rtconfig.h>
#include <rtdef.h>

#ifdef BSP_USING_ON_CHIP_FLASH
#include "drv_config.h"
#include "drv_flash.h"
#include <board.h>

#if defined(RT_USING_FAL)
#include "fal.h"
#endif

#define LOG_TAG "drv.flash"
#include <drv_log.h>

/* 内部 Flash 基本参数 */
#define STM32_FLASH_START_ADDRESS   0x08000000
#define STM32_FLASH_TOTAL_SIZE      (2 * 1024 * 1024) /* 2MB */
// STM32H7 单次写 32 字节
#define FLASHWORD_SIZE 32
#define FLASH_PAGE_SIZE   (8 * 1024U)
// #define FLASH_SECTOR_SIZE           (128 * 1024)      /* 扇区大小128KB */
// #define FLASH_BANK2_BASE            0x08100000        /* Bank1 起始地址 */

/* -----------------------------------
 * 1️⃣ Flash 基础读写擦除函数
 * ----------------------------------- */

/* 读取 Flash */
int stm32_flash_read(rt_uint32_t addr, rt_uint8_t *buf, size_t size)
{
    if ((addr + size - 1) > (STM32_FLASH_START_ADDRESS + STM32_FLASH_TOTAL_SIZE - 1))
    {
        LOG_E("read outrange flash! addr=0x%08X", addr);
        return -RT_ERROR;
    }

    for (size_t i = 0; i < size; i++, buf++, addr++)
    {
        *buf = *(uint8_t *)addr;
    }

    return size;
}
__attribute__((aligned(32))) static uint8_t flash_word_buf[FLASHWORD_SIZE];
static uint8_t page_buf[FLASH_PAGE_SIZE];  // 用于存整页数据
int stm32_flash_write(rt_uint32_t addr, const rt_uint8_t *buf, size_t size)
{
    if ((addr < STM32_FLASH_START_ADDRESS) ||
        (addr + size - 1 > STM32_FLASH_START_ADDRESS + STM32_FLASH_TOTAL_SIZE - 1))
    {
        LOG_E("write outrange flash! addr=0x%08X", addr);
        return -RT_EINVAL;
    }
    if (size < 1)
        return -RT_EINVAL;

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGSERR);

    size_t offset = 0;

    while (offset < size)
    {
        uint32_t page_addr = (addr + offset) & ~(FLASH_PAGE_SIZE - 1);
        size_t page_offset = (addr + offset) - page_addr;

        // 计算当前页剩余可写字节数
        size_t page_write_size = FLASH_PAGE_SIZE - page_offset;
        if (page_write_size > (size - offset))
            page_write_size = size - offset;

        // 1️⃣ 先读取整页数据到缓冲区
        rt_memcpy(page_buf, (uint8_t *)page_addr, FLASH_PAGE_SIZE);

        // 2️⃣ 把要写的数据拷贝到页缓冲区
        rt_memcpy(page_buf + page_offset, buf + offset, page_write_size);

        HAL_FLASH_Unlock();

        // rt_kprintf("erase success\r\n");
        // 4️⃣ 按 FlashWord 写回整页
        for (size_t w_offset = 0; w_offset < FLASH_PAGE_SIZE; w_offset += FLASHWORD_SIZE)
        {
            rt_memcpy(flash_word_buf, page_buf + w_offset, FLASHWORD_SIZE);
//            rt_kprintf("111  %x\r\n",page_addr + w_offset);
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, page_addr + w_offset,
                                  (uint32_t)flash_word_buf) != HAL_OK)
            {
                rt_kprintf("flash write failed at addr=0x%08X\r\n", page_addr + w_offset);
                HAL_FLASH_Lock();
                return -RT_ERROR;
            }

            // 可选：校验
            for (size_t i = 0; i < FLASHWORD_SIZE; i++)
            {
                if (*(uint8_t *)(page_addr + w_offset + i) != flash_word_buf[i])
                {
                    rt_kprintf("flash verify failed at addr=0x%08X\r\n", page_addr + w_offset + i);
                    HAL_FLASH_Lock();
                    return -RT_ERROR;
                }
            }
            if (page_addr+w_offset >= addr+size)break;
        }

        offset += page_write_size;

    }

    HAL_FLASH_Lock();
    return size;
}

/* 擦除 Flash（自动处理 Bank0/Bank1） */
int stm32_flash_erase(rt_uint32_t addr, size_t size)
{
    if ((addr + size - 1) > (STM32_FLASH_START_ADDRESS + STM32_FLASH_TOTAL_SIZE - 1))
    {
        rt_kprintf("erase outrange flash! addr=0x%08X", addr);
        return -RT_EINVAL;
    }

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR | FLASH_FLAG_PGSERR);

    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t SectorError = 0;

    SCB_DisableDCache();
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_SECTORS;
    EraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    /* Bank0 */
    if (addr < FLASH_BANK2_BASE)
    {
        EraseInitStruct.Banks = FLASH_BANK_1;
        EraseInitStruct.Sector = (addr - STM32_FLASH_START_ADDRESS) / FLASH_SECTOR_SIZE;
        EraseInitStruct.NbSectors = ((addr + size - 1) < FLASH_BANK2_BASE) ?
                                      ((addr + size - 1 - STM32_FLASH_START_ADDRESS) / FLASH_SECTOR_SIZE - EraseInitStruct.Sector + 1) :
                                      (FLASH_BANK2_BASE - STM32_FLASH_START_ADDRESS) / FLASH_SECTOR_SIZE - EraseInitStruct.Sector;
        if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) != HAL_OK)
        {
            rt_kprintf("erase Bank0 failed");
            HAL_FLASH_Lock();
            SCB_EnableDCache();
            return -RT_ERROR;
        }
    }

    /* Bank1 */
#ifdef FLASH_BANK_2
    if ((addr + size - 1) >= FLASH_BANK2_BASE)
    {
        rt_uint32_t bank1_addr = (addr >= FLASH_BANK2_BASE) ? addr : FLASH_BANK2_BASE;
        rt_uint32_t bank1_end  = addr + size - 1;
        EraseInitStruct.Banks = FLASH_BANK_2;
        EraseInitStruct.Sector = (bank1_addr - FLASH_BANK2_BASE) / FLASH_SECTOR_SIZE;
        EraseInitStruct.NbSectors = (bank1_end - FLASH_BANK2_BASE) / FLASH_SECTOR_SIZE - EraseInitStruct.Sector + 1;
        if (HAL_FLASHEx_Erase(&EraseInitStruct, &SectorError) != HAL_OK)
        {
            rt_kprintf("erase Bank1 failed");
            HAL_FLASH_Lock();
            SCB_EnableDCache();
            return -RT_ERROR;
        }
    }
#endif

    SCB_EnableDCache();
    HAL_FLASH_Lock();

    rt_kprintf("erase done: addr=0x%08X, size=%d", addr, size);
    return size;
}

/* -----------------------------------
 * 2️⃣ FAL 封装
 * ----------------------------------- */
#if defined(RT_USING_FAL)
static int fal_flash_read_2M(long offset, rt_uint8_t *buf, size_t size)
{
    return stm32_flash_read(STM32_FLASH_START_ADDRESS + offset, buf, size);
}

static int fal_flash_write_2M(long offset, const rt_uint8_t *buf, size_t size)
{
    return stm32_flash_write(STM32_FLASH_START_ADDRESS + offset, buf, size);
}

static int fal_flash_erase_2M(long offset, size_t size)
{
    return stm32_flash_erase(STM32_FLASH_START_ADDRESS + offset, size);
}

const struct fal_flash_dev stm32h7_onchip_flash =
{
    "stm32_onchip",
    STM32_FLASH_START_ADDRESS,
    STM32_FLASH_TOTAL_SIZE,
    FLASH_SECTOR_SIZE,
    {NULL, fal_flash_read_2M, fal_flash_write_2M, fal_flash_erase_2M},
    8 /* write granularity */
};
#endif /* RT_USING_FAL */
#endif /* BSP_USING_ON_CHIP_FLASH */
