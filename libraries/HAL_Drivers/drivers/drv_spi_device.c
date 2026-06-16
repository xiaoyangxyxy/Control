#include <rtthread.h>
#include <rtdevice.h>
#include "drv_qspi.h"
#include "drv_spi.h"
//#define DRV_DEBUG
#define LOG_TAG              "drv.spidevice"
#include <drv_log.h>
struct spi_device_table
{
 const char *bus_name;
 const char *device_name;
 rt_int32_t cs_pin;
 rt_bool_t qspi_mode;  /* 每个设备独立选择 QSPI 模式 */
};

/* 设备表 */
static struct spi_device_table spi_device_tbl[] =
{
#ifdef BSP_SPI_DEVICE0
 {BSP_SPI_DEVICE0_BUS_NAME, BSP_SPI_DEVICE0_NAME, BSP_SPI_DEVICE0_CS, BSP_SPI_DEVICE0_QSPI_MODE},
#endif

#ifdef BSP_SPI_DEVICE1
 {BSP_SPI_DEVICE1_BUS_NAME, BSP_SPI_DEVICE1_NAME, BSP_SPI_DEVICE1_CS, BSP_SPI_DEVICE1_QSPI_MODE},
#endif

#ifdef BSP_SPI_DEVICE2
 {BSP_SPI_DEVICE2_BUS_NAME, BSP_SPI_DEVICE2_NAME, BSP_SPI_DEVICE2_CS, BSP_SPI_DEVICE2_QSPI_MODE},
#endif

#ifdef BSP_SPI_DEVICE3
 {BSP_SPI_DEVICE3_BUS_NAME, BSP_SPI_DEVICE3_NAME, BSP_SPI_DEVICE3_CS, BSP_SPI_DEVICE3_QSPI_MODE},
#endif

#ifdef BSP_SPI_DEVICE4
 {BSP_SPI_DEVICE4_BUS_NAME, BSP_SPI_DEVICE4_NAME, BSP_SPI_DEVICE4_CS, BSP_SPI_DEVICE4_QSPI_MODE},
#endif
};

/* 初始化函数 */
int rt_hw_spi_device_init(void)
{
 for (rt_size_t i = 0; i < sizeof(spi_device_tbl) / sizeof(spi_device_tbl[0]); i++)
 {
  if (spi_device_tbl[i].qspi_mode)
  {
   if(rt_hw_qspi_device_attach(spi_device_tbl[i].bus_name, spi_device_tbl[i].device_name, spi_device_tbl[i].cs_pin, 4, RT_NULL, RT_NULL) != RT_EOK) {
    LOG_E("Failed to attach QSPI device: %s", spi_device_tbl[i].device_name);
   }
  }
  else
  {
#ifdef BSP_USING_SPI
   rt_hw_spi_device_attach(spi_device_tbl[i].bus_name,
                           spi_device_tbl[i].device_name,
                           spi_device_tbl[i].cs_pin);
#endif
  }
 }

 return RT_EOK;
}

INIT_CORE_EXPORT(rt_hw_spi_device_init);
