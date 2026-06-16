#include "sht30.h"

#define SHT30_POLYNOMIAL 0x31

/* CRC 校验 */
static rt_uint8_t sht30_crc8(const rt_uint8_t *data, int len)
{
    rt_uint8_t crc = 0xFF;
    int i, j;
    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ SHT30_POLYNOMIAL;
            else
                crc <<= 1;
        }
    }
    return crc;
}

/* 写命令 */
static rt_err_t sht30_write_cmd(sht30_device_t dev, rt_uint16_t cmd)
{
    rt_uint8_t buf[2];
    buf[0] = (cmd >> 8) & 0xFF;
    buf[1] = cmd & 0xFF;

    if (rt_i2c_master_send(dev->i2c, dev->addr, RT_I2C_WR, buf, 2) != 2)
    {
        return -RT_ERROR;
    }
    return RT_EOK;
}

/* 读取温度和湿度 */
static rt_err_t sht30_read_values(sht30_device_t dev, float *temp, float *humi)
{
    rt_uint8_t buf[6];

    // 发送 Fetch Data 命令 (0xE000)
    // 只有在周期性测量模式下才使用 Fetch Data
    if (sht30_write_cmd(dev, 0xE000) != RT_EOK)
    {
         return -RT_ERROR;
    }

    // 读取 6 字节数据：Temp MSB, Temp LSB, CRC, Humi MSB, Humi LSB, CRC
    if (rt_i2c_master_recv(dev->i2c, dev->addr, RT_I2C_RD, buf, 6) != 6)
    {
        return -RT_ERROR;
    }

    // 校验 CRC
    if (sht30_crc8(&buf[0], 2) != buf[2] || sht30_crc8(&buf[3], 2) != buf[5])
    {
        return -RT_EIO;
    }

    rt_uint16_t t_raw = (buf[0] << 8) | buf[1];
    rt_uint16_t h_raw = (buf[3] << 8) | buf[4];

    // 转换公式
    *temp = -45.0f + 175.0f * ((float)t_raw / 65535.0f);
    *humi = 100.0f * ((float)h_raw / 65535.0f);

    return RT_EOK;
}

/* 传感器框架读取回调 */
static rt_size_t sht30_read(sensor_device_t sdev, rt_off_t pos, void *buffer, rt_size_t size)
{
    RT_UNUSED(pos);
    if (!sdev || !buffer) return 0;

    if (size < sizeof(sensor_temp_humi_data_t)) return 0;

    sht30_device_t dev = (sht30_device_t)sdev->user_data;
    sensor_temp_humi_data_t *data = (sensor_temp_humi_data_t *)buffer;

    float t, h;
    if (sht30_read_values(dev, &t, &h) != RT_EOK)
        return 0;

    data->temperature = t;
    data->humidity = h;

    return sizeof(sensor_temp_humi_data_t);
}

static const struct sensor_ops sht30_ops = {
    .read = sht30_read,
    .control = RT_NULL
};

/* 注册函数 */
sensor_device_t sht30_register(const char *bus_name, rt_uint8_t addr, const char *sensor_name)
{
    sht30_device_t dev = rt_calloc(1, sizeof(struct sht30_device));
    if (!dev) return RT_NULL;

    dev->i2c = rt_i2c_bus_device_find(bus_name);
    if (!dev->i2c)
    {
        rt_kprintf("SHT30: can't find i2c bus %s\n", bus_name);
        rt_free(dev);
        return RT_NULL;
    }
    dev->addr = addr;

    // 初始化：开启周期性测量 (High repeatability, 10 mps: 0x2737)
    if (sht30_write_cmd(dev, 0x2737) != RT_EOK)
    {
         rt_kprintf("SHT30: init period mode failed\n");
         // 即使设置失败也暂不退出，防止偶然通信错误导致完全不可用
    }

    dev->parent.type = SENSOR_TYPE_TEMP_HUMIDITY;

    if (hal_sensor_register(&dev->parent, sensor_name, &sht30_ops, dev) != RT_EOK)
    {
        rt_kprintf("SHT30: register failed\n");
        rt_free(dev);
        return RT_NULL;
    }

    return &dev->parent;
}

/* 自动初始化 */
static int sht30_init(void)
{
    // 挂在 i2c1 上，默认地址 0x44 (SHT30_ADDR_DEFAULT)
    if (sht30_register("i2c1", SHT30_ADDR_DEFAULT, "SHT30") == RT_NULL)
    {
        rt_kprintf("SHT30: init failed\n");
        return -RT_ERROR;
    }
    return RT_EOK;
}
INIT_DEVICE_EXPORT(sht30_init);

