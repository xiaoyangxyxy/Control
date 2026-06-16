//
// Created by PC on 2025/10/1.
//
//
// Created by PC on 2025/9/26.
//

#include "ms5837.h"
#include "rtthread.h"
#include <rtdevice.h>
#include "dev_depth.h"

#define DRV_DBG(...)

// MS5837 I2C 默认地址，可根据具体模块修改
#define MS5837_I2C_ADDR       0x76

/* MS5837 寄存器 */
#define MS5837_RESET          0x1E
#define MS5837_ADC_READ       0x00
#define MS5837_PROM_READ      0xA0
#define MS5837_CONVERT_D1     0x48
#define MS5837_CONVERT_D2     0x58

/* 测量延时，单位 ms（根据分辨率选择，可参考手册） */
#define MS5837_CONVERT_DELAY  10

/* 默认配置 */
#define MS5837_CONFIG_DEFAULT \
    {                         \
        100, /* 100Hz sample rate */ \
            10,  /* 最大深度 10m */ \
    }

static float _depth_scale = 0.01f;  // 根据传感器手册换算成米

/* 弱定义，用户可覆盖 */
void ms5837_user_calibrate(float *depth)
{
    /* do nothing */
}

/* I2C 写寄存器（命令） */
static rt_err_t ms5837_write_cmd(ms5837_device_t  *dev, uint8_t cmd)
{
    rt_size_t ret;
    struct rt_i2c_msg msg;
    msg.addr  = dev->slave_addr;
    msg.flags = RT_I2C_WR;
    msg.buf   = &cmd;
    msg.len   = 1;

    ret = rt_i2c_transfer(dev->i2c, &msg, 1);
    return (ret == 1) ? RT_EOK : RT_ERROR;
}

/* 从 PROM 读取校准系数 */
static rt_err_t ms5837_read_prom(ms5837_device_t *dev, uint16_t *coeff, uint8_t index)
{
    uint8_t buf[2];
    rt_size_t ret;
    uint8_t cmd = MS5837_PROM_READ + index * 2;

    struct rt_i2c_msg msgs[2];
    msgs[0].addr  = dev->slave_addr;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf   = &cmd;
    msgs[0].len   = 1;

    msgs[1].addr  = dev->slave_addr;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf   = buf;
    msgs[1].len   = 2;

    ret = rt_i2c_transfer(dev->i2c, msgs, 2);
    if (ret != 2) return RT_ERROR;

    *coeff = ((uint16_t)buf[0] << 8) | buf[1];
    return RT_EOK;
}

/* 读取 ADC 原始值 */
static rt_err_t ms5837_read_adc(ms5837_device_t *dev, uint32_t *adc)
{
    uint8_t buf[3];
    rt_size_t ret;
    uint8_t cmd = MS5837_ADC_READ;
    struct rt_i2c_msg msgs[2];
    msgs[0].addr  = dev->slave_addr;
    msgs[0].flags = RT_I2C_WR;
    msgs[0].buf   = &cmd;
    msgs[0].len   = 1;

    msgs[1].addr  = dev->slave_addr;
    msgs[1].flags = RT_I2C_RD;
    msgs[1].buf   = buf;
    msgs[1].len   = 3;

    ret = rt_i2c_transfer(dev->i2c, msgs, 2);
    if (ret != 2) return RT_ERROR;

    *adc = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
    return RT_EOK;
}

/* 原始测量函数：读取压力和温度 */
static rt_err_t ms5837_raw_measure(ms5837_device_t *dev, uint32_t *D1, uint32_t *D2)
{
    /* 启动压力转换 D1 */
    ms5837_write_cmd(dev, MS5837_CONVERT_D1);
    rt_thread_mdelay(MS5837_CONVERT_DELAY);
    ms5837_read_adc(dev, D1);

    /* 启动温度转换 D2 */
    ms5837_write_cmd(dev, MS5837_CONVERT_D2);
    rt_thread_mdelay(MS5837_CONVERT_DELAY);
    ms5837_read_adc(dev, D2);

    return RT_EOK;
}

/* 计算深度值 */
static rt_size_t ms5837_measure(ms5837_device_t *dev, float *depth)
{
    if (!dev || !depth)
        return 0;

    uint32_t D1, D2;
    if (ms5837_raw_measure(dev, &D1, &D2) != RT_EOK)
        return 0;

    // 1. 温度计算 (单位: 0.01°C)
    float dT   = (float)D2 - ((float)dev->C5 * 256.0f);
    float TEMP = 2000.0f + dT * dev->C6 / 8388608.0f; // °C * 100

    // 2. OFF 和 SENS
    float OFF  = dev->C2 * 65536.0f + dev->C4 * dT / 128.0f;
    float SENS = dev->C1 * 32768.0f + dev->C3 * dT / 256.0f;

    // 3. 温度二次补偿
    float OFF2 = 0.0f, SENS2 = 0.0f;
    if (TEMP < 2000.0f) { // 低温补偿
        OFF2  = 5.0f * (TEMP-2000.0f)*(TEMP-2000.0f)/2.0f;
        SENS2 = 5.0f * (TEMP-2000.0f)*(TEMP-2000.0f)/4.0f;
        OFF  -= OFF2;
        SENS -= SENS2;
    } else if (TEMP > 4500.0f) { // 高温补偿
        OFF2  = (TEMP-4500.0f)*(TEMP-4500.0f)/8.0f;
        SENS2 = 0.0f;
        OFF  -= OFF2;
        SENS -= SENS2;
    }

    // 4. 压力计算 (mbar)
    float P = ((D1 * SENS)/2097152.0f - OFF)/32768.0f;

    // 5. 转换为水深 (米)，减去大气压
    const float SEA_WATER_DENSITY = 997.0f; // kg/m^3
    const float GRAVITY = 9.80665f;         // m/s^2
    float atm_pressure = dev->offset_pressure > 0 ? dev->offset_pressure : 1013.25f; // 可校零点
    float P_diff = (float)P - atm_pressure;  // 相对于大气压的水下压力
    float raw_depth = (P_diff * 100.0f) / (SEA_WATER_DENSITY * GRAVITY);

    // 6. 简单滤波（滑动平均）
    float alpha = 0.5f; // 可调
    dev->last_depth = alpha * raw_depth + (1.0f - alpha) * dev->last_depth;

    *depth = dev->last_depth;

    // 7. 用户校准
    if (ms5837_user_calibrate != RT_NULL) {
        ms5837_user_calibrate(depth);
    }

    return sizeof(float); // 返回写入字节数
}



/* depth device read 回调 */
static rt_size_t ms5837_read(depth_dev_t *depth, rt_off_t pos, void* data, rt_size_t size)
{
    if (!data) return 0;
    ms5837_device_t *dev = (ms5837_device_t *)depth->parent.user_data;
    return ms5837_measure(dev, data);
}

const static struct depth_ops __depth_ops = {
    NULL,
    NULL,
    ms5837_read,
};

/* 初始化函数 */
rt_err_t ms5837_init(const char *bus_name, rt_uint8_t addr, const char *depth_name)
{
   ms5837_device_t *dev = rt_calloc(1, sizeof(ms5837_device_t));
    if (!dev) return RT_NULL;

    dev->i2c = rt_i2c_bus_device_find(bus_name);
    if (!dev->i2c) return RT_NULL;

    dev->slave_addr = addr;

    /* 发送复位命令 */
    if (ms5837_write_cmd(dev, MS5837_RESET) != RT_EOK)
        return RT_ERROR;

    rt_thread_mdelay(10);

    /* 从 PROM 读取校准系数 C1~C6 */
    ms5837_read_prom(dev, &dev->C1, 1);
    ms5837_read_prom(dev, &dev->C2, 2);
    ms5837_read_prom(dev, &dev->C3, 3);
    ms5837_read_prom(dev, &dev->C4, 4);
    ms5837_read_prom(dev, &dev->C5, 5);
    ms5837_read_prom(dev, &dev->C6, 6);


    /* 初始化空气零点压力 offset_pressure */
    {
       const int samples = 10;
       float sum = 0;
       for (int i = 0; i < samples; i++)
       {
           uint32_t D1, D2;
           if (ms5837_raw_measure(dev, &D1, &D2) != RT_EOK)
               return RT_ERROR;

           /* 温度计算 */
           int32_t dT   = D2 - ((int32_t)dev->C5 << 8);
           int64_t OFF  = ((int64_t)dev->C2 << 16) + (((int64_t)dev->C4 * dT) >> 7);
           int64_t SENS = ((int64_t)dev->C1 << 15) + (((int64_t)dev->C3 * dT) >> 8);

           /* 压力计算 (mbar) */
           int32_t P = (((D1 * SENS) >> 21) - OFF) >> 15;
           sum += (float)P;

           rt_thread_mdelay(10); // 等待 10ms
       }
       dev->offset_pressure = sum / samples; // 保存空气零点压力
    }


    static struct depth_device depth_dev = {
        .ops      = &__depth_ops,
        .config   = MS5837_CONFIG_DEFAULT,
        .bus_type = DEPTH_I2C_BUS_TYPE,
    };

    hal_depth_register(&depth_dev, depth_name, RT_DEVICE_FLAG_RDWR, (void *)dev);

    return RT_EOK;
}

static int ms5837_device_init(void)
{
    return ms5837_init("i2c2", MS5837_I2C_ADDR, "depth0");
}

INIT_DEVICE_EXPORT(ms5837_device_init);
