//
// Created by PC on 2025/9/11.
//
#include <rtthread.h>

#include "drivers/dev_spi.h"
#include "hal/IMU/dev_imu.h"
#ifdef HAL_IMU
#ifdef IMU_ICM42688

#include "icm42688.h"
#include <rtdbg.h>

#include "conversion.h"
#include "systime.h"
#define DRV_DBG(...)

#define SPI_DIR_READ  0x80
#define SPI_DIR_WRITE 0x00
static float gyro_range_scale;
static float accel_range_scale;

rt_ssize_t icm42688_read(imu_device_t *imu, rt_off_t pos, void *buffer, rt_size_t size);
rt_ssize_t icm42688_write(imu_device_t *imu, rt_off_t pos, const void *buffer, rt_size_t size);
rt_err_t   icm42688_control(imu_device_t *imu, int cmd, void *args);
static struct imu_ops icm42688_ops = {
    .read    = icm42688_read,
    .write   = icm42688_write,
    .control = icm42688_control,
};

rt_inline rt_err_t spi_write_reg8(struct rt_spi_device * spi_device, uint8_t reg, uint8_t val)
{
    uint8_t buffer[2];

    buffer[0] = SPI_DIR_WRITE | reg;
    buffer[1] = val;

    rt_size_t w_byte = rt_spi_transfer(spi_device, buffer, NULL, 2);

    return (w_byte == 2) ? RT_EOK : RT_ERROR;
}

rt_inline rt_err_t spi_read_reg8(struct rt_spi_device *  spi_device, uint8_t reg, uint8_t* buffer)
{
    uint8_t reg_addr;

    reg_addr = SPI_DIR_READ | reg;
    return rt_spi_send_then_recv(spi_device, (void*)&reg_addr, 1, (void*)buffer, 1);
}

rt_inline rt_err_t spi_read_multi_reg8(struct rt_spi_device *  spi_device, uint8_t reg, uint8_t* buffer, uint8_t len)
{
    uint8_t reg_addr;

    reg_addr = SPI_DIR_READ | reg;

    return rt_spi_send_then_recv(spi_device, (void*)&reg_addr, 1, (void*)buffer, len);
}


static rt_err_t __write_checked_reg(struct rt_spi_device * spi_device, rt_uint8_t reg, rt_uint8_t val)
{
    rt_uint8_t r_val;

    spi_write_reg8(spi_device, reg, val);
    spi_read_reg8(spi_device, reg, &r_val);

    return (r_val == val) ? RT_EOK : RT_ERROR;
}

static rt_err_t __modify_reg(struct rt_spi_device * spi_device, rt_uint8_t reg, reg_val_t reg_val)
{
    uint8_t value;

    spi_read_reg8(spi_device, reg, &value);

    value &= ~reg_val.clearbits;
    value |= reg_val.setbits;

    __write_checked_reg(spi_device, reg, value);

    return RT_EOK;
}

rt_weak void icm42688_rotate_to_frd(float* data, uint32_t dev_id)
{
    /* do nothing */
    /* do nothing */
    (void)data;
    (void)dev_id;
}

static rt_err_t gyro_set_range(icm42688_dev_t *dev,uint32_t max_dps)
{
    reg_val_t reg_val;
    float lsb_per_dps;

    if (max_dps == 0) {
        max_dps = 2000;
    }

    if (max_dps <= 23) {
        reg_val = GYRO_RANGE_15_625_DPS;
        lsb_per_dps = 32768.0f / 15.625f;
    } else if (max_dps <= 47) {
        reg_val = GYRO_RANGE_31_25_DPS;
        lsb_per_dps = 32768.0f / 31.25f;
    } else if (max_dps <= 94) {
        reg_val = GYRO_RANGE_62_5_DPS;
        lsb_per_dps = 32768.0f / 62.5f;
    } else if (max_dps <= 188) {
        reg_val = GYRO_RANGE_125_DPS;
        lsb_per_dps = 32768.0f / 125.0f;
    } else if (max_dps <= 375) {
        reg_val = GYRO_RANGE_250_DPS;
        lsb_per_dps = 32768.0f / 250.0f;
    } else if (max_dps <= 750) {
        reg_val = GYRO_RANGE_500_DPS;
        lsb_per_dps = 32768.0f / 500.0f;
    } else if (max_dps <= 1500) {
        reg_val = GYRO_RANGE_1000_DPS;
        lsb_per_dps = 32768.0f / 1000.0f;
    } else if (max_dps <= 2000) {
        reg_val = GYRO_RANGE_2000_DPS;
        lsb_per_dps = 32768.0f / 2000.0f;
    } else {
        return RT_EINVAL;
    }

    __modify_reg(dev->spi_dev, REG_GYRO_CONFIG0, reg_val);

    gyro_range_scale = M_PI_F / 180.0f / lsb_per_dps;

    return RT_EOK;
}

static rt_err_t gyro_set_sample_rate(icm42688_dev_t *dev,uint32_t frequency_hz)
{
    reg_val_t reg_val;

    if (frequency_hz <= 19) {
        reg_val = GYRO_ODR_12_5;
    } else if (frequency_hz <= 38) {
        reg_val = GYRO_ODR_25;
    } else if (frequency_hz <= 75) {
        reg_val = GYRO_ODR_50;
    } else if (frequency_hz <= 150) {
        reg_val = GYRO_ODR_100;
    } else if (frequency_hz <= 350) {
        reg_val = GYRO_ODR_200;
    } else if (frequency_hz <= 750) {
        reg_val = GYRO_ODR_500;
    } else if (frequency_hz <= 1500) {
        reg_val = GYRO_ODR_1000;
    } else if (frequency_hz <= 3000) {
        reg_val = GYRO_ODR_2000;
    } else if (frequency_hz <= 6000) {
        reg_val = GYRO_ODR_4000;
    } else if (frequency_hz <= 12000) {
        reg_val = GYRO_ODR_8000;
    } else if (frequency_hz <= 24000) {
        reg_val = GYRO_ODR_16000;
    } else if (frequency_hz <= 32000) {
        reg_val = GYRO_ODR_32000;
    } else {
        return RT_EINVAL;
    }

    __modify_reg(dev->spi_dev, REG_GYRO_CONFIG0, reg_val);

    return RT_EOK;
}

static rt_err_t accel_set_range(icm42688_dev_t *dev,uint32_t max_g)
{
    reg_val_t reg_val;
    float lsb_per_g;

    if (max_g == 0) {
        max_g = 16;
    }

    if (max_g <= 3) {
        reg_val = ACCEL_RANGE_2_G;
        lsb_per_g = 32768.0f / 2.0f;
    } else if (max_g <= 6) {
        reg_val = ACCEL_RANGE_4_G;
        lsb_per_g = 32768.0f / 4.0f;
    } else if (max_g <= 12) {
        reg_val = ACCEL_RANGE_8_G;
        lsb_per_g = 32768.0f / 8.0f;
    } else if (max_g <= 16) {
        reg_val = ACCEL_RANGE_16_G;
        lsb_per_g = 32768.0f / 16.0f;
    } else {
        return RT_EINVAL;
    }

    __modify_reg(dev->spi_dev, REG_ACCEL_CONFIG0, reg_val);

    accel_range_scale = (M_ONE_G / lsb_per_g);

    return RT_EOK;
}
static rt_err_t accel_set_sample_rate(icm42688_dev_t *dev,uint32_t frequency_hz)
{
    reg_val_t reg_val;

    if (frequency_hz <= 19) {
        reg_val = ACCEL_ODR_12_5;
    } else if (frequency_hz <= 38) {
        reg_val = ACCEL_ODR_25;
    } else if (frequency_hz <= 75) {
        reg_val = ACCEL_ODR_50;
    } else if (frequency_hz <= 150) {
        reg_val = ACCEL_ODR_100;
    } else if (frequency_hz <= 350) {
        reg_val = ACCEL_ODR_200;
    } else if (frequency_hz <= 750) {
        reg_val = ACCEL_ODR_1000;
    } else if (frequency_hz <= 1500) {
        reg_val = ACCEL_ODR_2000;
    } else if (frequency_hz <= 3000) {
        reg_val = ACCEL_ODR_4000;
    } else if (frequency_hz <= 6000) {
        reg_val = ACCEL_ODR_8000;
    } else if (frequency_hz <= 12000) {
        reg_val = ACCEL_ODR_16000;
    } else if (frequency_hz <= 24000) {
        reg_val = ACCEL_ODR_32000;
    } else {
        return RT_EINVAL;
    }

    __modify_reg(dev->spi_dev, REG_ACCEL_CONFIG0, reg_val);

    return RT_EOK;
}


static rt_err_t icm42688_low_level_init(icm42688_dev_t *dev)
{
    uint8_t dev_id;
    struct rt_spi_device * spi_dev = dev->spi_dev;
    /* init spi bus */
    // rt_device_open(spi_dev, RT_DEVICE_OFLAG_RDWR);

    /* chip probe */

    spi_read_reg8(spi_dev, REG_WHO_AM_I, &dev_id);
    if (dev_id != DEVICE_ID) {
        DRV_DBG("ICM42688P wrong device id:0x%x\n", dev_id);
        return RT_ENOSYS;
    }

    /* select bank0 */
    spi_write_reg8(spi_dev, REG_REG_BANK_SEL, 0);
    /* temperature sensor enabled (note that if it's disabled there will be a bias for gyro),
       gyro and accel work in low noise (LN) mode */
    spi_write_reg8(spi_dev, REG_PWR_MGMT0, 0x0F);
    /* gyro need 30ms startup time */
    systime_mdelay(30);
    /* gyro config */
    gyro_set_range(dev,2000);
    gyro_set_sample_rate(dev,1000);
    /* accel config */
    accel_set_range(dev,16);
    accel_set_sample_rate(dev,1000);
    /* 0 BW (ODR/2) for gyro and accel */
    spi_write_reg8(dev->spi_dev, REG_GYRO_ACCEL_CONFIG0, 0x00);

    /* select bank1 */
    spi_write_reg8(dev->spi_dev, REG_REG_BANK_SEL, 1);
    /* disable gyro internal anti-aliasing filter and notch filter */
    spi_write_reg8(dev->spi_dev, REG_GYRO_CONFIG_STATIC2, 0x03);

    /* select bank2 */
    spi_write_reg8(dev->spi_dev, REG_REG_BANK_SEL, 2);
    /* disable accel internal anti-aliasing filter */
    spi_write_reg8(dev->spi_dev, REG_ACCEL_CONFIG_STATIC2, 0x01);

    /* select bank0 */
    spi_write_reg8(dev->spi_dev, REG_REG_BANK_SEL, 0);

    return RT_EOK;
}


rt_ssize_t icm42688_read(imu_device_t *imu, rt_off_t pos, void *buffer, rt_size_t size)
{
    if (buffer == NULL || size < sizeof(imu_message_t))
        return 0;
    icm42688_dev_t *dev = (icm42688_dev_t *)(imu->parent.user_data);

    uint8_t raw[12];
    int16_t accel_raw[3], gyro_raw[3];
    imu_message_t * msg = (imu_message_t *)buffer;
    // spi_read_multi_reg8(dev->spi_dev, REG_ACCEL_DATA_X1, raw, 12);
    // 1️⃣ 连续读取 12 字节，加速度+陀螺仪
    if (spi_read_multi_reg8(dev->spi_dev, REG_TEMP_DATA1, raw, 14)!=RT_EOK)
        return 0; // 读取失败

    int16_t temp_raw = int16_t_from_bytes(&raw[0]);

    // 2️⃣ 拆分原始数据
    accel_raw[0] = int16_t_from_bytes(&raw[2]);
    accel_raw[1] = int16_t_from_bytes(&raw[4]);
    accel_raw[2] = int16_t_from_bytes(&raw[6]);

    gyro_raw[0]  = int16_t_from_bytes(&raw[8]);
    gyro_raw[1]  = int16_t_from_bytes(&raw[10]);
    gyro_raw[2]  = int16_t_from_bytes(&raw[12]);

    // 3️⃣ 转换为物理单位
    msg->accel[0] = accel_range_scale * (float)accel_raw[0];
    msg->accel[1] = accel_range_scale * (float)accel_raw[1];
    msg->accel[2] = accel_range_scale * (float)accel_raw[2];

    msg->gyro[0]  = gyro_range_scale * (float)gyro_raw[0];
    msg->gyro[1]  = gyro_range_scale * (float)gyro_raw[1];
    msg->gyro[2]  = gyro_range_scale * (float)gyro_raw[2];

    msg->temperature = (float)temp_raw / 132.48f + 25.0f;
    // rt_kprintf("[IMU] Accel: %.3f %.3f %.3f  Gyro: %.3f %.3f %.3f\n",
    //            msg->accel[0], msg->accel[1], msg->accel[2],
    //            msg->gyro[0],  msg->gyro[1],  msg->gyro[2]);
    // 4️⃣ 旋转到车辆参考系
    icm42688_rotate_to_frd(msg->accel, (uint32_t)imu->parent.user_data);
    icm42688_rotate_to_frd(msg->gyro, (uint32_t)imu->parent.user_data);

    // 5️⃣ 填充时间戳
    msg->timestamp_ms = rt_tick_get() * 1000 / RT_TICK_PER_SECOND;

    return sizeof(imu_message_t);
}

rt_ssize_t icm42688_write(imu_device_t *imu, rt_off_t pos, const void *buffer, rt_size_t size)
{
    if (!imu || !buffer)
        return 0;

    // 这里可以写寄存器或发送配置命令
    // pos 可以作为寄存器偏移
    // 例如：
    // spi_write_register(imu->user_data, pos, buffer, size);

    // 模板示例：直接返回写入大小
    return size;
}
rt_err_t icm42688_control(imu_device_t *imu, int cmd, void *args)
{
    if (!imu)
        return -RT_ERROR;

    switch (cmd)
    {
        case 0: // 初始化
            // icm42688_init(imu->user_data);
            return RT_EOK;

        case 1: // 校准
            // icm42688_calibrate(imu);
            return RT_EOK;

        case 2: // 设置采样率
            // int rate = *((int *)args);
            // icm42688_set_rate(imu->user_data, rate);
            return RT_EOK;

        default:
            return -RT_ERROR;
    }
}


static int drv_icm42688_init()
{

    struct rt_spi_device* spi_dev = (struct rt_spi_device*)rt_device_find(IMU_SPI_NAME);;
    icm42688_dev_t *icm42688 = rt_malloc(sizeof(icm42688_dev_t));
    RT_ASSERT(spi_dev != NULL);
    RT_ASSERT(icm42688 != NULL);
    /* config spi */
    {
        struct rt_spi_configuration cfg;
        cfg.data_width = 8;
        cfg.mode = RT_SPI_MODE_3 | RT_SPI_MSB; /* SPI Compatible Modes 3 */
        cfg.max_hz = 8000000;

        // spi_dev->config.data_width = cfg.data_width;
        // spi_dev->config.mode = cfg.mode & RT_SPI_MODE_MASK;
        // spi_dev->config.max_hz = cfg.max_hz;
        rt_spi_configure(spi_dev, &cfg);
    }
    icm42688->spi_dev = spi_dev;


    /* device low-level init */
    icm42688_low_level_init(icm42688);

    /* register gyro hal device */
    icm42688->parent.user_data = (void*)icm42688;
    icm42688->parent.ops = &icm42688_ops;
    // icm42688->user_data = spi_dev;
    imu_device_register(&(icm42688->parent), "imu0");

    return RT_EOK;
}
INIT_DEVICE_EXPORT(drv_icm42688_init);

#endif
#endif
