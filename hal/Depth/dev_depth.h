//
// Created by PC on 2025/10/1.
//

#ifndef RTTHREAD_DEV_DEPTH_H
#define RTTHREAD_DEV_DEPTH_H
#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 默认配置示例，可根据具体深度计调整 */
#define DEPTH_DEFAULT_SAMPLE_RATE_HZ 100
#define DEPTH_DEFAULT_LPF_HZ         50
#define DEPTH_DEFAULT_RANGE_M        10  /* 例如最大测量深度 10m */

/* depth device bus type */
#define DEPTH_SPI_BUS_TYPE 1
#define DEPTH_I2C_BUS_TYPE 2

/* 默认配置结构体 */
#define DEPTH_CONFIG_DEFAULT                                \
    {                                                       \
        100,    /* 100Hz sample rate */                     \
            50, /* 50Hz low-pass filter */                  \
            10, /* 最大测量深度10米 */                      \
    }

struct depth_configure
{
    rt_uint32_t sample_rate_hz; /* sample rate in Hz */
    rt_uint16_t dlpf_freq_hz;   /* internal low-pass filter cut-off freq in Hz */
    rt_uint32_t max_range_m;    /* depth sensor max range in meters */
};

/* depth device 结构体 */
struct depth_device
{
    struct rt_device parent;
    const struct depth_ops* ops;
    struct depth_configure config;
    rt_uint8_t bus_type;
};
typedef struct depth_device depth_dev_t;

/* depth driver operations */
struct depth_ops
{
    /**
     * @brief depth sensor configuration function (optional)
     * @param dev depth device
     * @param cfg depth configuration
    */
    rt_err_t (*depth_config)(depth_dev_t *dev, const struct depth_configure* cfg);

    /**
     * @brief depth control function (optional)
     * @param dev depth device
     * @param cmd operation command
     * @param arg command argument (optional)
    */
    rt_err_t (*depth_control)(depth_dev_t *dev, int cmd, void* arg);

    /**
     * @brief depth read data function
     * @param dev depth device
     * @param pos read pos, can be used to identify the data type to read, e.g, raw data or scaled data
     * @param data read data buffer, normally it's a pointer to float or int
     * @param size read data size
    */
    rt_size_t (*depth_read)(depth_dev_t *dev, rt_off_t pos, void* data, rt_size_t size);
};

/* 注册深度计设备函数 */
rt_err_t hal_depth_register(depth_dev_t *depth, const char* name, rt_uint32_t flag, void* data);

#ifdef __cplusplus
}
#endif

#endif //RTTHREAD_DEV_DEPTH_H