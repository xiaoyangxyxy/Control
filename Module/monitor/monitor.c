#include <rtthread.h>
#include <rtdevice.h>
#include "uMCN.h"
#include "hal/SENSOR/dev_sensor.h"

/* 电源监测话题：发布电压、电流、功率 */
MCN_DEFINE(monitor_power, sizeof(sensor_volt_curr_data_t));

/* 温湿度监测话题：发布温度、湿度 */
MCN_DEFINE(monitor_temp_humi, sizeof(sensor_temp_humi_data_t));

static rt_thread_t monitor_thread = RT_NULL;

static void monitor_entry(void *parameter)
{
    rt_device_t power_dev = RT_NULL;
    rt_device_t temp_dev = RT_NULL;

    /* 仅在启动时尝试一次查找设备（不进行热插拔重试） */
    power_dev = rt_device_find("Power_Monitor");
    if (power_dev == RT_NULL)
    {
        rt_kprintf("[monitor] Power_Monitor device not found, will not publish power data\n");
    }

    /* SHT30 驱动在启动时会自动注册名为 "SHT30" 的 sensor 设备 */
    temp_dev = rt_device_find("SHT30");
    if (temp_dev == RT_NULL)
    {
        rt_kprintf("[monitor] SHT30 device not found, will not publish temp/humi data\n");
    }

    /* 如果设备存在则打开它；若不存在则保持为 NULL，不再尝试打开 */
    if (power_dev && rt_device_open(power_dev, RT_DEVICE_FLAG_RDONLY) != RT_EOK)
    {
        rt_kprintf("[monitor] Power_Monitor open failed\n");
        power_dev = RT_NULL;
    }

    if (temp_dev && rt_device_open(temp_dev, RT_DEVICE_FLAG_RDONLY) != RT_EOK)
    {
        rt_kprintf("[monitor] SHT30 open failed\n");
        temp_dev = RT_NULL;
    }

    while (1)
    {
        if (power_dev)
        {
            sensor_volt_curr_data_t vcp;

            if (rt_device_read(power_dev, 0, &vcp, sizeof(vcp)) == sizeof(vcp))
            {
                mcn_publish(MCN_HUB(monitor_power), &vcp);

                // rt_kprintf("[monitor] V=%.3fV I=%.3fA P=%.3fW\n",
                //            vcp.voltage, vcp.current, vcp.power);
            }
        }

        if (temp_dev)
        {
            sensor_temp_humi_data_t th;

            if (rt_device_read(temp_dev, 0, &th, sizeof(th)) == sizeof(th))
            {
                mcn_publish(MCN_HUB(monitor_temp_humi), &th);
                // rt_kprintf("[monitor] T=%.2fC H=%.2f%%\n", th.temperature, th.humidity);
            }
        }

        rt_thread_mdelay(100);
    }
}
int monitor_module_init(void)
{
    /* 为 monitor_power 和 monitor_temp_humi 话题做 advertise，暂不绑定回调 */
    mcn_advertise(MCN_HUB(monitor_power), RT_NULL);
    mcn_advertise(MCN_HUB(monitor_temp_humi), RT_NULL);

    monitor_thread = rt_thread_create("monitor",
                                      monitor_entry,
                                      RT_NULL,
                                      2048,
                                      20,
                                      10);
    if (monitor_thread == RT_NULL)
    {
        rt_kprintf("[monitor] create thread failed\n");
        return -RT_ERROR;
    }

    rt_thread_startup(monitor_thread);
    return 0;
}
INIT_APP_EXPORT(monitor_module_init);