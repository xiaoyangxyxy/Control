//
// Created by PC on 2025/11/2.
//
#include "sf0012.h"
#include "drv_gpio.h"
#define SONAR_UART_NAME     "uart2"
#define RS485_DE_RE_PIN     GET_PIN(D, 3)
#define SONAR_FRAME_LEN     17
#define SONAR_CMD_LEN       6
#define SONAR_CMD_INTERVAL  200 // ms

/* ========== 私有设备对象 ========== */
typedef struct
{
    rt_device_t uart;
    struct rt_semaphore rx_sem;
    uint8_t frame[SONAR_FRAME_LEN];
    float dist_near;
    float dist_strong;
    float dist_far;
    uint16_t amp_near;
    uint16_t amp_strong;
    uint16_t amp_far;
} sonar_device_t;

/* ========== RS485 发送函数 ========== */
static void rs485_send(sonar_device_t *dev, const uint8_t *data, rt_size_t len)
{
    rt_pin_write(RS485_DE_RE_PIN, PIN_HIGH); // 切换到发送
    for (rt_size_t i = 0; i < len; i++)
    {
        rt_device_write(dev->uart, 0, &data[i], 1);
        rt_thread_mdelay(1);
    }
    rt_thread_mdelay(2);
    rt_pin_write(RS485_DE_RE_PIN, PIN_LOW);  // 切回接收
}

/* ========== UART 接收回调 ========== */
static rt_err_t uart_rx_callback(rt_device_t dev, rt_size_t size)
{
    sonar_device_t *sonar = (sonar_device_t *)dev->user_data;
    rt_sem_release(&sonar->rx_sem);
    return RT_EOK;
}

/* ========== 数据解析函数 ========== */
static void sonar_parse_frame(sonar_device_t *dev, const uint8_t *frame)
{
    if (frame[0] != 0xAB || frame[1] != 0xA0 || frame[2] != 0x0D)
        return;
    uint8_t xor_val = 0;
    for (int i = 0; i < 16; i++)
        xor_val ^= frame[i];
    if (xor_val != frame[16])
        return;

    uint8_t id = frame[3];
    uint16_t dist_near = (frame[4] << 8) | frame[5];
    uint16_t amp_near  = (frame[6] << 8) | frame[7];
    uint16_t dist_str  = (frame[8] << 8) | frame[9];
    uint16_t amp_str   = (frame[10] << 8) | frame[11];
    uint16_t dist_far  = (frame[12] << 8) | frame[13];
    uint16_t amp_far   = (frame[14] << 8) | frame[15];

    if (id==1)
    {
        dev->dist_near   = dist_near * 0.01f; // cm → m
        dev->dist_strong = 0.00f;
        dev->dist_far    = dist_far  * 0.01f;
        dev->amp_near    = amp_near;
        dev->amp_strong  = amp_str;
        // dev->amp_far     =0;

    }
    if (id==2)
    {
        dev->dist_near   = dist_near * 0.01f; // mm → m
        dev->dist_strong =  dist_near * 0.01f;
        dev->dist_far    = dist_far  * 0.001f;
        dev->amp_near    = amp_near;
        dev->amp_strong  = amp_str;
        dev->amp_far     = amp_far;

    }
}

/* ========== 接收线程 ========== */
static void sonar_recv_thread(void *parameter)
{
    sonar_device_t *dev = (sonar_device_t *)parameter;
    uint8_t buf[64];
    int frame_pos = 0;

    while (1)
    {
        if (rt_sem_take(&dev->rx_sem, RT_WAITING_FOREVER) == RT_EOK)
        {
            int len = rt_device_read(dev->uart, 0, buf, sizeof(buf));
            for (int i = 0; i < len; i++)
            {
                uint8_t ch = buf[i];
                if (frame_pos == 0 && ch != 0xAB)
                    continue;

                dev->frame[frame_pos++] = ch;

                if (frame_pos == SONAR_FRAME_LEN)
                {
                    sonar_parse_frame(dev, dev->frame);
                    frame_pos = 0;
                }
            }
        }
        rt_thread_mdelay(10);
    }
}

/* ========== 发送线程 ========== */
static void sonar_send_thread(void *parameter)
{
    sonar_device_t *dev = (sonar_device_t *)parameter;
    const uint8_t cmd1[SONAR_CMD_LEN] = {0xAA, 0xA0, 0x01, 0x00, 0x00, 0x0A};
    const uint8_t cmd2[SONAR_CMD_LEN] = {0xAA, 0xA0, 0x02, 0x00, 0x00, 0x0A};
    rt_kprintf("[Sonar] Device '%s' registered successf1111ully.\n");

    while (1)
    {
        // rs485_send(dev, cmd1, sizeof(cmd1));
        // rt_thread_mdelay(SONAR_CMD_INTERVAL);
        rs485_send(dev, cmd2, sizeof(cmd2));
        rt_thread_mdelay(SONAR_CMD_INTERVAL);
    }
}

/* ========== sonar_read() 实现 ========== */
static rt_size_t sonar_read(sonar_dev_t *sonar, rt_off_t pos, void *buffer, rt_size_t size)
{
    if (!buffer) return 0;

    sonar_device_t *dev = (sonar_device_t *)sonar->parent.user_data;
    float *p = (float *)buffer;
    static float last_dist_near = 0.20f;
    static uint16_t i = 0;
    if (dev->amp_near <  900)
    {
        dev->dist_near=last_dist_near;
        i++;
        if (i>5)
        {
            last_dist_near = 0.20f;

        }
    }
    else
    {
        i=0;
        last_dist_near=dev->dist_near;
    }



    /* 按照 data 数组顺序填充 */
    p[0] = dev->dist_near;   // 最近目标距离
    p[1] = dev->amp_near;    // 最近目标强度
    p[2] = dev->dist_strong; // 最强目标距离
    p[3] = dev->amp_strong;  // 最强目标强度
    p[4] = dev->dist_far;    // 最远目标距离
    p[5] = dev->amp_far;     // 最远目标强度
    // rt_kprintf("near=%.2f   amp=%d\n", p[0],dev->amp_near);


   rt_kprintf("[Sonar Read] Near: %.2f (amp=%.2f), Strong: %.2f (amp=%.2f), Far: %.2f (amp=%.2f)\n",
               p[0], p[1], p[2], p[3], p[4], p[5]);


    return sizeof(float) * 6; // 返回字节数
}

/* ========== sonar 操作集定义 ========== */
static struct sonar_ops __sonar_ops = {
    sonar_read,
};
/* ========== 初始化函数 ========== */
rt_err_t sonar_init(const char *uart_name, const char *dev_name)
{
    sonar_device_t *dev = rt_calloc(1, sizeof(sonar_device_t));
    if (!dev) return RT_ENOMEM;

    dev->uart = rt_device_find(uart_name);
    if (!dev->uart)
        return RT_ERROR;

    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    config.baud_rate = BAUD_RATE_9600;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity    = PARITY_NONE;
    rt_device_control(dev->uart, RT_DEVICE_CTRL_CONFIG, &config);

    /* 初始化 RS485 引脚 */
    rt_pin_mode(RS485_DE_RE_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(RS485_DE_RE_PIN, PIN_LOW);

    /* 打开串口并设置回调 */
    rt_device_open(dev->uart, RT_DEVICE_FLAG_INT_RX);
    dev->uart->user_data = dev;
    rt_device_set_rx_indicate(dev->uart, uart_rx_callback);

    /* 初始化信号量 */
    rt_sem_init(&dev->rx_sem, "sonar_rx", 0, RT_IPC_FLAG_FIFO);

    /* 启动接收线程 */
    rt_thread_t rx_tid = rt_thread_create("sonar_rx", sonar_recv_thread, dev, 2048, 20, 10);
    if (rx_tid) rt_thread_startup(rx_tid);

    /* 启动发送线程 */
    rt_thread_t tx_tid = rt_thread_create("sonar_tx", sonar_send_thread, dev, 1024, 20, 10);
    if (tx_tid) rt_thread_startup(tx_tid);

    /* 注册到 HAL 框架 */
    static struct sonar_device sonar_dev = {
        .ops      = &__sonar_ops,
        .bus_type = SONAR_UART_BUS_TYPE,
    };
    rt_kprintf("[Sonar] Device '%s' registered successfully.\n");

    hal_sonar_register(&sonar_dev, dev_name, RT_DEVICE_FLAG_RDONLY, dev);

    // rt_kprintf("[Sonar] device %s initialized (UART:%s)\n", dev_name, uart_name);
    return RT_EOK;
}

/* ========== 自动注册入口 ========== */
int sonar_device_init(void)
{
    rt_kprintf("[Sonar] Device '%s' registered successfully.\n");
    return sonar_init(SONAR_UART_NAME, "sonar0");
}
INIT_DEVICE_EXPORT(sonar_device_init);