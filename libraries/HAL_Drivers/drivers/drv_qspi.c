/*
 * Copyright (c) 2006-2023, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2018-11-27     zylx         first version
 */

#include "board.h"
#include "drv_qspi.h"
#include "drv_config.h"
// #include "trace_log.h"

#ifdef RT_USING_QSPI

#define DRV_DEBUG
#define LOG_TAG              "drv.qspi"
#include <drv_log.h>

#if defined(BSP_USING_QSPI)


#define DMA_SIZE 8192
#define USB_NOCACHE_RAM_SECTION __attribute__((section(".QSPISection")))
#define USB_MEM_ALIGNX __attribute__((aligned(32)))
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t trx_buffer[DMA_SIZE];


struct rt_completion qspi_cpt;
struct rt_spi_bus qspi_bus;

QSPI_HandleTypeDef hqspi;
MDMA_HandleTypeDef hmdma_quadspi_fifo_th;

static void MX_MDMA_Init(void);
static void MX_QUADSPI_Init(void);




static void qspi_send_cmd(struct rt_qspi_message *message)
{
    HAL_StatusTypeDef status;
    status= HAL_QSPI_Command(&hqspi, &(QSPI_CommandTypeDef){
        .Instruction = message->instruction.content,
        .Address = message->address.content,
        .AddressSize = (message->address.size == 24)? QSPI_ADDRESS_24_BITS:
                            QSPI_ADDRESS_32_BITS,
        .InstructionMode = (message->instruction.qspi_lines==0)? QSPI_INSTRUCTION_NONE:
                            (message->instruction.qspi_lines==1)? QSPI_INSTRUCTION_1_LINE:
                            (message->instruction.qspi_lines==2)? QSPI_INSTRUCTION_2_LINES:
                            QSPI_INSTRUCTION_4_LINES,

        .AddressMode = (message->address.qspi_lines==0)? QSPI_ADDRESS_NONE:
                            (message->address.qspi_lines==1)? QSPI_ADDRESS_1_LINE:
                            (message->address.qspi_lines==2)? QSPI_ADDRESS_2_LINES:
                            QSPI_ADDRESS_4_LINES,

        .DataMode = (message->qspi_data_lines==0)? QSPI_DATA_NONE:
                            (message->qspi_data_lines==1)? QSPI_DATA_1_LINE:
                            (message->qspi_data_lines==2)? QSPI_DATA_2_LINES:
                            QSPI_DATA_4_LINES,

        .AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE,
        .DummyCycles = message->dummy_cycles,
        .NbData = message->parent.length,
        .DdrMode = QSPI_DDR_MODE_DISABLE,
        .DdrHoldHalfCycle = QSPI_DDR_HHC_ANALOG_DELAY,
        .SIOOMode = QSPI_SIOO_INST_EVERY_CMD
    }, 5000);

    RT_ASSERT(status == HAL_OK);
}

static rt_ssize_t qspixfer(struct rt_spi_device *device, struct rt_spi_message *message)
{
    #define DMA_MIN_SIZE 10

    HAL_StatusTypeDef state = HAL_OK;
    rt_ssize_t result = 0;
    struct rt_qspi_message *qspi_message = (struct rt_qspi_message *)message;

    const rt_uint8_t *send_buf = message->send_buf;
    rt_uint8_t *recv_buf = message->recv_buf;
    rt_int32_t message_length = message->length;

    if(message_length < DMA_MIN_SIZE) { /*small length, use polling*/
        if (send_buf)
        {
            qspi_send_cmd(qspi_message);
            if (message_length != 0) /*只有tx需要判断长度*/
            {
                RT_ASSERT(HAL_QSPI_Transmit(&hqspi, (rt_uint8_t *)send_buf, 5000) == HAL_OK);
                result = message_length;
            }
            else {
                result =1;
            }
        }
        else if (recv_buf)
        {
            qspi_send_cmd(qspi_message);
            /*rx不需要判断长度*/
            RT_ASSERT(HAL_QSPI_Receive(&hqspi, (rt_uint8_t *)recv_buf, 5000) == HAL_OK);
            result = message_length;
        }
    }
    else {/*large length, use dma*/
        RT_ASSERT(message_length <= DMA_SIZE); /*now only support dma length < 8192 bytes*/

        if (send_buf)
        {
            qspi_send_cmd(qspi_message);
            if (message_length != 0) /*只有tx需要判断长度*/
            {
                rt_memcpy(trx_buffer, send_buf, message_length);
                RT_ASSERT(HAL_QSPI_Transmit_DMA(&hqspi, (rt_uint8_t *)trx_buffer) == HAL_OK);

                /*wait dma finish*/
                RT_ASSERT(rt_completion_wait(&qspi_cpt, 1000) == HAL_OK);
                result = message_length;
            }
            else {
                result =1; // 没有数据要发送，但命令已成功发送
            }
        }
        else if (recv_buf)
        {
            qspi_send_cmd(qspi_message);
            /*rx不需要判断长度*/
            RT_ASSERT(HAL_QSPI_Receive_DMA(&hqspi, (rt_uint8_t *)trx_buffer) == HAL_OK);

            /*wait dma finish*/
            RT_ASSERT(rt_completion_wait(&qspi_cpt, 1000) == HAL_OK);

            rt_memcpy(recv_buf, trx_buffer, message_length);
            result = message_length;
        }
    }

__exit:
    return result;
}

static rt_err_t qspi_configure(struct rt_spi_device *device, struct rt_spi_configuration *configuration)
{
    MX_MDMA_Init();
    MX_QUADSPI_Init();

    return RT_EOK;
}

static const struct rt_spi_ops stm32_qspi_ops =
{
    .configure = qspi_configure,
    .xfer = qspixfer,
};



rt_err_t rt_hw_qspi_device_attach(const char *bus_name, const char *device_name, rt_base_t cs_pin, rt_uint8_t data_line_width, void (*enter_qspi_mode)(), void (*exit_qspi_mode)())
{
    struct rt_qspi_device *qspi_device = RT_NULL;
    rt_err_t result = RT_EOK;

    RT_ASSERT(bus_name != RT_NULL);
    RT_ASSERT(device_name != RT_NULL);
    RT_ASSERT(data_line_width == 1 || data_line_width == 2 || data_line_width == 4);

    qspi_device = (struct rt_qspi_device *)rt_malloc(sizeof(struct rt_qspi_device));
    RT_ASSERT(qspi_device != RT_NULL);

    qspi_device->enter_qspi_mode = enter_qspi_mode;
    qspi_device->exit_qspi_mode = exit_qspi_mode;
    qspi_device->config.qspi_dl_width = data_line_width;

#ifdef BSP_QSPI_USING_SOFTCS
    result = rt_spi_bus_attach_device_cspin(&qspi_device->parent, device_name, bus_name, cs_pin, RT_NULL);
#else
    result = rt_spi_bus_attach_device_cspin(&qspi_device->parent, device_name, bus_name, PIN_NONE, RT_NULL);
#endif /* BSP_QSPI_USING_SOFTCS */

    return  result;
}




void HAL_QSPI_TxCpltCallback(QSPI_HandleTypeDef *hqspi)
{
    rt_completion_done(&qspi_cpt);
}

void HAL_QSPI_RxCpltCallback(QSPI_HandleTypeDef *hqspi)
{
    rt_completion_done(&qspi_cpt);
}



static int rt_hw_qspi_bus_init(void)
{
    rt_err_t result;

    rt_completion_init(&qspi_cpt);
    result = rt_qspi_bus_register(&qspi_bus, "qspi1", &stm32_qspi_ops);
    RT_ASSERT(result == RT_EOK);

    return result;
}
INIT_BOARD_EXPORT(rt_hw_qspi_bus_init);








/**
  * @brief QUADSPI Initialization Function
  * @param None
  * @retval None
  */
 static void MX_QUADSPI_Init(void)
 {

   /* USER CODE BEGIN QUADSPI_Init 0 */

   /* USER CODE END QUADSPI_Init 0 */

   /* USER CODE BEGIN QUADSPI_Init 1 */

   /* USER CODE END QUADSPI_Init 1 */
   /* QUADSPI parameter configuration*/
   hqspi.Instance = QUADSPI;
   hqspi.Init.ClockPrescaler = 16;
   hqspi.Init.FifoThreshold = 4;
   hqspi.Init.SampleShifting = QSPI_SAMPLE_SHIFTING_HALFCYCLE;
   hqspi.Init.FlashSize = 25;
   hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_4_CYCLE;
   hqspi.Init.ClockMode = QSPI_CLOCK_MODE_0;
   hqspi.Init.FlashID = QSPI_FLASH_ID_1;
   hqspi.Init.DualFlash = QSPI_DUALFLASH_DISABLE;
   if (HAL_QSPI_Init(&hqspi) != HAL_OK)
   {
     Error_Handler();
   }
   /* USER CODE BEGIN QUADSPI_Init 2 */

   /* USER CODE END QUADSPI_Init 2 */

 }
//
// /**
//   * @brief QSPI MSP Initialization
//   * This function configures the hardware resources used in this example
//   * @param hqspi: QSPI handle pointer
//   * @retval None
//   */
//  void HAL_QSPI_MspInit(QSPI_HandleTypeDef* hqspi)
//  {
//    GPIO_InitTypeDef GPIO_InitStruct = {0};
//    RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
//    if(hqspi->Instance==QUADSPI)
//    {
//      /* USER CODE BEGIN QUADSPI_MspInit 0 */
//
//      /* USER CODE END QUADSPI_MspInit 0 */
//
//    /** Initializes the peripherals clock
//    */
//      PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_QSPI;
//      PeriphClkInitStruct.QspiClockSelection = RCC_QSPICLKSOURCE_D1HCLK;
//      if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
//      {
//        Error_Handler();
//      }
//
//      /* Peripheral clock enable */
//      __HAL_RCC_QSPI_CLK_ENABLE();
//
//      __HAL_RCC_GPIOG_CLK_ENABLE();
//      __HAL_RCC_GPIOF_CLK_ENABLE();
//      /**QUADSPI GPIO Configuration
//      PG6     ------> QUADSPI_BK1_NCS
//      PF6     ------> QUADSPI_BK1_IO3
//      PF7     ------> QUADSPI_BK1_IO2
//      PF8     ------> QUADSPI_BK1_IO0
//      PF10     ------> QUADSPI_CLK
//      PF9     ------> QUADSPI_BK1_IO1
//      */
//      GPIO_InitStruct.Pin = GPIO_PIN_6;
//      GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
//      GPIO_InitStruct.Pull = GPIO_PULLUP;
//      GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
//      GPIO_InitStruct.Alternate = GPIO_AF10_QUADSPI;
//      HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
//
//      GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_10;
//      GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
//      GPIO_InitStruct.Pull = GPIO_NOPULL;
//      GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
//      GPIO_InitStruct.Alternate = GPIO_AF9_QUADSPI;
//      HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
//
//      GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
//      GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
//      GPIO_InitStruct.Pull = GPIO_NOPULL;
//      GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
//      GPIO_InitStruct.Alternate = GPIO_AF10_QUADSPI;
//      HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
//
//      /* QUADSPI MDMA Init */
//      /* QUADSPI_FIFO_TH Init */
//      hmdma_quadspi_fifo_th.Instance = MDMA_Channel0;
//      hmdma_quadspi_fifo_th.Init.Request = MDMA_REQUEST_QUADSPI_FIFO_TH;
//      hmdma_quadspi_fifo_th.Init.TransferTriggerMode = MDMA_BUFFER_TRANSFER;
//      hmdma_quadspi_fifo_th.Init.Priority = MDMA_PRIORITY_LOW;
//      hmdma_quadspi_fifo_th.Init.Endianness = MDMA_LITTLE_ENDIANNESS_PRESERVE;
//      hmdma_quadspi_fifo_th.Init.SourceInc = MDMA_SRC_INC_BYTE;
//      hmdma_quadspi_fifo_th.Init.DestinationInc = MDMA_DEST_INC_DISABLE;
//      hmdma_quadspi_fifo_th.Init.SourceDataSize = MDMA_SRC_DATASIZE_BYTE;
//      hmdma_quadspi_fifo_th.Init.DestDataSize = MDMA_DEST_DATASIZE_BYTE;
//      hmdma_quadspi_fifo_th.Init.DataAlignment = MDMA_DATAALIGN_PACKENABLE;
//      hmdma_quadspi_fifo_th.Init.BufferTransferLength = 16;
//      hmdma_quadspi_fifo_th.Init.SourceBurst = MDMA_SOURCE_BURST_SINGLE;
//      hmdma_quadspi_fifo_th.Init.DestBurst = MDMA_DEST_BURST_SINGLE;
//      hmdma_quadspi_fifo_th.Init.SourceBlockAddressOffset = 0;
//      hmdma_quadspi_fifo_th.Init.DestBlockAddressOffset = 0;
//      if (HAL_MDMA_Init(&hmdma_quadspi_fifo_th) != HAL_OK)
//      {
//        Error_Handler();
//      }
//
//      if (HAL_MDMA_ConfigPostRequestMask(&hmdma_quadspi_fifo_th, 0, 0) != HAL_OK)
//      {
//        Error_Handler();
//      }
//
//      __HAL_LINKDMA(hqspi,hmdma,hmdma_quadspi_fifo_th);
//
//      /* QUADSPI interrupt Init */
//      HAL_NVIC_SetPriority(QUADSPI_IRQn, 0, 0);
//      HAL_NVIC_EnableIRQ(QUADSPI_IRQn);
//      /* USER CODE BEGIN QUADSPI_MspInit 1 */
//
//      /* USER CODE END QUADSPI_MspInit 1 */
//
//    }
//
//  }
//
//  /**
//    * @brief QSPI MSP De-Initialization
//    * This function freeze the hardware resources used in this example
//    * @param hqspi: QSPI handle pointer
//    * @retval None
//    */
//  void HAL_QSPI_MspDeInit(QSPI_HandleTypeDef* hqspi)
//  {
//    if(hqspi->Instance==QUADSPI)
//    {
//      /* USER CODE BEGIN QUADSPI_MspDeInit 0 */
//
//      /* USER CODE END QUADSPI_MspDeInit 0 */
//      /* Peripheral clock disable */
//      __HAL_RCC_QSPI_CLK_DISABLE();
//
//      /**QUADSPI GPIO Configuration
//      PG6     ------> QUADSPI_BK1_NCS
//      PF6     ------> QUADSPI_BK1_IO3
//      PF7     ------> QUADSPI_BK1_IO2
//      PF8     ------> QUADSPI_BK1_IO0
//      PF10     ------> QUADSPI_CLK
//      PF9     ------> QUADSPI_BK1_IO1
//      */
//      HAL_GPIO_DeInit(GPIOG, GPIO_PIN_6);
//
//      HAL_GPIO_DeInit(GPIOF, GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_8|GPIO_PIN_10
//                            |GPIO_PIN_9);
//
//      /* QUADSPI MDMA DeInit */
//      HAL_MDMA_DeInit(hqspi->hmdma);
//
//      /* QUADSPI interrupt DeInit */
//      HAL_NVIC_DisableIRQ(QUADSPI_IRQn);
//      /* USER CODE BEGIN QUADSPI_MspDeInit 1 */
//
//      /* USER CODE END QUADSPI_MspDeInit 1 */
//    }
//
//  }


/**
  * Enable MDMA controller clock
  */
 static void MX_MDMA_Init(void)
 {

   /* MDMA controller clock enable */
   __HAL_RCC_MDMA_CLK_ENABLE();
   /* Local variables */

   /* MDMA interrupt initialization */
   /* MDMA_IRQn interrupt configuration */
   HAL_NVIC_SetPriority(MDMA_IRQn, 0, 0);
   HAL_NVIC_EnableIRQ(MDMA_IRQn);

 }


 void QUADSPI_IRQHandler(void)
 {
     rt_interrupt_enter();
     HAL_QSPI_IRQHandler(&hqspi);
     rt_interrupt_leave();
 }

 void MDMA_IRQHandler(void)
 {
     rt_interrupt_enter();
     HAL_MDMA_IRQHandler(&hmdma_quadspi_fifo_th);
     rt_interrupt_leave();
 }


#endif /* BSP_USING_QSPI */
#endif /* RT_USING_QSPI */


