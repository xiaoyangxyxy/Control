/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-11     PC       the first version
 */
#ifndef MODEL_INS_INS_INTERFACE_H_
#define MODEL_INS_INS_INTERFACE_H_
#include <rtthread.h>
#include <rtdevice.h>
// #include "fmt_def.h"



typedef struct {
    uint32_t period;
    char* info;
} model_info_t;
extern model_info_t ins_model_info;

void ins_interface_step(uint32_t timestamp);
void ins_interface_init(void);



#endif /* MODEL_INS_INS_INTERFACE_H_ */
