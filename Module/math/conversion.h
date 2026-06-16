/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-04     PC       the first version
 */
#ifndef MODULE_MATH_CONVERSION_H_
#define MODULE_MATH_CONVERSION_H_

#include <rtthread.h>
#include <rtdevice.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RAD2DEG(u) ((u)*180.0f / PI)
#define DEG2RAD(u) ((u)*PI / 180.0f)

void Msb2Lsb(uint8_t* data, uint8_t bytes);
int16_t int16_t_from_bytes(uint8_t bytes[]);

#ifdef __cplusplus
}
#endif


#endif /* MODULE_MATH_CONVERSION_H_ */
