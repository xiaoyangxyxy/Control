/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-08     PC       the first version
 */
#ifndef MODULE_CALIBRATION_RT_NONFINITE_H_
#define MODULE_CALIBRATION_RT_NONFINITE_H_
    #include "rtwtypes.h"
    #include <stddef.h>

extern real_T rtInf;
extern real_T rtMinusInf;
extern real_T rtNaN;
extern real32_T rtInfF;
extern real32_T rtMinusInfF;
extern real32_T rtNaNF;
extern void rt_InitInfAndNaN_(size_t realSize);
extern boolean_T rtIsInf_(real_T value);
extern boolean_T rtIsInfF_(real32_T value);
extern boolean_T rtIsNaN_(real_T value);
extern boolean_T rtIsNaNF_(real32_T value);
typedef struct {
    struct {
        uint32_T wordH;
        uint32_T wordL;
    } words;
} BigEndianIEEEDouble;

typedef struct {
    struct {
        uint32_T wordL;
        uint32_T wordH;
    } words;
} LittleEndianIEEEDouble;

typedef struct {
    union {
        real32_T wordLreal;
        uint32_T wordLuint;
    } wordL;
} IEEESingle;


#endif /* MODULE_CALIBRATION_RT_NONFINITE_H_ */
