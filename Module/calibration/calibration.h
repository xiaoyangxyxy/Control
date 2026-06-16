/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-08     PC       the first version
 */
#ifndef MODULE_CALIBRATION_CALIBRATION_H_
#define MODULE_CALIBRATION_CALIBRATION_H_
//#include "calibration_types.h"
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

/* Function Declarations */
extern void calibration_initialize(void);
extern void calibration_terminate(void);
extern void ellipsoid_fit_solve(const double v[9], creal_T mat[9], double bias[3],
                                double u[9], creal_T radii[3]);
extern void ellipsoid_fit_step(double x, double y, double z, const double v[9],
                               const double P[81], double R, double next_v[9], double next_P[81]);


#endif /* MODULE_CALIBRATION_CALIBRATION_H_ */
