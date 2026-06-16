/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-08     PC       the first version
 */
#include <param.h>
#include <rtthread.h>
#include <rtdevice.h>


#include <string.h>

/* 全局参数表 */
extern param_group_t __param_table[];
extern int __param_group_num;

/* 修改后的参数获取函数 */
param_t* param_get_by_full_name(const char* group_name, const char* param_name)
{
    param_t* p;
    param_group_t* gp = __param_table;

    for (int i = 0; i < __param_group_num; i++) {
        p = gp->param_list;

        if (strcmp(group_name, gp->name) == 0) {
            for (int j = 0; j < gp->param_num; j++) {
                if (strcmp(param_name, p->name) == 0) {
                    return p;
                }
                p++;
            }
        }
        gp++;
    }

    return NULL;
}

EfErrCode param_set_float(const char* group_name, const char* param_name, float value)
{
    /* 构造存储键名: "group_name.param_name" */
    char key[64];
    rt_snprintf(key, sizeof(key), "%s_%s", group_name, param_name);

    /* 写入Flash */
    return ef_set_env_blob(key, &value, sizeof(float));
}


EfErrCode param_get_float(const char* group_name, const char* param_name, float* out_val)
{
    /* 构造存储键名: "group_name.param_name" */
    char key[64];
    rt_snprintf(key, sizeof(key), "%s_%s", group_name, param_name);
    /* 从Flash读取 */
    return ef_get_env_blob(key, out_val, sizeof(float), NULL);
}

