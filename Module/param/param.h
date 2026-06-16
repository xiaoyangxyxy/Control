/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2025-05-08     PC       the first version
 */
#ifndef MODULE_PARAM_PARAM_H_
#define MODULE_PARAM_PARAM_H_

#include <rtthread.h>
#include <easyflash.h>

#include <string.h>

typedef enum {
    PARAM_TYPE_INT8 = 0,
    PARAM_TYPE_UINT8,
    PARAM_TYPE_INT16,
    PARAM_TYPE_UINT16,
    PARAM_TYPE_INT32,
    PARAM_TYPE_UINT32,
    PARAM_TYPE_FLOAT,
    PARAM_TYPE_DOUBLE,
    PARAM_TYPE_UNKNOWN = 0xFF
}param_type_t;

typedef struct param_t {
    const char* name;            // 参数名
    param_type_t type;           // 参数类型
    union {
        float f;
        int32_t i;
    } val;                       // 当前值
    union {
        float f;
        int32_t i;
    } dval;                      // 默认值
    bool read_only;              // 是否只读
    void* linked_var_list[2];    // 关联变量
} param_t;

typedef struct {
    const char* name;            // 组名
    size_t param_num;            // 参数数量
    param_t* param_list;         // 参数列表
} param_group_t;


#define PARAM_FLOAT(_name, _default, _readonly) \
    {                                           \
        .name = #_name,                         \
        .type = PARAM_TYPE_FLOAT,               \
        .val.f = _default,                      \
        .dval.f = _default,                     \
        .read_only = _readonly,                 \
        .linked_var_list = { NULL, NULL }       \
    }

#define PARAM_GROUP_DEFINE(_name, _param_list)  \
    param_group_t __param_group_##_name = {     \
        .name = #_name,                         \
        .param_num = sizeof(_param_list) / sizeof(param_t), \
        .param_list = _param_list               \
    }
#define PARAM_SET_FLOAT(_group, _name, _val) \
    param_set_float(#_group, #_name, _val)

#define PARAM_GET_FLOAT(_group, _name, _out) \
    param_get_float(#_group, #_name, _out)

EfErrCode param_get_float(const char* group_name, const char* param_name, float* out_val);
EfErrCode param_set_float(const char* group_name, const char* param_name, float value);
#define CALIB  PARAM_GROUP_CALIB  // 兼容旧代码




#endif /* MODULE_PARAM_PARAM_H_ */
