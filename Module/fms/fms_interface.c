//
// Created by PC on 2025/10/17.
//
#include "uMCN.h"
#include "fms_interface.h"

#include "FMS.h"
#include "fms_types.h"

MCN_DECLARE(pilot_cmd);
MCN_DECLARE(auto_ctrl_target);
MCN_DECLARE(ins_output);
MCN_DECLARE(control_output);

MCN_DEFINE(fms_output, sizeof(FMS_Out_Bus));


model_info_t fms_model_info;

static McnNode_t pilot_cmd_nod;

model_info_t fms_model_info;
static McnNode_t ins_out_nod;
static McnNode_t control_out_nod;
static McnNode_t auto_ctrl_target_nod;


void fms_interface_step(uint32_t timestamp)
{
    if (pilot_cmd_nod!=RT_NULL&&mcn_poll(pilot_cmd_nod)) {
        mcn_copy(MCN_HUB(pilot_cmd), pilot_cmd_nod, &FMS_U.Pilot_Cmd);
        FMS_U.Pilot_Cmd.timestamp = timestamp;
    }
    if (auto_ctrl_target_nod!=RT_NULL&&mcn_poll(auto_ctrl_target_nod)) {
        mcn_copy(MCN_HUB(auto_ctrl_target),auto_ctrl_target_nod,&FMS_U.Auto_Target);
        FMS_U.Auto_Target.timestamp = timestamp;
    }

    FMS_step();

    mcn_publish(MCN_HUB(fms_output), &FMS_Y.FMS_Out);
}
void fms_interface_init(void)
{
    fms_model_info.period = 10U;

    mcn_advertise(MCN_HUB(fms_output), NULL);
    pilot_cmd_nod  = mcn_subscribe(MCN_HUB(pilot_cmd), NULL,NULL);
    pilot_cmd_nod = mcn_subscribe(MCN_HUB(pilot_cmd), NULL,NULL);
    auto_ctrl_target_nod = mcn_subscribe(MCN_HUB(auto_ctrl_target), NULL, NULL);

    ins_out_nod      = mcn_subscribe(MCN_HUB(ins_output), NULL,NULL);
    control_out_nod  = mcn_subscribe(MCN_HUB(control_output), NULL,NULL);
}