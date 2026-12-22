#ifndef INTERFACE_H
#define INTERFACE_H

#pragma pack(push, 1) // 使用1字节对齐
// 基本类型定义
typedef double real_T;
typedef float real32_T;
typedef unsigned short uint16_T;
typedef signed char int8_T;
typedef unsigned char boolean_T;
typedef int int32_T;
typedef unsigned char uint8_T;


typedef struct  {

    real_T pwms[8];                      /* '<Root>/pwms' */
} ExtY_FCS_PWMS_T;


typedef struct {
  real_T states_lat;
  real_T states_lon;
  real32_T states_height;
  real32_T states_Vx_GS;
  real32_T states_Vy_GS;
  real32_T states_Vz_GS;
  real32_T states_p;
  real32_T states_q;
  real32_T states_r;
  real32_T states_phi;
  real32_T states_theta;
  real32_T states_psi;
}ExtY_FCS_STATES_T;


// 子结构体定义 - DATACTRL部分
typedef struct  {

    // ailOutLoop展开
    real32_T dataCtrl_n_ailOutLoop_dY_delta;
    real32_T dataCtrl_n_ailOutLoop_Vy_dY2Vy;
    real32_T dataCtrl_n_ailOutLoop_Vy_var;
    real32_T dataCtrl_n_ailOutLoop_Vy_delta;
    real32_T dataCtrl_n_ailOutLoop_Vy_P;
    real32_T dataCtrl_n_ailOutLoop_Vy_Int;
    real32_T dataCtrl_n_ailOutLoop_Vy_D;
    real32_T dataCtrl_n_ailOutLoop_ail_ffc;

    // ailInLoop展开
    real32_T dataCtrl_n_ailInLoop_ail_trim;
    real32_T dataCtrl_n_ailInLoop_phi_trim;
    real32_T dataCtrl_n_ailInLoop_phi_var;
    real32_T dataCtrl_n_ailInLoop_delta_phi;
    real32_T dataCtrl_n_ailInLoop_phi_P;
    real32_T dataCtrl_n_ailInLoop_phi_D;
    real32_T dataCtrl_n_ailInLoop_ail_fbc;
    real32_T dataCtrl_n_ailInLoop_ail_law_out;

    // eleOutLoop展开
    real32_T dataCtrl_n_eleOutLoop_dX_delta;
    real32_T dataCtrl_n_eleOutLoop_Vx_dX2Vx;
    real32_T dataCtrl_n_eleOutLoop_Vx_var;
    real32_T dataCtrl_n_eleOutLoop_Vx_delta;
    real32_T dataCtrl_n_eleOutLoop_Vx_P;
    real32_T dataCtrl_n_eleOutLoop_Vx_Int;
    real32_T dataCtrl_n_eleOutLoop_Vx_D;
    real32_T dataCtrl_n_eleOutLoop_ele_ffc;

    // EleInLoop展开
    real32_T dataCtrl_n_EleInLoop_theta_trim;
    real32_T dataCtrl_n_EleInLoop_ele_trim;
    real32_T dataCtrl_n_EleInLoop_theta_var;
    real32_T dataCtrl_n_EleInLoop_delta_theta;
    real32_T dataCtrl_n_EleInLoop_theta_P;
    real32_T dataCtrl_n_EleInLoop_theta_D;
    real32_T dataCtrl_n_EleInLoop_ele_fbc;
    real32_T dataCtrl_n_EleInLoop_ele_law_out;

    // RudOutLoop展开
    real32_T dataCtrl_n_RudOutLoop_psi_dy;
    real32_T dataCtrl_n_RudOutLoop_psi_delta;
    real32_T dataCtrl_n_RudOutLoop_R_dPsi2R;

    // rudInLoop展开
    real32_T dataCtrl_n_rudInLoop_rud_trim;
    real32_T dataCtrl_n_rudInLoop_R_var;
    real32_T dataCtrl_n_rudInLoop_dR_delta;
    real32_T dataCtrl_n_rudInLoop_R_P;
    real32_T dataCtrl_n_rudInLoop_R_Int;
    real32_T dataCtrl_n_rudInLoop_rud_fbc;
    real32_T dataCtrl_n_rudInLoop_rud_law_out;

    // colOutLoop展开
    real32_T dataCtrl_n_colOutLoop_H_delta;
    real32_T dataCtrl_n_colOutLoop_Hdot_dH2Vz;
    real32_T dataCtrl_n_colOutLoop_Hdot_var;
    real32_T dataCtrl_n_colOutLoop_Hdot_delta;
    real32_T dataCtrl_n_colOutLoop_Hdot_P;
    real32_T dataCtrl_n_colOutLoop_Hdot_Int;
    real32_T dataCtrl_n_colOutLoop_Hdot_D;
    real32_T dataCtrl_n_colOutLoop_col_fbc;

    // colInLoop展开
    real32_T dataCtrl_n_colInLoop_col_Vx;
    real32_T dataCtrl_n_colInLoop_col_law;
    real32_T dataCtrl_n_colInLoop_col_law_out;
} ExtY_FCS_DATACTRL_T;


typedef struct  {

    // TokenMode展开
    int8_T GNCBus_TokenMode_OnSky;
    int8_T GNCBus_TokenMode_Ctrl_Mode;
    int8_T GNCBus_TokenMode_Pre_CMD;
    int8_T GNCBus_TokenMode_rud_state;
    int8_T GNCBus_TokenMode_ail_state;
    int8_T GNCBus_TokenMode_ele_state;
    int8_T GNCBus_TokenMode_col_state;
    int8_T GNCBus_TokenMode_nav_guid;
    int8_T GNCBus_TokenMode_cmd_guid;
    int8_T GNCBus_TokenMode_mode_guid;
    int8_T GNCBus_TokenMode_step_guid;
    int8_T GNCBus_TokenMode_mode_nav;
    int8_T GNCBus_TokenMode_token_nav;
    int8_T GNCBus_TokenMode_step_nav;
    int8_T GNCBus_TokenMode_mode_vert;
    int8_T GNCBus_TokenMode_token_vert;
    int8_T GNCBus_TokenMode_step_vert;

    // FtbOpt展开
    real32_T GNCBus_FtbOpt_ele_opt;
    real32_T GNCBus_FtbOpt_ail_opt;
    real32_T GNCBus_FtbOpt_rud_opt;
    real32_T GNCBus_FtbOpt_col_opt;
    real32_T GNCBus_FtbOpt_R_opt;
    real32_T GNCBus_FtbOpt_Vx_opt;
    real32_T GNCBus_FtbOpt_Vy_opt;
    real32_T GNCBus_FtbOpt_coldt_opt;
    real32_T GNCBus_FtbOpt_col0_opt;
    int8_T GNCBus_FtbOpt_Ftb_Switch;

    // SrcValue展开
    int8_T GNCBus_SrcValue_ac_SrcCmdV;
    int8_T GNCBus_SrcValue_SrcV_fus;

    // MixValue展开
    real32_T GNCBus_MixValue_col_mix;
    real32_T GNCBus_MixValue_phi_mix;
    real32_T GNCBus_MixValue_Vx_mix;
    real32_T GNCBus_MixValue_dX_mix;
    real32_T GNCBus_MixValue_theta_mix;
    real32_T GNCBus_MixValue_Vy_mix;
    real32_T GNCBus_MixValue_dY_mix;
    real32_T GNCBus_MixValue_psi_mix;
    real32_T GNCBus_MixValue_Hdot_mix;
    real32_T GNCBus_MixValue_height_mix;

    // CmdValue展开
    real32_T GNCBus_CmdValue_phi_cmd;
    real32_T GNCBus_CmdValue_Hdot_cmd;
    real32_T GNCBus_CmdValue_R_cmd;
    real32_T GNCBus_CmdValue_psi_cmd;
    real32_T GNCBus_CmdValue_Vx_cmd;
    real32_T GNCBus_CmdValue_Vy_cmd;
    real32_T GNCBus_CmdValue_height_cmd;

    // VarValue展开
    real32_T GNCBus_VarValue_psi_var;
    real32_T GNCBus_VarValue_height_var;
    real32_T GNCBus_VarValue_dX_var;
    real32_T GNCBus_VarValue_dY_var;

    // TrimValue展开
    real32_T GNCBus_TrimValue_Vx_trim;
    real32_T GNCBus_TrimValue_col_trim;
    real32_T GNCBus_TrimValue_col_autotrim;

    // ParamsLMT展开
    real32_T GNCBus_ParamsLMT_Vx_LMT;
    real32_T GNCBus_ParamsLMT_Vy_LMT;
    real32_T GNCBus_ParamsLMT_R_LMT;
    real32_T GNCBus_ParamsLMT_Hdot_ILmt;
    real32_T GNCBus_ParamsLMT_Hdot_UpLMT;
    real32_T GNCBus_ParamsLMT_Hdot_DownLMT;
    real32_T GNCBus_ParamsLMT_R_FLYTURN;
    real32_T GNCBus_ParamsLMT_R_unit;
    real32_T GNCBus_ParamsLMT_Hdot_unit;
    real32_T GNCBus_ParamsLMT_Vx_unit;
    real32_T GNCBus_ParamsLMT_Vy_unit;

    // AcValue展开
    real32_T GNCBus_AcValue_ac_dY;
    real32_T GNCBus_AcValue_ac_dX;
    real32_T GNCBus_AcValue_ac_dPsi;
    real32_T GNCBus_AcValue_ac_dL;

    // HoverValue展开
    real_T GNCBus_HoverValue_lon_hov;
    real_T GNCBus_HoverValue_lat_hov;
    int8_T GNCBus_HoverValue_IsHovStatus_hov;

    // HomeValue展开
    real_T GNCBus_HomeValue_lon_home;
    real_T GNCBus_HomeValue_lat_home;
}ExtY_FCS_GNCBUS_T;


typedef struct {
    uint8_T AvoiFlag_LaserRadar_Enabled;
    uint8_T AvoiFlag_AvoidanceFlag;
    uint8_T AvoiFlag_GuideFlag;
}ExtY_FCS_AVOIFLAG_T;


// DATAGCS结构体定义 - 地面站命令数据
typedef struct {
    int32_T Tele_GCS_CmdIdx;
    int32_T Tele_GCS_Mission;
    real32_T Tele_GCS_Val;
    int8_T Tele_GCS_com_GCS_fail;
} ExtY_FCS_DATAGCS_T;


// ac_aim2AB 航迹结构体定义 - 期望航迹
typedef struct {
    real_T ac_aim2AB_lon;
    real_T ac_aim2AB_lat;
    real32_T ac_aim2AB_psi;
    real32_T ac_aim2AB_alt;
    real32_T ac_aim2AB_len;
    real32_T ac_aim2AB_rad;
    real32_T ac_aim2AB_Vx2nextdot;
    int8_T ac_aim2AB_next_num;
    int8_T ac_aim2AB_next_dot;
    uint8_T ac_aim2AB_type_dot;
    uint8_T ac_aim2AB_clockwise_WP;
    real32_T ac_aim2AB_R_WP;
    uint8_T ac_aim2AB_type_WP;
    uint8_T ac_aim2AB_Num_type_WP;
    real32_T ac_aim2AB_dL_WP;
    uint8_T ac_aim2AB_Vx_type;
    uint8_T ac_aim2AB_TTC_Fault_Mode;
    uint8_T ac_aim2AB_deltaY_ctrl;
    uint8_T ac_aim2AB_turn_type;
    uint8_T ac_aim2AB_Inv_type;
    uint8_T ac_aim2AB_type_line;
} ExtY_FCS_LINESTRUC_ac_aim2AB_T;


// acAB 航迹结构体定义 - 当前航迹
typedef struct {
    real_T acAB_lon;
    real_T acAB_lat;
    real32_T acAB_psi;
    real32_T acAB_alt;
    real32_T acAB_len;
    real32_T acAB_rad;
    real32_T acAB_Vx2nextdot;
    int8_T acAB_next_num;
    int8_T acAB_next_dot;
    uint8_T acAB_type_dot;
    uint8_T acAB_clockwise_WP;
    real32_T acAB_R_WP;
    uint8_T acAB_type_WP;
    uint8_T acAB_Num_type_WP;
    real32_T acAB_dL_WP;
    uint8_T acAB_Vx_type;
    uint8_T acAB_TTC_Fault_Mode;
    uint8_T acAB_deltaY_ctrl;
    uint8_T acAB_turn_type;
    uint8_T acAB_Inv_type;
    uint8_T acAB_type_line;
} ExtY_FCS_LINESTRUC_acAB_T;


// PARAM结构体定义 - 参数/时间戳
typedef struct {
    real32_T ParamAil_F_KaPHI;
    real32_T ParamAil_F_KaP;
    real32_T ParamAil_F_KaY;
    real32_T ParamAil_F_IaY;
    real32_T ParamAil_F_KaVy;
    real32_T ParamAil_F_IaVy;
    real32_T ParamAil_F_KaAy;
    real32_T ParamAil_YaccLMT;

    real32_T ParamEle_F_KeTHETA;
    real32_T ParamEle_F_KeQ;
    real32_T ParamEle_F_KeX;
    real32_T ParamEle_F_IeX;
    real32_T ParamEle_F_KeVx;
    real32_T ParamEle_F_IeVx;
    real32_T ParamEle_F_KeAx;
    real32_T ParamEle_XaccLMT;

    real32_T ParamRud_F_KrR;
    real32_T ParamRud_F_IrR;
    real32_T ParamRud_F_KrAy;
    real32_T ParamRud_F_KrPSI;

    real32_T ParamH_F_KcH;
    real32_T ParamH_F_IcH;
    real32_T ParamH_F_KcHdot;
    real32_T ParamH_F_IcHdot;
    real32_T ParamH_F_KcAz;

    real32_T ParamRPM_F_KgRPM;
    real32_T ParamRPM_F_IgRPM;
    real32_T ParamScale_F_scale_factor;

    real32_T ParamGuide_Hground;
    real32_T ParamGuide_AutoTakeoffHcmd;
} ExtY_FCS_PARAM_T;


// ESC电机参数结构体定义
typedef struct {
    int32_T esc1_error_count;
    int32_T esc2_error_count;
    int32_T esc3_error_count;
    int32_T esc4_error_count;
    int32_T esc5_error_count;
    int32_T esc6_error_count;
    int32_T esc1_rpm;
    int32_T esc2_rpm;
    int32_T esc3_rpm;
    int32_T esc4_rpm;
    int32_T esc5_rpm;
    int32_T esc6_rpm;
    uint8_T esc1_power_rating_pct;
    uint8_T esc2_power_rating_pct;
    uint8_T esc3_power_rating_pct;
    uint8_T esc4_power_rating_pct;
    uint8_T esc5_power_rating_pct;
    uint8_T esc6_power_rating_pct;
} ExtY_FCS_ESC_T;


#pragma pack(pop)

#endif // INTERFACE_H
