/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_SAC_DataCollection.h
 *
 * Code generated for Simulink model 'Furuta_Hardware_SAC_DataCollection'.
 *
 * Model version                  : 1.64
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Nov 29 16:23:40 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Furuta_Hardware_SAC_DataCollection_h_
#define Furuta_Hardware_SAC_DataCollection_h_
#ifndef Furuta_Hardware_SAC_DataCollection_COMMON_INCLUDES_
#define Furuta_Hardware_SAC_DataCollection_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_extmode.h"
#include "sysran_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "MW_arduino_digitalio.h"
#include "MW_PWM.h"
#include "MW_ArduinoEncoder.h"
#endif                 /* Furuta_Hardware_SAC_DataCollection_COMMON_INCLUDES_ */

#include "Furuta_Hardware_SAC_DataCollection_types.h"
#include "multiword_types.h"
#include "rt_nonfinite.h"
#include "rtGetInf.h"
#include "rtGetNaN.h"
#include <math.h>
#include <stddef.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetFinalTime
#define rtmGetFinalTime(rtm)           ((rtm)->Timing.tFinal)
#endif

#ifndef rtmGetRTWExtModeInfo
#define rtmGetRTWExtModeInfo(rtm)      ((rtm)->extModeInfo)
#endif

#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

#ifndef rtmGetStopRequested
#define rtmGetStopRequested(rtm)       ((rtm)->Timing.stopRequestedFlag)
#endif

#ifndef rtmSetStopRequested
#define rtmSetStopRequested(rtm, val)  ((rtm)->Timing.stopRequestedFlag = (val))
#endif

#ifndef rtmGetStopRequestedPtr
#define rtmGetStopRequestedPtr(rtm)    (&((rtm)->Timing.stopRequestedFlag))
#endif

#ifndef rtmGetT
#define rtmGetT(rtm)                   ((rtm)->Timing.taskTime0)
#endif

#ifndef rtmGetTFinal
#define rtmGetTFinal(rtm)              ((rtm)->Timing.tFinal)
#endif

#ifndef rtmGetTPtr
#define rtmGetTPtr(rtm)                (&(rtm)->Timing.taskTime0)
#endif

#define Furuta_Hardware_SAC_DataCollection_M (Furuta_Hardware_SAC_DataColl_M)

/* Block signals (default storage) */
typedef struct {
  real32_T outT_f3_0_f1[64];
  real32_T outT_f5_0_f1[64];
  real_T Bias1[5];                     /* '<Root>/Bias1' */
  real32_T observations[5];
  real_T DataTypeConversion;           /* '<Root>/Data Type Conversion' */
  real_T Gain5;                        /* '<Root>/Gain5' */
  real_T Diff;                         /* '<S2>/Diff' */
  real_T DiscreteTransferFcn1;         /* '<Root>/Discrete Transfer Fcn1' */
  real_T Gain6;                        /* '<Root>/Gain6' */
  real_T Bias;                         /* '<Root>/Bias' */
  real_T Gain7;                        /* '<Root>/Gain7' */
  real_T Diff_h;                       /* '<S3>/Diff' */
  real_T DiscreteTransferFcn2;         /* '<Root>/Discrete Transfer Fcn2' */
  real_T Gain8;                        /* '<Root>/Gain8' */
  real_T UnitDelay;                    /* '<Root>/Unit Delay' */
  real_T TmpSignalConversionAtTAQSigLogg[5];
  /* '<Root>/TmpSignal ConversionAtTAQSigLogging_InsertedFor_Mux_at_outport_0Inport1' */
  real_T Gain4;                        /* '<Root>/Gain4' */
  real_T Relay;                        /* '<Root>/Relay' */
  real_T Switch;                       /* '<Root>/Switch' */
  real_T action;                       /* '<S7>/PolicyWrapper' */
  real_T d_data;
  real_T TSamp;                        /* '<S2>/TSamp' */
  real_T DataTypeConversion2;          /* '<Root>/Data Type Conversion2' */
  real_T TSamp_f;                      /* '<S3>/TSamp' */
  real_T DiscreteTransferFcn1_tmp;
  real_T DiscreteTransferFcn2_tmp;
  real_T v;
  real_T b_r;
  real_T x;
  int64m_T r;
  real32_T action_m;
  real32_T r_c;
  real32_T g_Data;
  real32_T d;
  real32_T outT_f3_0_f1_k;
  real32_T outT_f5_0_f1_c;
  int32_T Accumulate;                  /* '<S5>/Accumulate' */
  int32_T Accumulate_d;                /* '<S6>/Accumulate' */
  int32_T rtb_Quadratureencoder_l_b;
  int32_T i;
  int32_T d_data_tmp;
  int32_T dim1;
  int32_T i_p;
  int32_T k;
  int32_T i0_ub;
  int32_T k0_ub;
  int32_T j1;
  int32_T N2;
  int32_T k0;
  int32_T K2;
  int32_T i0;
  int32_T i_c;
  int32_T i_f;
  int32_T j;
  int32_T idxA;
  int32_T idxB;
  int32_T idxC;
  uint32_T u;
  uint32_T u1;
  int16_T SignedPWM;                   /* '<S4>/Signed PWM' */
} B_Furuta_Hardware_SAC_DataCol_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  c_rl_codegen_policy_rlContinu_T policy;/* '<S7>/PolicyWrapper' */
  codertarget_arduinobase_block_T obj; /* '<S4>/AIN2 GPIO14' */
  codertarget_arduinobase_block_T obj_l;/* '<S4>/AIN1 GPIO12' */
  codertarget_arduinobase_inter_T obj_n;/* '<S4>/PWM GPIO19' */
  codertarget_arduinobase_int_o_T obj_m;/* '<S6>/Quadrature encoder' */
  codertarget_arduinobase_int_o_T obj_h;/* '<S5>/Quadrature encoder' */
  rl_codegen_model_DLNetworkMod_T gobj_1;/* '<S7>/PolicyWrapper' */
  real_T UD_DSTATE;                    /* '<S2>/UD' */
  real_T DiscreteTransferFcn1_states;  /* '<Root>/Discrete Transfer Fcn1' */
  real_T UD_DSTATE_f;                  /* '<S3>/UD' */
  real_T DiscreteTransferFcn2_states;  /* '<Root>/Discrete Transfer Fcn2' */
  real_T UnitDelay_DSTATE;             /* '<Root>/Unit Delay' */
  int32_T Previouscount_DSTATE;        /* '<S5>/Previous count' */
  int32_T Previouscount_DSTATE_m;      /* '<S6>/Previous count' */
  uint32_T state_ia[625];              /* '<S7>/PolicyWrapper' */
  boolean_T Relay_Mode;                /* '<Root>/Relay' */
  boolean_T doneDoubleBufferReInit;    /* '<S7>/PolicyWrapper' */
  boolean_T policy_not_empty;          /* '<S7>/PolicyWrapper' */
} DW_Furuta_Hardware_SAC_DataCo_T;

/* Parameters (default storage) */
struct P_Furuta_Hardware_SAC_DataCol_T_ {
  real_T SACArmBias[5];                /* Variable: SACArmBias
                                        * Referenced by: '<Root>/Bias1'
                                        */
  real_T DiscreteDerivative_ICPrevScaled;
                              /* Mask Parameter: DiscreteDerivative_ICPrevScaled
                               * Referenced by: '<S2>/UD'
                               */
  real_T DiscreteDerivative1_ICPrevScale;
                              /* Mask Parameter: DiscreteDerivative1_ICPrevScale
                               * Referenced by: '<S3>/UD'
                               */
  real_T Constant_Value;               /* Expression: 0
                                        * Referenced by: '<Root>/Constant'
                                        */
  real_T Gain5_Gain;                   /* Expression: 1/deg2rad(30)
                                        * Referenced by: '<Root>/Gain5'
                                        */
  real_T TSamp_WtEt;                   /* Computed Parameter: TSamp_WtEt
                                        * Referenced by: '<S2>/TSamp'
                                        */
  real_T DiscreteTransferFcn1_NumCoef[2];/* Expression: [0.2 0]
                                          * Referenced by: '<Root>/Discrete Transfer Fcn1'
                                          */
  real_T DiscreteTransferFcn1_DenCoef[2];/* Expression: [1 -0.80]
                                          * Referenced by: '<Root>/Discrete Transfer Fcn1'
                                          */
  real_T DiscreteTransferFcn1_InitialSta;/* Expression: 0
                                          * Referenced by: '<Root>/Discrete Transfer Fcn1'
                                          */
  real_T Gain6_Gain;                   /* Expression: 1/5
                                        * Referenced by: '<Root>/Gain6'
                                        */
  real_T Constant2_Value;              /* Expression: 2*pi
                                        * Referenced by: '<Root>/Constant2'
                                        */
  real_T Bias_Bias;                    /* Expression: -pi
                                        * Referenced by: '<Root>/Bias'
                                        */
  real_T Gain7_Gain;                   /* Expression: 1/deg2rad(20)
                                        * Referenced by: '<Root>/Gain7'
                                        */
  real_T TSamp_WtEt_n;                 /* Computed Parameter: TSamp_WtEt_n
                                        * Referenced by: '<S3>/TSamp'
                                        */
  real_T DiscreteTransferFcn2_NumCoef[2];/* Expression: [0.2 0]
                                          * Referenced by: '<Root>/Discrete Transfer Fcn2'
                                          */
  real_T DiscreteTransferFcn2_DenCoef[2];/* Expression: [1 -0.8]
                                          * Referenced by: '<Root>/Discrete Transfer Fcn2'
                                          */
  real_T DiscreteTransferFcn2_InitialSta;/* Expression: 0
                                          * Referenced by: '<Root>/Discrete Transfer Fcn2'
                                          */
  real_T Gain8_Gain;                   /* Expression: 1/5
                                        * Referenced by: '<Root>/Gain8'
                                        */
  real_T UnitDelay_InitialCondition;   /* Expression: 0
                                        * Referenced by: '<Root>/Unit Delay'
                                        */
  real_T Gain4_Gain;                   /* Expression: 12
                                        * Referenced by: '<Root>/Gain4'
                                        */
  real_T Gain3_Gain;                   /* Expression: -1
                                        * Referenced by: '<Root>/Gain3'
                                        */
  real_T Relay_OnVal;                  /* Expression: -5*pi/180
                                        * Referenced by: '<Root>/Relay'
                                        */
  real_T Relay_OffVal;                 /* Expression: -20*pi/180
                                        * Referenced by: '<Root>/Relay'
                                        */
  real_T Relay_YOn;                    /* Expression: 1
                                        * Referenced by: '<Root>/Relay'
                                        */
  real_T Relay_YOff;                   /* Expression: 0
                                        * Referenced by: '<Root>/Relay'
                                        */
  real_T Saturation_UpperSat;          /* Expression: 12
                                        * Referenced by: '<Root>/Saturation'
                                        */
  real_T Saturation_LowerSat;          /* Expression: -12
                                        * Referenced by: '<Root>/Saturation'
                                        */
  real_T Gain2_Gain;                   /* Expression: 255/12
                                        * Referenced by: '<Root>/Gain2'
                                        */
  real_T Gain4_Gain_g;                 /* Expression: 1
                                        * Referenced by: '<S1>/Gain4'
                                        */
  real_T Bias1_Bias;                   /* Expression: 15
                                        * Referenced by: '<S1>/Bias1'
                                        */
  real_T Saturation_UpperSat_e;        /* Expression: 255
                                        * Referenced by: '<S4>/Saturation'
                                        */
  real_T Saturation_LowerSat_j;        /* Expression: -255
                                        * Referenced by: '<S4>/Saturation'
                                        */
  real_T Gain9_Gain;                   /* Expression: 1/255
                                        * Referenced by: '<Root>/Gain9'
                                        */
  int32_T Previouscount_InitialCondition;
                           /* Computed Parameter: Previouscount_InitialCondition
                            * Referenced by: '<S5>/Previous count'
                            */
  int32_T Previouscount_InitialConditio_m;
                          /* Computed Parameter: Previouscount_InitialConditio_m
                           * Referenced by: '<S6>/Previous count'
                           */
  int32_T CCWsign_Gain;                /* Computed Parameter: CCWsign_Gain
                                        * Referenced by: '<S5>/CCW sign'
                                        */
  int32_T CCWsign_Gain_o;              /* Computed Parameter: CCWsign_Gain_o
                                        * Referenced by: '<S6>/CCW sign'
                                        */
  int32_T Gain_Gain;                   /* Computed Parameter: Gain_Gain
                                        * Referenced by: '<Root>/Gain'
                                        */
  real32_T Gain1_Gain;                 /* Computed Parameter: Gain1_Gain
                                        * Referenced by: '<Root>/Gain1'
                                        */
  int16_T Constant_Value_m;            /* Computed Parameter: Constant_Value_m
                                        * Referenced by: '<S8>/Constant'
                                        */
  int16_T Constant_Value_o;            /* Computed Parameter: Constant_Value_o
                                        * Referenced by: '<S9>/Constant'
                                        */
  int16_T Motorpolarity_Gain;          /* Computed Parameter: Motorpolarity_Gain
                                        * Referenced by: '<S4>/Motor polarity'
                                        */
};

/* Real-time Model Data Structure */
struct tag_RTM_Furuta_Hardware_SAC_D_T {
  const char_T *errorStatus;
  RTWExtModeInfo *extModeInfo;

  /*
   * Sizes:
   * The following substructure contains sizes information
   * for many of the model attributes such as inputs, outputs,
   * dwork, sample times, etc.
   */
  struct {
    uint32_T checksums[4];
  } Sizes;

  /*
   * SpecialInfo:
   * The following substructure contains special information
   * related to other components that are dependent on RTW.
   */
  struct {
    const void *mappingInfo;
  } SpecialInfo;

  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    time_T taskTime0;
    uint32_T clockTick0;
    time_T stepSize0;
    time_T tFinal;
    boolean_T stopRequestedFlag;
  } Timing;
};

/* Block parameters (default storage) */
extern P_Furuta_Hardware_SAC_DataCol_T Furuta_Hardware_SAC_DataColle_P;

/* Block signals (default storage) */
extern B_Furuta_Hardware_SAC_DataCol_T Furuta_Hardware_SAC_DataColle_B;

/* Block states (default storage) */
extern DW_Furuta_Hardware_SAC_DataCo_T Furuta_Hardware_SAC_DataColl_DW;

/* Model entry point functions */
extern void Furuta_Hardware_SAC_DataCollection_initialize(void);
extern void Furuta_Hardware_SAC_DataCollection_step(void);
extern void Furuta_Hardware_SAC_DataCollection_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Furuta_Hardware_SAC__T *const Furuta_Hardware_SAC_DataColl_M;
extern volatile boolean_T stopRequested;
extern volatile boolean_T runModel;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<Root>/Data Type Conversion1' : Unused code path elimination
 * Block '<S2>/Data Type Duplicate' : Unused code path elimination
 * Block '<S3>/Data Type Duplicate' : Unused code path elimination
 * Block '<S5>/int32 counts' : Eliminate redundant data type conversion
 * Block '<S6>/int32 counts' : Eliminate redundant data type conversion
 */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'Furuta_Hardware_SAC_DataCollection'
 * '<S1>'   : 'Furuta_Hardware_SAC_DataCollection/DeadZoneCompensator'
 * '<S2>'   : 'Furuta_Hardware_SAC_DataCollection/Discrete Derivative'
 * '<S3>'   : 'Furuta_Hardware_SAC_DataCollection/Discrete Derivative1'
 * '<S4>'   : 'Furuta_Hardware_SAC_DataCollection/Motor Driver'
 * '<S5>'   : 'Furuta_Hardware_SAC_DataCollection/Motor Encoder'
 * '<S6>'   : 'Furuta_Hardware_SAC_DataCollection/Pendulum Encoder'
 * '<S7>'   : 'Furuta_Hardware_SAC_DataCollection/Policy'
 * '<S8>'   : 'Furuta_Hardware_SAC_DataCollection/Motor Driver/Forward'
 * '<S9>'   : 'Furuta_Hardware_SAC_DataCollection/Motor Driver/Reverse'
 * '<S10>'  : 'Furuta_Hardware_SAC_DataCollection/Policy/PolicyWrapper'
 */
#endif                               /* Furuta_Hardware_SAC_DataCollection_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
