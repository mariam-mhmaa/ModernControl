/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_PP_DataCollection.h
 *
 * Code generated for Simulink model 'Furuta_Hardware_PP_DataCollection'.
 *
 * Model version                  : 1.59
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Nov 29 16:56:00 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Furuta_Hardware_PP_DataCollection_h_
#define Furuta_Hardware_PP_DataCollection_h_
#ifndef Furuta_Hardware_PP_DataCollection_COMMON_INCLUDES_
#define Furuta_Hardware_PP_DataCollection_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_extmode.h"
#include "sysran_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "MW_arduino_digitalio.h"
#include "MW_PWM.h"
#include "MW_ArduinoEncoder.h"
#endif                  /* Furuta_Hardware_PP_DataCollection_COMMON_INCLUDES_ */

#include "Furuta_Hardware_PP_DataCollection_types.h"
#include "rt_nonfinite.h"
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

#define Furuta_Hardware_PP_DataCollection_M (Furuta_Hardware_PP_DataColle_M)

/* Block signals (default storage) */
typedef struct {
  real_T DataTypeConversion;           /* '<Root>/Data Type Conversion' */
  real_T Bias;                         /* '<Root>/Bias' */
  real_T Diff;                         /* '<S2>/Diff' */
  real_T DiscreteTransferFcn1;         /* '<Root>/Discrete Transfer Fcn1' */
  real_T Diff_h;                       /* '<S3>/Diff' */
  real_T DiscreteTransferFcn2;         /* '<Root>/Discrete Transfer Fcn2' */
  real_T x[4];                   /* '<S7>/TmpSignal ConversionAtGain1Inport1' */
  real_T V_requested;                  /* '<S7>/Gain1' */
  real_T V_applied;                    /* '<S7>/Saturation' */
  real_T Relay;                        /* '<Root>/Relay' */
  real_T Switch;                       /* '<Root>/Switch' */
  real_T PWMlimit;                     /* '<S4>/PWM limit' */
  real_T TSamp;                        /* '<S2>/TSamp' */
  int32_T Accumulate;                  /* '<S5>/Accumulate' */
  int32_T Accumulate_d;                /* '<S6>/Accumulate' */
  int16_T SignedPWM;                   /* '<S4>/Signed PWM' */
} B_Furuta_Hardware_PP_DataColl_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  codertarget_arduinobase_block_T obj; /* '<S4>/AIN2 GPIO14' */
  codertarget_arduinobase_block_T obj_l;/* '<S4>/AIN1 GPIO12' */
  codertarget_arduinobase_inter_T obj_n;/* '<S4>/PWM GPIO19' */
  codertarget_arduinobase_int_h_T obj_m;/* '<S6>/Quadrature encoder' */
  codertarget_arduinobase_int_h_T obj_h;/* '<S5>/Quadrature encoder' */
  real_T UD_DSTATE;                    /* '<S2>/UD' */
  real_T DiscreteTransferFcn1_states;  /* '<Root>/Discrete Transfer Fcn1' */
  real_T UD_DSTATE_f;                  /* '<S3>/UD' */
  real_T DiscreteTransferFcn2_states;  /* '<Root>/Discrete Transfer Fcn2' */
  int32_T Previouscount_DSTATE;        /* '<S5>/Previous count' */
  int32_T Previouscount_DSTATE_m;      /* '<S6>/Previous count' */
  boolean_T Relay_Mode;                /* '<Root>/Relay' */
} DW_Furuta_Hardware_PP_DataCol_T;

/* Parameters (default storage) */
struct P_Furuta_Hardware_PP_DataColl_T_ {
  real_T Kv[4];                        /* Variable: Kv
                                        * Referenced by: '<S7>/Gain1'
                                        */
  real_T V_max;                        /* Variable: V_max
                                        * Referenced by: '<S7>/Saturation'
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
  real_T Constant2_Value;              /* Expression: 2*pi
                                        * Referenced by: '<Root>/Constant2'
                                        */
  real_T Bias_Bias;                    /* Expression: -pi
                                        * Referenced by: '<Root>/Bias'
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
  real_T Gain2_Gain;                   /* Expression: 255/12
                                        * Referenced by: '<Root>/Gain2'
                                        */
  real_T Gain4_Gain;                   /* Expression: 1
                                        * Referenced by: '<S1>/Gain4'
                                        */
  real_T Bias1_Bias;                   /* Expression: 15
                                        * Referenced by: '<S1>/Bias1'
                                        */
  real_T PWMlimit_UpperSat;            /* Expression: 255
                                        * Referenced by: '<S4>/PWM limit'
                                        */
  real_T PWMlimit_LowerSat;            /* Expression: -255
                                        * Referenced by: '<S4>/PWM limit'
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
struct tag_RTM_Furuta_Hardware_PP_Da_T {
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
extern P_Furuta_Hardware_PP_DataColl_T Furuta_Hardware_PP_DataCollec_P;

/* Block signals (default storage) */
extern B_Furuta_Hardware_PP_DataColl_T Furuta_Hardware_PP_DataCollec_B;

/* Block states (default storage) */
extern DW_Furuta_Hardware_PP_DataCol_T Furuta_Hardware_PP_DataColle_DW;

/* Model entry point functions */
extern void Furuta_Hardware_PP_DataCollection_initialize(void);
extern void Furuta_Hardware_PP_DataCollection_step(void);
extern void Furuta_Hardware_PP_DataCollection_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Furuta_Hardware_PP_D_T *const Furuta_Hardware_PP_DataColle_M;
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
 * '<Root>' : 'Furuta_Hardware_PP_DataCollection'
 * '<S1>'   : 'Furuta_Hardware_PP_DataCollection/DeadZoneCompensator'
 * '<S2>'   : 'Furuta_Hardware_PP_DataCollection/Discrete Derivative'
 * '<S3>'   : 'Furuta_Hardware_PP_DataCollection/Discrete Derivative1'
 * '<S4>'   : 'Furuta_Hardware_PP_DataCollection/Motor Driver'
 * '<S5>'   : 'Furuta_Hardware_PP_DataCollection/Motor Encoder'
 * '<S6>'   : 'Furuta_Hardware_PP_DataCollection/Pendulum Encoder'
 * '<S7>'   : 'Furuta_Hardware_PP_DataCollection/Subsystem'
 * '<S8>'   : 'Furuta_Hardware_PP_DataCollection/Motor Driver/Forward'
 * '<S9>'   : 'Furuta_Hardware_PP_DataCollection/Motor Driver/Reverse'
 */
#endif                                /* Furuta_Hardware_PP_DataCollection_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
