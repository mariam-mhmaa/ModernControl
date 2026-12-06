/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_Reversal.h
 *
 * Code generated for Simulink model 'Furuta_Hardware_Reversal'.
 *
 * Model version                  : 1.21
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sat Nov 21 06:14:59 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Furuta_Hardware_Reversal_h_
#define Furuta_Hardware_Reversal_h_
#ifndef Furuta_Hardware_Reversal_COMMON_INCLUDES_
#define Furuta_Hardware_Reversal_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_extmode.h"
#include "sysran_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "MW_arduino_digitalio.h"
#include "MW_PWM.h"
#include "MW_ArduinoEncoder.h"
#endif                           /* Furuta_Hardware_Reversal_COMMON_INCLUDES_ */

#include "Furuta_Hardware_Reversal_types.h"
#include "multiword_types.h"
#include "rt_nonfinite.h"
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

/* Block signals (default storage) */
typedef struct {
  int64m_T Gain1;                      /* '<Root>/Gain1' */
  int64m_T Gain;                       /* '<Root>/Gain' */
  int32_T Accumulate;                  /* '<S2>/Accumulate' */
  int32_T Accumulate_d;                /* '<S3>/Accumulate' */
  int16_T SignedPWM;                   /* '<S1>/Signed PWM' */
} B_Furuta_Hardware_Reversal_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  codertarget_arduinobase_block_T obj; /* '<S1>/AIN2 GPIO14' */
  codertarget_arduinobase_block_T obj_l;/* '<S1>/AIN1 GPIO12' */
  codertarget_arduinobase_inter_T obj_n;/* '<S1>/PWM GPIO19' */
  codertarget_arduinobase_int_h_T obj_m;/* '<S3>/Quadrature encoder' */
  codertarget_arduinobase_int_h_T obj_h;/* '<S2>/Quadrature encoder' */
  real_T state;                        /* '<Root>/Revolution Limiter' */
  real_T direction;                    /* '<Root>/Revolution Limiter' */
  real_T origin;                       /* '<Root>/Revolution Limiter' */
  real_T lastCount;                    /* '<Root>/Revolution Limiter' */
  real_T best;                         /* '<Root>/Revolution Limiter' */
  real_T quiet;                        /* '<Root>/Revolution Limiter' */
  real_T paused;                       /* '<Root>/Revolution Limiter' */
  real_T stalled;                      /* '<Root>/Revolution Limiter' */
  int32_T Previouscount_DSTATE;        /* '<S2>/Previous count' */
  int32_T Previouscount_DSTATE_m;      /* '<S3>/Previous count' */
  boolean_T doneDoubleBufferReInit;    /* '<Root>/Revolution Limiter' */
} DW_Furuta_Hardware_Reversal_T;

/* Parameters (default storage) */
struct P_Furuta_Hardware_Reversal_T_ {
  real_T Constant_Value;               /* Expression: 0
                                        * Referenced by: '<Root>/Constant'
                                        */
  real_T PWMlimit_UpperSat;            /* Expression: 255
                                        * Referenced by: '<S1>/PWM limit'
                                        */
  real_T PWMlimit_LowerSat;            /* Expression: -255
                                        * Referenced by: '<S1>/PWM limit'
                                        */
  int32_T Previouscount_InitialCondition;
                           /* Computed Parameter: Previouscount_InitialCondition
                            * Referenced by: '<S2>/Previous count'
                            */
  int32_T Previouscount_InitialConditio_m;
                          /* Computed Parameter: Previouscount_InitialConditio_m
                           * Referenced by: '<S3>/Previous count'
                           */
  int32_T CCWsign_Gain;                /* Computed Parameter: CCWsign_Gain
                                        * Referenced by: '<S2>/CCW sign'
                                        */
  int32_T CCWsign_Gain_o;              /* Computed Parameter: CCWsign_Gain_o
                                        * Referenced by: '<S3>/CCW sign'
                                        */
  int32_T Gain_Gain;                   /* Computed Parameter: Gain_Gain
                                        * Referenced by: '<Root>/Gain'
                                        */
  int32_T Gain1_Gain;                  /* Computed Parameter: Gain1_Gain
                                        * Referenced by: '<Root>/Gain1'
                                        */
  int16_T Constant_Value_m;            /* Computed Parameter: Constant_Value_m
                                        * Referenced by: '<S5>/Constant'
                                        */
  int16_T Constant_Value_o;            /* Computed Parameter: Constant_Value_o
                                        * Referenced by: '<S6>/Constant'
                                        */
  int16_T Motorpolarity_Gain;          /* Computed Parameter: Motorpolarity_Gain
                                        * Referenced by: '<S1>/Motor polarity'
                                        */
};

/* Real-time Model Data Structure */
struct tag_RTM_Furuta_Hardware_Rever_T {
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
extern P_Furuta_Hardware_Reversal_T Furuta_Hardware_Reversal_P;

/* Block signals (default storage) */
extern B_Furuta_Hardware_Reversal_T Furuta_Hardware_Reversal_B;

/* Block states (default storage) */
extern DW_Furuta_Hardware_Reversal_T Furuta_Hardware_Reversal_DW;

/* Model entry point functions */
extern void Furuta_Hardware_Reversal_initialize(void);
extern void Furuta_Hardware_Reversal_step(void);
extern void Furuta_Hardware_Reversal_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Furuta_Hardware_Reve_T *const Furuta_Hardware_Reversal_M;
extern volatile boolean_T stopRequested;
extern volatile boolean_T runModel;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S2>/int32 counts' : Eliminate redundant data type conversion
 * Block '<S3>/int32 counts' : Eliminate redundant data type conversion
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
 * '<Root>' : 'Furuta_Hardware_Reversal'
 * '<S1>'   : 'Furuta_Hardware_Reversal/Motor Driver'
 * '<S2>'   : 'Furuta_Hardware_Reversal/Motor Encoder'
 * '<S3>'   : 'Furuta_Hardware_Reversal/Pendulum Encoder'
 * '<S4>'   : 'Furuta_Hardware_Reversal/Revolution Limiter'
 * '<S5>'   : 'Furuta_Hardware_Reversal/Motor Driver/Forward'
 * '<S6>'   : 'Furuta_Hardware_Reversal/Motor Driver/Reverse'
 */
#endif                                 /* Furuta_Hardware_Reversal_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
