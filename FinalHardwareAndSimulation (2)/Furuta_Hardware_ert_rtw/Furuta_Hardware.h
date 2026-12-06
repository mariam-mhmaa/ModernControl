/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware.h
 *
 * Code generated for Simulink model 'Furuta_Hardware'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sat Dec  5 22:20:36 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Furuta_Hardware_h_
#define Furuta_Hardware_h_
#ifndef Furuta_Hardware_COMMON_INCLUDES_
#define Furuta_Hardware_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "MW_ArduinoEncoder.h"
#include "MW_arduino_digitalio.h"
#include "MW_PWM.h"
#endif                                 /* Furuta_Hardware_COMMON_INCLUDES_ */

#include "Furuta_Hardware_types.h"
#include "rt_nonfinite.h"
#include "rtGetNaN.h"
#include <math.h>
#include <string.h>
#include <stddef.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetContStateDisabled
#define rtmGetContStateDisabled(rtm)   ((rtm)->contStateDisabled)
#endif

#ifndef rtmSetContStateDisabled
#define rtmSetContStateDisabled(rtm, val) ((rtm)->contStateDisabled = (val))
#endif

#ifndef rtmGetContStates
#define rtmGetContStates(rtm)          ((rtm)->contStates)
#endif

#ifndef rtmSetContStates
#define rtmSetContStates(rtm, val)     ((rtm)->contStates = (val))
#endif

#ifndef rtmGetContTimeOutputInconsistentWithStateAtMajorStepFlag
#define rtmGetContTimeOutputInconsistentWithStateAtMajorStepFlag(rtm) ((rtm)->CTOutputIncnstWithState)
#endif

#ifndef rtmSetContTimeOutputInconsistentWithStateAtMajorStepFlag
#define rtmSetContTimeOutputInconsistentWithStateAtMajorStepFlag(rtm, val) ((rtm)->CTOutputIncnstWithState = (val))
#endif

#ifndef rtmGetDerivCacheNeedsReset
#define rtmGetDerivCacheNeedsReset(rtm) ((rtm)->derivCacheNeedsReset)
#endif

#ifndef rtmSetDerivCacheNeedsReset
#define rtmSetDerivCacheNeedsReset(rtm, val) ((rtm)->derivCacheNeedsReset = (val))
#endif

#ifndef rtmGetIntgData
#define rtmGetIntgData(rtm)            ((rtm)->intgData)
#endif

#ifndef rtmSetIntgData
#define rtmSetIntgData(rtm, val)       ((rtm)->intgData = (val))
#endif

#ifndef rtmGetOdeF
#define rtmGetOdeF(rtm)                ((rtm)->odeF)
#endif

#ifndef rtmSetOdeF
#define rtmSetOdeF(rtm, val)           ((rtm)->odeF = (val))
#endif

#ifndef rtmGetOdeY
#define rtmGetOdeY(rtm)                ((rtm)->odeY)
#endif

#ifndef rtmSetOdeY
#define rtmSetOdeY(rtm, val)           ((rtm)->odeY = (val))
#endif

#ifndef rtmGetPeriodicContStateIndices
#define rtmGetPeriodicContStateIndices(rtm) ((rtm)->periodicContStateIndices)
#endif

#ifndef rtmSetPeriodicContStateIndices
#define rtmSetPeriodicContStateIndices(rtm, val) ((rtm)->periodicContStateIndices = (val))
#endif

#ifndef rtmGetPeriodicContStateRanges
#define rtmGetPeriodicContStateRanges(rtm) ((rtm)->periodicContStateRanges)
#endif

#ifndef rtmSetPeriodicContStateRanges
#define rtmSetPeriodicContStateRanges(rtm, val) ((rtm)->periodicContStateRanges = (val))
#endif

#ifndef rtmGetZCCacheNeedsReset
#define rtmGetZCCacheNeedsReset(rtm)   ((rtm)->zCCacheNeedsReset)
#endif

#ifndef rtmSetZCCacheNeedsReset
#define rtmSetZCCacheNeedsReset(rtm, val) ((rtm)->zCCacheNeedsReset = (val))
#endif

#ifndef rtmGetdX
#define rtmGetdX(rtm)                  ((rtm)->derivs)
#endif

#ifndef rtmSetdX
#define rtmSetdX(rtm, val)             ((rtm)->derivs = (val))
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
#define rtmGetT(rtm)                   (rtmGetTPtr((rtm))[0])
#endif

#ifndef rtmGetTPtr
#define rtmGetTPtr(rtm)                ((rtm)->Timing.t)
#endif

#ifndef rtmGetTStart
#define rtmGetTStart(rtm)              ((rtm)->Timing.tStart)
#endif

/* Block signals (default storage) */
typedef struct {
  real_T DataTypeConversion;           /* '<S4>/Data Type Conversion' */
  real_T Gain2;                        /* '<S9>/Gain2' */
  real_T Sum2;                         /* '<S9>/Sum2' */
  real_T Relay1;                       /* '<S2>/Relay1' */
  real_T Sum;                          /* '<S9>/Sum' */
  real_T PWMlimit;                     /* '<S5>/PWM limit' */
} B_Furuta_Hardware_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  codertarget_arduinobase_block_T obj; /* '<S5>/AIN2 GPIO14' */
  codertarget_arduinobase_block_T obj_l;/* '<S5>/AIN1 GPIO12' */
  codertarget_arduinobase_inter_T obj_m;/* '<S3>/Quadrature encoder' */
  codertarget_arduinobase_inter_T obj_j;/* '<S1>/Quadrature encoder' */
  codertarget_arduinobase_int_n_T obj_o;/* '<S5>/PWM GPIO19' */
  real_T UD_DSTATE;                    /* '<S7>/UD' */
  real_T DiscreteTransferFcn1_states;  /* '<S2>/Discrete Transfer Fcn1' */
  real_T UD_DSTATE_p;                  /* '<S8>/UD' */
  real_T DiscreteTransferFcn2_states;  /* '<S2>/Discrete Transfer Fcn2' */
  real_T DiscreteTransferFcn1_tmp;     /* '<S2>/Discrete Transfer Fcn1' */
  real_T DiscreteTransferFcn2_tmp;     /* '<S2>/Discrete Transfer Fcn2' */
  int32_T Previouscount_DSTATE;        /* '<S3>/Previous count' */
  int32_T Previouscount_DSTATE_d;      /* '<S1>/Previous count' */
  boolean_T Relay1_Mode;               /* '<S2>/Relay1' */
} DW_Furuta_Hardware_T;

/* Continuous states (default storage) */
typedef struct {
  real_T Integrator_CSTATE;            /* '<S9>/Integrator' */
} X_Furuta_Hardware_T;

/* State derivatives (default storage) */
typedef struct {
  real_T Integrator_CSTATE;            /* '<S9>/Integrator' */
} XDot_Furuta_Hardware_T;

/* State disabled  */
typedef struct {
  boolean_T Integrator_CSTATE;         /* '<S9>/Integrator' */
} XDis_Furuta_Hardware_T;

#ifndef ODE3_INTG
#define ODE3_INTG

/* ODE3 Integration Data */
typedef struct {
  real_T *y;                           /* output */
  real_T *f[3];                        /* derivatives */
} ODE3_IntgData;

#endif

/* Parameters (default storage) */
struct P_Furuta_Hardware_T_ {
  real_T K5_opt[5];                    /* Variable: K5_opt
                                        * Referenced by:
                                        *   '<S9>/Gain2'
                                        *   '<S9>/Gain3'
                                        *   '<S9>/Gain6'
                                        */
  real_T PID_antiwindupTime;           /* Variable: PID_antiwindupTime
                                        * Referenced by: '<S9>/Gain6'
                                        */
  real_T PWM_max;                      /* Variable: PWM_max
                                        * Referenced by:
                                        *   '<S2>/Gain4'
                                        *   '<S5>/PWM limit'
                                        */
  real_T V_max;                        /* Variable: V_max
                                        * Referenced by: '<S2>/Gain4'
                                        */
  real_T DiscreteDerivative2_ICPrevScale;
                              /* Mask Parameter: DiscreteDerivative2_ICPrevScale
                               * Referenced by: '<S7>/UD'
                               */
  real_T DiscreteDerivative3_ICPrevScale;
                              /* Mask Parameter: DiscreteDerivative3_ICPrevScale
                               * Referenced by: '<S8>/UD'
                               */
  real_T Constant2_Value;              /* Expression: 2*pi
                                        * Referenced by: '<S4>/Constant2'
                                        */
  real_T Bias_Bias;                    /* Expression: -pi
                                        * Referenced by: '<S4>/Bias'
                                        */
  real_T TSamp_WtEt;                   /* Computed Parameter: TSamp_WtEt
                                        * Referenced by: '<S7>/TSamp'
                                        */
  real_T DiscreteTransferFcn1_NumCoef[2];/* Expression: [0.25 0]
                                          * Referenced by: '<S2>/Discrete Transfer Fcn1'
                                          */
  real_T DiscreteTransferFcn1_DenCoef[2];/* Expression: [1 -0.75]
                                          * Referenced by: '<S2>/Discrete Transfer Fcn1'
                                          */
  real_T DiscreteTransferFcn1_InitialSta;/* Expression: 0
                                          * Referenced by: '<S2>/Discrete Transfer Fcn1'
                                          */
  real_T TSamp_WtEt_f;                 /* Computed Parameter: TSamp_WtEt_f
                                        * Referenced by: '<S8>/TSamp'
                                        */
  real_T DiscreteTransferFcn2_NumCoef[2];/* Expression: [0.25 0]
                                          * Referenced by: '<S2>/Discrete Transfer Fcn2'
                                          */
  real_T DiscreteTransferFcn2_DenCoef[2];/* Expression: [1 -0.75]
                                          * Referenced by: '<S2>/Discrete Transfer Fcn2'
                                          */
  real_T DiscreteTransferFcn2_InitialSta;/* Expression: 0
                                          * Referenced by: '<S2>/Discrete Transfer Fcn2'
                                          */
  real_T Integrator_IC;                /* Expression: 0
                                        * Referenced by: '<S9>/Integrator'
                                        */
  real_T Saturation_UpperSat;          /* Expression: 12
                                        * Referenced by: '<S9>/Saturation'
                                        */
  real_T Saturation_LowerSat;          /* Expression: -12
                                        * Referenced by: '<S9>/Saturation'
                                        */
  real_T Constant1_Value;              /* Expression: 0
                                        * Referenced by: '<S2>/Constant1'
                                        */
  real_T Gain5_Gain;                   /* Expression: -1
                                        * Referenced by: '<S2>/Gain5'
                                        */
  real_T Relay1_OnVal;                 /* Expression: -18*pi/180
                                        * Referenced by: '<S2>/Relay1'
                                        */
  real_T Relay1_OffVal;                /* Expression: -30*pi/180
                                        * Referenced by: '<S2>/Relay1'
                                        */
  real_T Relay1_YOn;                   /* Expression: 1
                                        * Referenced by: '<S2>/Relay1'
                                        */
  real_T Relay1_YOff;                  /* Expression: 0
                                        * Referenced by: '<S2>/Relay1'
                                        */
  real_T Gain_Gain;                    /* Expression: -1
                                        * Referenced by: '<S2>/Gain'
                                        */
  real_T Gain4_Gain;                   /* Expression: 1
                                        * Referenced by: '<S6>/Gain4'
                                        */
  real_T Bias1_Bias;                   /* Expression: 15
                                        * Referenced by: '<S6>/Bias1'
                                        */
  int32_T Previouscount_InitialCondition;
                           /* Computed Parameter: Previouscount_InitialCondition
                            * Referenced by: '<S3>/Previous count'
                            */
  int32_T Previouscount_InitialConditio_i;
                          /* Computed Parameter: Previouscount_InitialConditio_i
                           * Referenced by: '<S1>/Previous count'
                           */
  int32_T CCWsign_Gain;                /* Computed Parameter: CCWsign_Gain
                                        * Referenced by: '<S3>/CCW sign'
                                        */
  int32_T CCWsign_Gain_p;              /* Computed Parameter: CCWsign_Gain_p
                                        * Referenced by: '<S1>/CCW sign'
                                        */
  int32_T Gain_Gain_l;                 /* Computed Parameter: Gain_Gain_l
                                        * Referenced by: '<S4>/Gain'
                                        */
  int32_T Gain1_Gain;                  /* Computed Parameter: Gain1_Gain
                                        * Referenced by: '<S4>/Gain1'
                                        */
  int16_T Constant_Value;              /* Computed Parameter: Constant_Value
                                        * Referenced by: '<S10>/Constant'
                                        */
  int16_T Constant_Value_f;            /* Computed Parameter: Constant_Value_f
                                        * Referenced by: '<S11>/Constant'
                                        */
  int16_T Motorpolarity_Gain;          /* Computed Parameter: Motorpolarity_Gain
                                        * Referenced by: '<S5>/Motor polarity'
                                        */
};

/* Real-time Model Data Structure */
struct tag_RTM_Furuta_Hardware_T {
  const char_T *errorStatus;
  RTWSolverInfo solverInfo;
  X_Furuta_Hardware_T *contStates;
  int_T *periodicContStateIndices;
  real_T *periodicContStateRanges;
  real_T *derivs;
  XDis_Furuta_Hardware_T *contStateDisabled;
  boolean_T zCCacheNeedsReset;
  boolean_T derivCacheNeedsReset;
  boolean_T CTOutputIncnstWithState;
  real_T odeY[1];
  real_T odeF[3][1];
  ODE3_IntgData intgData;

  /*
   * Sizes:
   * The following substructure contains sizes information
   * for many of the model attributes such as inputs, outputs,
   * dwork, sample times, etc.
   */
  struct {
    int_T numContStates;
    int_T numPeriodicContStates;
    int_T numSampTimes;
  } Sizes;

  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    uint32_T clockTick0;
    time_T stepSize0;
    uint32_T clockTick1;
    time_T tStart;
    SimTimeStep simTimeStep;
    boolean_T stopRequestedFlag;
    time_T *t;
    time_T tArray[2];
  } Timing;
};

/* Block parameters (default storage) */
extern P_Furuta_Hardware_T Furuta_Hardware_P;

/* Block signals (default storage) */
extern B_Furuta_Hardware_T Furuta_Hardware_B;

/* Continuous states (default storage) */
extern X_Furuta_Hardware_T Furuta_Hardware_X;

/* Disabled states (default storage) */
extern XDis_Furuta_Hardware_T Furuta_Hardware_XDis;

/* Block states (default storage) */
extern DW_Furuta_Hardware_T Furuta_Hardware_DW;

/* Model entry point functions */
extern void Furuta_Hardware_initialize(void);
extern void Furuta_Hardware_step(void);
extern void Furuta_Hardware_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Furuta_Hardware_T *const Furuta_Hardware_M;
extern volatile boolean_T stopRequested;
extern volatile boolean_T runModel;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S7>/Data Type Duplicate' : Unused code path elimination
 * Block '<S8>/Data Type Duplicate' : Unused code path elimination
 * Block '<S2>/Display3' : Unused code path elimination
 * Block '<S2>/Display4' : Unused code path elimination
 * Block '<S2>/Display5' : Unused code path elimination
 * Block '<S9>/Gain4' : Unused code path elimination
 * Block '<S9>/Gain5' : Unused code path elimination
 * Block '<S9>/Scope2' : Unused code path elimination
 * Block '<S4>/Data Type Conversion1' : Unused code path elimination
 * Block '<S1>/int32 counts' : Eliminate redundant data type conversion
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
 * '<Root>' : 'Furuta_Hardware'
 * '<S1>'   : 'Furuta_Hardware/Motor Encoder'
 * '<S2>'   : 'Furuta_Hardware/PID_Controller'
 * '<S3>'   : 'Furuta_Hardware/Pendulum Encoder'
 * '<S4>'   : 'Furuta_Hardware/State Measurement'
 * '<S5>'   : 'Furuta_Hardware/TB6612FNG Motor Driver'
 * '<S6>'   : 'Furuta_Hardware/PID_Controller/DeadZoneCompensator'
 * '<S7>'   : 'Furuta_Hardware/PID_Controller/Discrete Derivative2'
 * '<S8>'   : 'Furuta_Hardware/PID_Controller/Discrete Derivative3'
 * '<S9>'   : 'Furuta_Hardware/PID_Controller/Subsystem2'
 * '<S10>'  : 'Furuta_Hardware/TB6612FNG Motor Driver/Forward'
 * '<S11>'  : 'Furuta_Hardware/TB6612FNG Motor Driver/Reverse'
 */
#endif                                 /* Furuta_Hardware_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
