/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_PP_Buffered_data.c
 *
 * Code generated for Simulink model 'Furuta_Hardware_PP_Buffered'.
 *
 * Model version                  : 1.60
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Nov 29 17:24:57 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "Furuta_Hardware_PP_Buffered.h"

/* Block parameters (default storage) */
P_Furuta_Hardware_PP_Buffered_T Furuta_Hardware_PP_Buffered_P = {
  /* Variable: Kv
   * Referenced by: '<S9>/Gain1'
   */
  { -0.40030781, -0.66100879, -18.2889636, -1.29089811 },

  /* Variable: V_max
   * Referenced by: '<S9>/Saturation'
   */
  12.0,

  /* Mask Parameter: DiscreteDerivative_ICPrevScaled
   * Referenced by: '<S2>/UD'
   */
  0.0,

  /* Mask Parameter: DiscreteDerivative1_ICPrevScale
   * Referenced by: '<S3>/UD'
   */
  0.0,

  /* Expression: 0
   * Referenced by: '<Root>/Constant'
   */
  0.0,

  /* Expression: 2*pi
   * Referenced by: '<Root>/Constant2'
   */
  6.2831853071795862,

  /* Expression: -pi
   * Referenced by: '<Root>/Bias'
   */
  -3.1415926535897931,

  /* Computed Parameter: TSamp_WtEt
   * Referenced by: '<S2>/TSamp'
   */
  200.0,

  /* Expression: [0.2 0]
   * Referenced by: '<Root>/Discrete Transfer Fcn1'
   */
  { 0.2, 0.0 },

  /* Expression: [1 -0.80]
   * Referenced by: '<Root>/Discrete Transfer Fcn1'
   */
  { 1.0, -0.8 },

  /* Expression: 0
   * Referenced by: '<Root>/Discrete Transfer Fcn1'
   */
  0.0,

  /* Computed Parameter: TSamp_WtEt_n
   * Referenced by: '<S3>/TSamp'
   */
  200.0,

  /* Expression: [0.2 0]
   * Referenced by: '<Root>/Discrete Transfer Fcn2'
   */
  { 0.2, 0.0 },

  /* Expression: [1 -0.8]
   * Referenced by: '<Root>/Discrete Transfer Fcn2'
   */
  { 1.0, -0.8 },

  /* Expression: 0
   * Referenced by: '<Root>/Discrete Transfer Fcn2'
   */
  0.0,

  /* Expression: -1
   * Referenced by: '<Root>/Gain3'
   */
  -1.0,

  /* Expression: -5*pi/180
   * Referenced by: '<Root>/Relay'
   */
  -0.087266462599716474,

  /* Expression: -20*pi/180
   * Referenced by: '<Root>/Relay'
   */
  -0.3490658503988659,

  /* Expression: 1
   * Referenced by: '<Root>/Relay'
   */
  1.0,

  /* Expression: 0
   * Referenced by: '<Root>/Relay'
   */
  0.0,

  /* Expression: 255/12
   * Referenced by: '<Root>/Gain2'
   */
  21.25,

  /* Expression: 1
   * Referenced by: '<S1>/Gain4'
   */
  1.0,

  /* Expression: 15
   * Referenced by: '<S1>/Bias1'
   */
  15.0,

  /* Expression: 255
   * Referenced by: '<S4>/PWM limit'
   */
  255.0,

  /* Expression: -255
   * Referenced by: '<S4>/PWM limit'
   */
  -255.0,

  /* Computed Parameter: Previouscount_InitialCondition
   * Referenced by: '<S7>/Previous count'
   */
  0,

  /* Computed Parameter: Previouscount_InitialConditio_b
   * Referenced by: '<S5>/Previous count'
   */
  0,

  /* Computed Parameter: CCWsign_Gain
   * Referenced by: '<S7>/CCW sign'
   */
  1073741824,

  /* Computed Parameter: CCWsign_Gain_k
   * Referenced by: '<S5>/CCW sign'
   */
  1073741824,

  /* Computed Parameter: Gain_Gain
   * Referenced by: '<Root>/Gain'
   */
  1151405884,

  /* Computed Parameter: Gain1_Gain
   * Referenced by: '<Root>/Gain1'
   */
  0.00157079636F,

  /* Computed Parameter: Constant_Value_m
   * Referenced by: '<S10>/Constant'
   */
  0,

  /* Computed Parameter: Constant_Value_o
   * Referenced by: '<S11>/Constant'
   */
  0,

  /* Computed Parameter: Motorpolarity_Gain
   * Referenced by: '<S4>/Motor polarity'
   */
  16384
};

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
