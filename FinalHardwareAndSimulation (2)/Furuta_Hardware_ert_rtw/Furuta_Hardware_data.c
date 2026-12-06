/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_data.c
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

#include "Furuta_Hardware.h"

/* Block parameters (default storage) */
P_Furuta_Hardware_T Furuta_Hardware_P = {
  /* Variable: K5_opt
   * Referenced by:
   *   '<S9>/Gain2'
   *   '<S9>/Gain3'
   *   '<S9>/Gain6'
   */
  { -10.798745316604371, -1.503688914235227, -71.377433900530917,
    -2.7185403142302071, -5.6002672151869994 },

  /* Variable: PID_antiwindupTime
   * Referenced by: '<S9>/Gain6'
   */
  0.2,

  /* Variable: PWM_max
   * Referenced by:
   *   '<S2>/Gain4'
   *   '<S5>/PWM limit'
   */
  255.0,

  /* Variable: V_max
   * Referenced by: '<S2>/Gain4'
   */
  12.0,

  /* Mask Parameter: DiscreteDerivative2_ICPrevScale
   * Referenced by: '<S7>/UD'
   */
  0.0,

  /* Mask Parameter: DiscreteDerivative3_ICPrevScale
   * Referenced by: '<S8>/UD'
   */
  0.0,

  /* Expression: 2*pi
   * Referenced by: '<S4>/Constant2'
   */
  6.2831853071795862,

  /* Expression: -pi
   * Referenced by: '<S4>/Bias'
   */
  -3.1415926535897931,

  /* Computed Parameter: TSamp_WtEt
   * Referenced by: '<S7>/TSamp'
   */
  200.0,

  /* Expression: [0.25 0]
   * Referenced by: '<S2>/Discrete Transfer Fcn1'
   */
  { 0.25, 0.0 },

  /* Expression: [1 -0.75]
   * Referenced by: '<S2>/Discrete Transfer Fcn1'
   */
  { 1.0, -0.75 },

  /* Expression: 0
   * Referenced by: '<S2>/Discrete Transfer Fcn1'
   */
  0.0,

  /* Computed Parameter: TSamp_WtEt_f
   * Referenced by: '<S8>/TSamp'
   */
  200.0,

  /* Expression: [0.25 0]
   * Referenced by: '<S2>/Discrete Transfer Fcn2'
   */
  { 0.25, 0.0 },

  /* Expression: [1 -0.75]
   * Referenced by: '<S2>/Discrete Transfer Fcn2'
   */
  { 1.0, -0.75 },

  /* Expression: 0
   * Referenced by: '<S2>/Discrete Transfer Fcn2'
   */
  0.0,

  /* Expression: 0
   * Referenced by: '<S9>/Integrator'
   */
  0.0,

  /* Expression: 12
   * Referenced by: '<S9>/Saturation'
   */
  12.0,

  /* Expression: -12
   * Referenced by: '<S9>/Saturation'
   */
  -12.0,

  /* Expression: 0
   * Referenced by: '<S2>/Constant1'
   */
  0.0,

  /* Expression: -1
   * Referenced by: '<S2>/Gain5'
   */
  -1.0,

  /* Expression: -18*pi/180
   * Referenced by: '<S2>/Relay1'
   */
  -0.31415926535897931,

  /* Expression: -30*pi/180
   * Referenced by: '<S2>/Relay1'
   */
  -0.52359877559829882,

  /* Expression: 1
   * Referenced by: '<S2>/Relay1'
   */
  1.0,

  /* Expression: 0
   * Referenced by: '<S2>/Relay1'
   */
  0.0,

  /* Expression: -1
   * Referenced by: '<S2>/Gain'
   */
  -1.0,

  /* Expression: 1
   * Referenced by: '<S6>/Gain4'
   */
  1.0,

  /* Expression: 15
   * Referenced by: '<S6>/Bias1'
   */
  15.0,

  /* Computed Parameter: Previouscount_InitialCondition
   * Referenced by: '<S3>/Previous count'
   */
  0,

  /* Computed Parameter: Previouscount_InitialConditio_i
   * Referenced by: '<S1>/Previous count'
   */
  0,

  /* Computed Parameter: CCWsign_Gain
   * Referenced by: '<S3>/CCW sign'
   */
  1073741824,

  /* Computed Parameter: CCWsign_Gain_p
   * Referenced by: '<S1>/CCW sign'
   */
  1073741824,

  /* Computed Parameter: Gain_Gain_l
   * Referenced by: '<S4>/Gain'
   */
  1151405884,

  /* Computed Parameter: Gain1_Gain
   * Referenced by: '<S4>/Gain1'
   */
  1727108826,

  /* Computed Parameter: Constant_Value
   * Referenced by: '<S10>/Constant'
   */
  0,

  /* Computed Parameter: Constant_Value_f
   * Referenced by: '<S11>/Constant'
   */
  0,

  /* Computed Parameter: Motorpolarity_Gain
   * Referenced by: '<S5>/Motor polarity'
   */
  16384
};

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
