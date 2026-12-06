/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_Reversal_data.c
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

#include "Furuta_Hardware_Reversal.h"

/* Block parameters (default storage) */
P_Furuta_Hardware_Reversal_T Furuta_Hardware_Reversal_P = {
  /* Expression: 0
   * Referenced by: '<Root>/Constant'
   */
  0.0,

  /* Expression: 255
   * Referenced by: '<S1>/PWM limit'
   */
  255.0,

  /* Expression: -255
   * Referenced by: '<S1>/PWM limit'
   */
  -255.0,

  /* Computed Parameter: Previouscount_InitialCondition
   * Referenced by: '<S2>/Previous count'
   */
  0,

  /* Computed Parameter: Previouscount_InitialConditio_m
   * Referenced by: '<S3>/Previous count'
   */
  0,

  /* Computed Parameter: CCWsign_Gain
   * Referenced by: '<S2>/CCW sign'
   */
  1073741824,

  /* Computed Parameter: CCWsign_Gain_o
   * Referenced by: '<S3>/CCW sign'
   */
  MIN_int32_T,

  /* Computed Parameter: Gain_Gain
   * Referenced by: '<Root>/Gain'
   */
  1151405884,

  /* Computed Parameter: Gain1_Gain
   * Referenced by: '<Root>/Gain1'
   */
  1727108826,

  /* Computed Parameter: Constant_Value_m
   * Referenced by: '<S5>/Constant'
   */
  0,

  /* Computed Parameter: Constant_Value_o
   * Referenced by: '<S6>/Constant'
   */
  0,

  /* Computed Parameter: Motorpolarity_Gain
   * Referenced by: '<S1>/Motor polarity'
   */
  16384
};

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
