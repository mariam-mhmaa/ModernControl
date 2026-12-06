/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_PID.c
 *
 * Code generated for Simulink model 'Furuta_Hardware_PID'.
 *
 * Model version                  : 1.30
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Nov 22 22:08:34 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "Furuta_Hardware_PID.h"
#include "Furuta_Hardware_PID_types.h"
#include "Furuta_Hardware_PID_private.h"
#include <math.h>
#include "rt_nonfinite.h"
#include "rtwtypes.h"
#include "multiword_types.h"
#include <float.h>

/* Block signals (default storage) */
B_Furuta_Hardware_PID_T Furuta_Hardware_PID_B;

/* Continuous states */
X_Furuta_Hardware_PID_T Furuta_Hardware_PID_X;

/* Disabled State Vector */
XDis_Furuta_Hardware_PID_T Furuta_Hardware_PID_XDis;

/* Block states (default storage) */
DW_Furuta_Hardware_PID_T Furuta_Hardware_PID_DW;

/* Real-time model */
static RT_MODEL_Furuta_Hardware_PID_T Furuta_Hardware_PID_M_;
RT_MODEL_Furuta_Hardware_PID_T *const Furuta_Hardware_PID_M =
  &Furuta_Hardware_PID_M_;

/* Forward declaration for local functions */
static void Furuta_Hardw_SystemCore_release(codertarget_arduinobase_inter_T *obj);
real_T sMultiWord2Double(const uint32_T u1[], int32_T n1, int32_T e1)
{
  real_T y;
  int32_T exp_0;
  int32_T i;
  uint32_T cb;
  uint32_T u1i;
  y = 0.0;
  exp_0 = e1;
  if ((u1[n1 - 1] & 2147483648U) != 0U) {
    cb = 1U;
    for (i = 0; i < n1; i++) {
      u1i = ~u1[i];
      cb += u1i;
      y -= ldexp(cb, exp_0);
      cb = (uint32_T)(cb < u1i);
      exp_0 += 32;
    }
  } else {
    for (i = 0; i < n1; i++) {
      y += ldexp(u1[i], exp_0);
      exp_0 += 32;
    }
  }

  return y;
}

void sMultiWordMul(const uint32_T u1[], int32_T n1, const uint32_T u2[], int32_T
                   n2, uint32_T y[], int32_T n)
{
  int32_T i;
  int32_T j;
  int32_T k;
  int32_T ni;
  uint32_T a0;
  uint32_T a1;
  uint32_T b1;
  uint32_T cb;
  uint32_T cb1;
  uint32_T cb2;
  uint32_T u1i;
  uint32_T w01;
  uint32_T w10;
  uint32_T yk;
  boolean_T isNegative1;
  boolean_T isNegative2;
  isNegative1 = ((u1[n1 - 1] & 2147483648U) != 0U);
  isNegative2 = ((u2[n2 - 1] & 2147483648U) != 0U);
  cb1 = 1U;

  /* Initialize output to zero */
  for (k = 0; k < n; k++) {
    y[k] = 0U;
  }

  for (i = 0; i < n1; i++) {
    cb = 0U;
    u1i = u1[i];
    if (isNegative1) {
      u1i = ~u1i + cb1;
      cb1 = (uint32_T)(u1i < cb1);
    }

    a1 = u1i >> 16U;
    a0 = u1i & 65535U;
    cb2 = 1U;
    ni = n - i;
    ni = n2 <= ni ? n2 : ni;
    k = i;
    for (j = 0; j < ni; j++) {
      u1i = u2[j];
      if (isNegative2) {
        u1i = ~u1i + cb2;
        cb2 = (uint32_T)(u1i < cb2);
      }

      b1 = u1i >> 16U;
      u1i &= 65535U;
      w10 = a1 * u1i;
      w01 = a0 * b1;
      yk = y[k] + cb;
      cb = (uint32_T)(yk < cb);
      u1i *= a0;
      yk += u1i;
      cb += (uint32_T)(yk < u1i);
      u1i = w10 << 16U;
      yk += u1i;
      cb += (uint32_T)(yk < u1i);
      u1i = w01 << 16U;
      yk += u1i;
      cb += (uint32_T)(yk < u1i);
      y[k] = yk;
      cb += w10 >> 16U;
      cb += w01 >> 16U;
      cb += a1 * b1;
      k++;
    }

    if (k < n) {
      y[k] = cb;
    }
  }

  /* Apply sign */
  if (isNegative1 != isNegative2) {
    cb = 1U;
    for (k = 0; k < n; k++) {
      yk = ~y[k] + cb;
      y[k] = yk;
      cb = (uint32_T)(yk < cb);
    }
  }
}

void mul_wide_s32(int32_T in0, int32_T in1, uint32_T *ptrOutBitsHi, uint32_T
                  *ptrOutBitsLo)
{
  uint32_T absIn0;
  uint32_T absIn1;
  uint32_T in0Hi;
  uint32_T in0Lo;
  uint32_T in1Hi;
  uint32_T productHiLo;
  uint32_T productLoHi;
  absIn0 = in0 < 0 ? ~(uint32_T)/*MW:OvOk*/ in0 + 1U : (uint32_T)in0;
  absIn1 = in1 < 0 ? ~(uint32_T)/*MW:OvOk*/ in1 + 1U : (uint32_T)in1;
  in0Hi = absIn0 >> 16U;
  in0Lo = absIn0 & 65535U;
  in1Hi = absIn1 >> 16U;
  absIn0 = absIn1 & 65535U;
  productHiLo = in0Hi * absIn0;
  productLoHi = in0Lo * in1Hi;
  absIn0 *= in0Lo;
  absIn1 = 0U;
  in0Lo = (productLoHi << /*MW:OvBitwiseOk*/ 16U) + /*MW:OvCarryOk*/ absIn0;
  if (in0Lo < absIn0) {
    absIn1 = 1U;
  }

  absIn0 = in0Lo;
  in0Lo += /*MW:OvCarryOk*/ productHiLo << /*MW:OvBitwiseOk*/ 16U;
  if (in0Lo < absIn0) {
    absIn1++;
  }

  absIn0 = (((productLoHi >> 16U) + (productHiLo >> 16U)) + in0Hi * in1Hi) +
    absIn1;
  if ((in0 != 0) && ((in1 != 0) && ((in0 > 0) != (in1 > 0)))) {
    absIn0 = ~absIn0;
    in0Lo = ~in0Lo;
    in0Lo++;
    if (in0Lo == 0U) {
      absIn0++;
    }
  }

  *ptrOutBitsHi = absIn0;
  *ptrOutBitsLo = in0Lo;
}

int32_T mul_s32_loSR(int32_T a, int32_T b, uint32_T aShift)
{
  uint32_T u32_chi;
  uint32_T u32_clo;
  mul_wide_s32(a, b, &u32_chi, &u32_clo);
  u32_clo = u32_chi << /*MW:OvBitwiseOk*/ (32U - aShift) | u32_clo >> aShift;
  return (int32_T)u32_clo;
}

/*
 * This function updates continuous states using the ODE3 fixed-step
 * solver algorithm
 */
static void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si )
{
  /* Solver Matrices */
  static const real_T rt_ODE3_A[3] = {
    1.0/2.0, 3.0/4.0, 1.0
  };

  static const real_T rt_ODE3_B[3][3] = {
    { 1.0/2.0, 0.0, 0.0 },

    { 0.0, 3.0/4.0, 0.0 },

    { 2.0/9.0, 1.0/3.0, 4.0/9.0 }
  };

  time_T t = rtsiGetT(si);
  time_T tnew = rtsiGetSolverStopTime(si);
  time_T h = rtsiGetStepSize(si);
  real_T *x = rtsiGetContStates(si);
  ODE3_IntgData *id = (ODE3_IntgData *)rtsiGetSolverData(si);
  real_T *y = id->y;
  real_T *f0 = id->f[0];
  real_T *f1 = id->f[1];
  real_T *f2 = id->f[2];
  real_T hB[3];
  int_T i;
  int_T nXc = 1;
  rtsiSetSimTimeStep(si,MINOR_TIME_STEP);

  /* Save the state values at time t in y, we'll use x as ynew. */
  (void) memcpy(y, x,
                (uint_T)nXc*sizeof(real_T));

  /* Assumes that rtsiSetT and ModelOutputs are up-to-date */
  /* f0 = f(t,y) */
  rtsiSetdX(si, f0);
  Furuta_Hardware_PID_derivatives();

  /* f(:,2) = feval(odefile, t + hA(1), y + f*hB(:,1), args(:)(*)); */
  hB[0] = h * rt_ODE3_B[0][0];
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[0]);
  rtsiSetdX(si, f1);
  Furuta_Hardware_PID_step();
  Furuta_Hardware_PID_derivatives();

  /* f(:,3) = feval(odefile, t + hA(2), y + f*hB(:,2), args(:)(*)); */
  for (i = 0; i <= 1; i++) {
    hB[i] = h * rt_ODE3_B[1][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[1]);
  rtsiSetdX(si, f2);
  Furuta_Hardware_PID_step();
  Furuta_Hardware_PID_derivatives();

  /* tnew = t + hA(3);
     ynew = y + f*hB(:,3); */
  for (i = 0; i <= 2; i++) {
    hB[i] = h * rt_ODE3_B[2][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1] + f2[i]*hB[2]);
  }

  rtsiSetT(si, tnew);
  rtsiSetSimTimeStep(si,MAJOR_TIME_STEP);
}

real_T rt_modd_snf(real_T u0, real_T u1)
{
  real_T q;
  real_T y;
  boolean_T yEq;
  y = u0;
  if (u1 == 0.0) {
    if (u0 == 0.0) {
      y = u1;
    }
  } else if (rtIsNaN(u0) || rtIsNaN(u1) || rtIsInf(u0)) {
    y = (rtNaN);
  } else if (u0 == 0.0) {
    y = 0.0 / u1;
  } else if (rtIsInf(u1)) {
    if ((u1 < 0.0) != (u0 < 0.0)) {
      y = u1;
    }
  } else {
    y = fmod(u0, u1);
    yEq = (y == 0.0);
    if ((!yEq) && (u1 > floor(u1))) {
      q = fabs(u0 / u1);
      yEq = !(fabs(q - floor(q + 0.5)) > DBL_EPSILON * q);
    }

    if (yEq) {
      y = u1 * 0.0;
    } else if ((u0 < 0.0) != (u1 < 0.0)) {
      y += u1;
    }
  }

  return y;
}

static void Furuta_Hardw_SystemCore_release(codertarget_arduinobase_inter_T *obj)
{
  /* Start for MATLABSystem: '<S4>/PWM GPIO19' */
  if ((obj->isInitialized == 1) && obj->isSetupComplete) {
    obj->PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(19U);
    MW_PWM_SetDutyCycle(obj->PWMDriverObj.MW_PWM_HANDLE, -0.0);
    obj->PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(19U);
    MW_PWM_Close(obj->PWMDriverObj.MW_PWM_HANDLE);
  }

  /* End of Start for MATLABSystem: '<S4>/PWM GPIO19' */
}

/* Model step function */
void Furuta_Hardware_PID_step(void)
{
  /* local block i/o variables */
  real_T rtb_TSamp;
  real_T rtb_TSamp_n;
  int64m_T tmp_0;
  real_T rtb_Gain5;
  real_T rtb_PWMlimit;
  int32_T rtb_Quadratureencoder_0;
  uint32_T tmp_1;
  uint32_T tmp_2;
  int16_T rtb_Magnitude;
  boolean_T tmp;
  if (rtmIsMajorTimeStep(Furuta_Hardware_PID_M)) {
    /* set solver stop time */
    rtsiSetSolverStopTime(&Furuta_Hardware_PID_M->solverInfo,
                          ((Furuta_Hardware_PID_M->Timing.clockTick0+1)*
      Furuta_Hardware_PID_M->Timing.stepSize0));
  }                                    /* end MajorTimeStep */

  /* Update absolute time of base rate at minor time step */
  if (rtmIsMinorTimeStep(Furuta_Hardware_PID_M)) {
    Furuta_Hardware_PID_M->Timing.t[0] = rtsiGetT
      (&Furuta_Hardware_PID_M->solverInfo);
  }

  tmp = rtmIsMajorTimeStep(Furuta_Hardware_PID_M);
  if (tmp) {
    /* MATLABSystem: '<S6>/Quadrature encoder' */
    if (Furuta_Hardware_PID_DW.obj_h.TunablePropsChanged) {
      Furuta_Hardware_PID_DW.obj_h.TunablePropsChanged = false;
    }

    MW_EncoderRead(Furuta_Hardware_PID_DW.obj_h.Index, &rtb_Quadratureencoder_0);
    MW_EncoderReset(Furuta_Hardware_PID_DW.obj_h.Index);

    /* Sum: '<S6>/Accumulate' incorporates:
     *  Gain: '<S6>/CCW sign'
     *  MATLABSystem: '<S6>/Quadrature encoder'
     *  UnitDelay: '<S6>/Previous count'
     */
    Furuta_Hardware_PID_DW.Previouscount_DSTATE += mul_s32_loSR
      (Furuta_Hardware_PID_P.CCWsign_Gain, rtb_Quadratureencoder_0, 30U);

    /* Bias: '<Root>/Bias1' incorporates:
     *  Constant: '<Root>/Constant3'
     *  DataTypeConversion: '<Root>/Data Type Conversion6'
     *  DataTypeConversion: '<Root>/Data Type Conversion7'
     *  Gain: '<Root>/Gain3'
     *  Math: '<Root>/Mod1'
     *  UnitDelay: '<S6>/Previous count'
     */
    rtb_Gain5 = rt_modd_snf((real_T)(Furuta_Hardware_PID_P.Gain3_Gain *
      (real32_T)Furuta_Hardware_PID_DW.Previouscount_DSTATE),
      Furuta_Hardware_PID_P.Constant3_Value) + Furuta_Hardware_PID_P.Bias1_Bias;

    /* MATLABSystem: '<S5>/Quadrature encoder' */
    if (Furuta_Hardware_PID_DW.obj_j.TunablePropsChanged) {
      Furuta_Hardware_PID_DW.obj_j.TunablePropsChanged = false;
    }

    MW_EncoderRead(Furuta_Hardware_PID_DW.obj_j.Index, &rtb_Quadratureencoder_0);
    MW_EncoderReset(Furuta_Hardware_PID_DW.obj_j.Index);

    /* Sum: '<S5>/Accumulate' incorporates:
     *  Gain: '<S5>/CCW sign'
     *  MATLABSystem: '<S5>/Quadrature encoder'
     *  UnitDelay: '<S5>/Previous count'
     */
    Furuta_Hardware_PID_DW.Previouscount_DSTATE_k += mul_s32_loSR
      (Furuta_Hardware_PID_P.CCWsign_Gain_n, rtb_Quadratureencoder_0, 30U);

    /* Gain: '<Root>/Gain2' incorporates:
     *  UnitDelay: '<S5>/Previous count'
     */
    tmp_1 = (uint32_T)Furuta_Hardware_PID_P.Gain2_Gain;
    tmp_2 = (uint32_T)Furuta_Hardware_PID_DW.Previouscount_DSTATE_k;
    sMultiWordMul(&tmp_1, 1, &tmp_2, 1, &tmp_0.chunks[0U], 2);

    /* DataTypeConversion: '<Root>/Data Type Conversion2' */
    Furuta_Hardware_PID_B.DataTypeConversion2 = sMultiWord2Double(&tmp_0.chunks
      [0U], 2, 0) * 3.637978807091713E-12;

    /* SampleTimeMath: '<S2>/TSamp'
     *
     * About '<S2>/TSamp':
     *  y = u * K where K = 1 / ( w * Ts )
     *   */
    rtb_TSamp = Furuta_Hardware_PID_B.DataTypeConversion2 *
      Furuta_Hardware_PID_P.TSamp_WtEt;

    /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' incorporates:
     *  Sum: '<S2>/Diff'
     *  UnitDelay: '<S2>/UD'
     *
     * Block description for '<S2>/Diff':
     *
     *  Add in CPU
     *
     * Block description for '<S2>/UD':
     *
     *  Store in Global RAM
     */
    Furuta_Hardware_PID_DW.DiscreteTransferFcn1_tmp = ((rtb_TSamp -
      Furuta_Hardware_PID_DW.UD_DSTATE) -
      Furuta_Hardware_PID_P.DiscreteTransferFcn1_DenCoef[1] *
      Furuta_Hardware_PID_DW.DiscreteTransferFcn1_states) /
      Furuta_Hardware_PID_P.DiscreteTransferFcn1_DenCoef[0];

    /* SampleTimeMath: '<S3>/TSamp'
     *
     * About '<S3>/TSamp':
     *  y = u * K where K = 1 / ( w * Ts )
     *   */
    rtb_TSamp_n = rtb_Gain5 * Furuta_Hardware_PID_P.TSamp_WtEt_h;

    /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' incorporates:
     *  Sum: '<S3>/Diff'
     *  UnitDelay: '<S3>/UD'
     *
     * Block description for '<S3>/Diff':
     *
     *  Add in CPU
     *
     * Block description for '<S3>/UD':
     *
     *  Store in Global RAM
     */
    Furuta_Hardware_PID_DW.DiscreteTransferFcn2_tmp = ((rtb_TSamp_n -
      Furuta_Hardware_PID_DW.UD_DSTATE_g) -
      Furuta_Hardware_PID_P.DiscreteTransferFcn2_DenCoef[1] *
      Furuta_Hardware_PID_DW.DiscreteTransferFcn2_states) /
      Furuta_Hardware_PID_P.DiscreteTransferFcn2_DenCoef[0];

    /* Gain: '<S7>/Gain2' incorporates:
     *  DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1'
     *  DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2'
     *  SignalConversion generated from: '<S7>/Gain2'
     */
    Furuta_Hardware_PID_B.Gain2 =
      (((Furuta_Hardware_PID_P.DiscreteTransferFcn1_NumCoef[0] *
         Furuta_Hardware_PID_DW.DiscreteTransferFcn1_tmp +
         Furuta_Hardware_PID_P.DiscreteTransferFcn1_NumCoef[1] *
         Furuta_Hardware_PID_DW.DiscreteTransferFcn1_states) *
        -Furuta_Hardware_PID_P.K5_opt[1] + -Furuta_Hardware_PID_P.K5_opt[0] *
        Furuta_Hardware_PID_B.DataTypeConversion2) +
       -Furuta_Hardware_PID_P.K5_opt[2] * rtb_Gain5) +
      (Furuta_Hardware_PID_P.DiscreteTransferFcn2_NumCoef[0] *
       Furuta_Hardware_PID_DW.DiscreteTransferFcn2_tmp +
       Furuta_Hardware_PID_P.DiscreteTransferFcn2_NumCoef[1] *
       Furuta_Hardware_PID_DW.DiscreteTransferFcn2_states) *
      -Furuta_Hardware_PID_P.K5_opt[3];
  }

  /* Sum: '<S7>/Sum' incorporates:
   *  Gain: '<S7>/Gain3'
   *  Integrator: '<S7>/Integrator'
   */
  Furuta_Hardware_PID_B.Sum = -Furuta_Hardware_PID_P.K5_opt[4] *
    Furuta_Hardware_PID_X.Integrator_CSTATE + Furuta_Hardware_PID_B.Gain2;

  /* Saturate: '<S7>/Saturation' */
  if (Furuta_Hardware_PID_B.Sum > Furuta_Hardware_PID_P.Saturation_UpperSat) {
    rtb_PWMlimit = Furuta_Hardware_PID_P.Saturation_UpperSat;
  } else if (Furuta_Hardware_PID_B.Sum <
             Furuta_Hardware_PID_P.Saturation_LowerSat) {
    rtb_PWMlimit = Furuta_Hardware_PID_P.Saturation_LowerSat;
  } else {
    rtb_PWMlimit = Furuta_Hardware_PID_B.Sum;
  }

  /* End of Saturate: '<S7>/Saturation' */

  /* Sum: '<S7>/Sum2' incorporates:
   *  Gain: '<S7>/Gain6'
   *  Sum: '<S7>/Sum1'
   */
  Furuta_Hardware_PID_B.Sum2 = 1.0 / (-Furuta_Hardware_PID_P.K5_opt[4] * 0.2) *
    (rtb_PWMlimit - Furuta_Hardware_PID_B.Sum) +
    Furuta_Hardware_PID_B.DataTypeConversion2;
  if (tmp) {
    /* Gain: '<Root>/Gain5' incorporates:
     *  Abs: '<Root>/Abs1'
     */
    rtb_Gain5 = Furuta_Hardware_PID_P.Gain5_Gain * fabs(rtb_Gain5);

    /* Relay: '<Root>/Relay1' */
    Furuta_Hardware_PID_DW.Relay1_Mode = ((rtb_Gain5 >=
      Furuta_Hardware_PID_P.Relay1_OnVal) || ((!(rtb_Gain5 <=
      Furuta_Hardware_PID_P.Relay1_OffVal)) &&
      Furuta_Hardware_PID_DW.Relay1_Mode));
    if (Furuta_Hardware_PID_DW.Relay1_Mode) {
      /* Relay: '<Root>/Relay1' */
      Furuta_Hardware_PID_B.Relay1 = Furuta_Hardware_PID_P.Relay1_YOn;
    } else {
      /* Relay: '<Root>/Relay1' */
      Furuta_Hardware_PID_B.Relay1 = Furuta_Hardware_PID_P.Relay1_YOff;
    }

    /* End of Relay: '<Root>/Relay1' */
  }

  /* Switch: '<Root>/Switch1' incorporates:
   *  Constant: '<Root>/Constant1'
   */
  if (!(Furuta_Hardware_PID_B.Relay1 != 0.0)) {
    rtb_PWMlimit = Furuta_Hardware_PID_P.Constant1_Value;
  }

  /* Gain: '<Root>/Gain4' incorporates:
   *  Gain: '<Root>/Gain'
   *  Switch: '<Root>/Switch1'
   */
  rtb_PWMlimit = Furuta_Hardware_PID_P.Gain_Gain * rtb_PWMlimit *
    Furuta_Hardware_PID_P.Gain4_Gain;

  /* Signum: '<S1>/Sign' */
  if (rtIsNaN(rtb_PWMlimit)) {
    rtb_Gain5 = (rtNaN);
  } else if (rtb_PWMlimit < 0.0) {
    rtb_Gain5 = -1.0;
  } else {
    rtb_Gain5 = (rtb_PWMlimit > 0.0);
  }

  /* Product: '<S1>/Product' incorporates:
   *  Abs: '<S1>/Abs1'
   *  Bias: '<S1>/Bias1'
   *  Gain: '<S1>/Gain4'
   *  Signum: '<S1>/Sign'
   */
  rtb_PWMlimit = (Furuta_Hardware_PID_P.Gain4_Gain_g * fabs(rtb_PWMlimit) +
                  Furuta_Hardware_PID_P.Bias1_Bias_l) * rtb_Gain5;

  /* Saturate: '<S4>/PWM limit' */
  if (rtb_PWMlimit > Furuta_Hardware_PID_P.PWMlimit_UpperSat) {
    rtb_PWMlimit = Furuta_Hardware_PID_P.PWMlimit_UpperSat;
  } else if (rtb_PWMlimit < Furuta_Hardware_PID_P.PWMlimit_LowerSat) {
    rtb_PWMlimit = Furuta_Hardware_PID_P.PWMlimit_LowerSat;
  }

  /* End of Saturate: '<S4>/PWM limit' */

  /* DataTypeConversion: '<S4>/Signed PWM' */
  rtb_Gain5 = fabs(rtb_PWMlimit);
  if (rtb_Gain5 < 4.503599627370496E+15) {
    if (rtb_Gain5 >= 0.5) {
      rtb_PWMlimit = floor(rtb_PWMlimit + 0.5);
    } else {
      rtb_PWMlimit *= 0.0;
    }
  }

  if (rtIsNaN(rtb_PWMlimit) || rtIsInf(rtb_PWMlimit)) {
    rtb_Gain5 = 0.0;
  } else {
    rtb_Gain5 = fmod(rtb_PWMlimit, 65536.0);
  }

  /* Gain: '<S4>/Motor polarity' incorporates:
   *  DataTypeConversion: '<S4>/Signed PWM'
   */
  rtb_Magnitude = (int16_T)(((rtb_Gain5 < 0.0 ? (int32_T)(int16_T)-(int16_T)
    (uint16_T)-rtb_Gain5 : (int32_T)(int16_T)(uint16_T)rtb_Gain5) *
    Furuta_Hardware_PID_P.Motorpolarity_Gain) >> 14);

  /* MATLABSystem: '<S4>/AIN1 GPIO12' incorporates:
   *  Constant: '<S8>/Constant'
   *  RelationalOperator: '<S8>/Compare'
   */
  writeDigitalPin(12, (uint8_T)(rtb_Magnitude >
    Furuta_Hardware_PID_P.Constant_Value));

  /* MATLABSystem: '<S4>/AIN2 GPIO14' incorporates:
   *  Constant: '<S9>/Constant'
   *  RelationalOperator: '<S9>/Compare'
   */
  writeDigitalPin(14, (uint8_T)(rtb_Magnitude <
    Furuta_Hardware_PID_P.Constant_Value_d));

  /* MATLABSystem: '<S4>/PWM GPIO19' */
  Furuta_Hardware_PID_DW.obj_c.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(19U);

  /* Abs: '<S4>/Magnitude' */
  if (rtb_Magnitude < 0) {
    rtb_Magnitude = (int16_T)-rtb_Magnitude;
  }

  /* MATLABSystem: '<S4>/PWM GPIO19' incorporates:
   *  Abs: '<S4>/Magnitude'
   *  DataTypeConversion: '<S4>/Duty'
   */
  MW_PWM_SetDutyCycle(Furuta_Hardware_PID_DW.obj_c.PWMDriverObj.MW_PWM_HANDLE,
                      -((real_T)(uint8_T)rtb_Magnitude * 255.0 / 255.0));
  if (rtmIsMajorTimeStep(Furuta_Hardware_PID_M)) {
    if (rtmIsMajorTimeStep(Furuta_Hardware_PID_M)) {
      /* Update for UnitDelay: '<S2>/UD'
       *
       * Block description for '<S2>/UD':
       *
       *  Store in Global RAM
       */
      Furuta_Hardware_PID_DW.UD_DSTATE = rtb_TSamp;

      /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
      Furuta_Hardware_PID_DW.DiscreteTransferFcn1_states =
        Furuta_Hardware_PID_DW.DiscreteTransferFcn1_tmp;

      /* Update for UnitDelay: '<S3>/UD'
       *
       * Block description for '<S3>/UD':
       *
       *  Store in Global RAM
       */
      Furuta_Hardware_PID_DW.UD_DSTATE_g = rtb_TSamp_n;

      /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
      Furuta_Hardware_PID_DW.DiscreteTransferFcn2_states =
        Furuta_Hardware_PID_DW.DiscreteTransferFcn2_tmp;
    }
  }                                    /* end MajorTimeStep */

  if (rtmIsMajorTimeStep(Furuta_Hardware_PID_M)) {
    rt_ertODEUpdateContinuousStates(&Furuta_Hardware_PID_M->solverInfo);

    /* Update absolute time for base rate */
    /* The "clockTick0" counts the number of times the code of this task has
     * been executed. The absolute time is the multiplication of "clockTick0"
     * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
     * overflow during the application lifespan selected.
     */
    ++Furuta_Hardware_PID_M->Timing.clockTick0;
    Furuta_Hardware_PID_M->Timing.t[0] = rtsiGetSolverStopTime
      (&Furuta_Hardware_PID_M->solverInfo);

    {
      /* Update absolute timer for sample time: [0.005s, 0.0s] */
      /* The "clockTick1" counts the number of times the code of this task has
       * been executed. The resolution of this integer timer is 0.005, which is the step size
       * of the task. Size of "clockTick1" ensures timer will not overflow during the
       * application lifespan selected.
       */
      Furuta_Hardware_PID_M->Timing.clockTick1++;
    }
  }                                    /* end MajorTimeStep */
}

/* Derivatives for root system: '<Root>' */
void Furuta_Hardware_PID_derivatives(void)
{
  XDot_Furuta_Hardware_PID_T *_rtXdot;
  _rtXdot = ((XDot_Furuta_Hardware_PID_T *) Furuta_Hardware_PID_M->derivs);

  /* Derivatives for Integrator: '<S7>/Integrator' */
  _rtXdot->Integrator_CSTATE = Furuta_Hardware_PID_B.Sum2;
}

/* Model initialize function */
void Furuta_Hardware_PID_initialize(void)
{
  /* Registration code */

  /* initialize non-finites */
  rt_InitInfAndNaN(sizeof(real_T));

  {
    /* Setup solver object */
    rtsiSetSimTimeStepPtr(&Furuta_Hardware_PID_M->solverInfo,
                          &Furuta_Hardware_PID_M->Timing.simTimeStep);
    rtsiSetTPtr(&Furuta_Hardware_PID_M->solverInfo, &rtmGetTPtr
                (Furuta_Hardware_PID_M));
    rtsiSetStepSizePtr(&Furuta_Hardware_PID_M->solverInfo,
                       &Furuta_Hardware_PID_M->Timing.stepSize0);
    rtsiSetdXPtr(&Furuta_Hardware_PID_M->solverInfo,
                 &Furuta_Hardware_PID_M->derivs);
    rtsiSetContStatesPtr(&Furuta_Hardware_PID_M->solverInfo, (real_T **)
                         &Furuta_Hardware_PID_M->contStates);
    rtsiSetNumContStatesPtr(&Furuta_Hardware_PID_M->solverInfo,
      &Furuta_Hardware_PID_M->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&Furuta_Hardware_PID_M->solverInfo,
      &Furuta_Hardware_PID_M->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&Furuta_Hardware_PID_M->solverInfo,
      &Furuta_Hardware_PID_M->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&Furuta_Hardware_PID_M->solverInfo,
      &Furuta_Hardware_PID_M->periodicContStateRanges);
    rtsiSetContStateDisabledPtr(&Furuta_Hardware_PID_M->solverInfo, (boolean_T**)
      &Furuta_Hardware_PID_M->contStateDisabled);
    rtsiSetErrorStatusPtr(&Furuta_Hardware_PID_M->solverInfo,
                          (&rtmGetErrorStatus(Furuta_Hardware_PID_M)));
    rtsiSetRTModelPtr(&Furuta_Hardware_PID_M->solverInfo, Furuta_Hardware_PID_M);
  }

  rtsiSetSimTimeStep(&Furuta_Hardware_PID_M->solverInfo, MAJOR_TIME_STEP);
  rtsiSetIsMinorTimeStepWithModeChange(&Furuta_Hardware_PID_M->solverInfo, false);
  rtsiSetIsContModeFrozen(&Furuta_Hardware_PID_M->solverInfo, false);
  Furuta_Hardware_PID_M->intgData.y = Furuta_Hardware_PID_M->odeY;
  Furuta_Hardware_PID_M->intgData.f[0] = Furuta_Hardware_PID_M->odeF[0];
  Furuta_Hardware_PID_M->intgData.f[1] = Furuta_Hardware_PID_M->odeF[1];
  Furuta_Hardware_PID_M->intgData.f[2] = Furuta_Hardware_PID_M->odeF[2];
  Furuta_Hardware_PID_M->contStates = ((X_Furuta_Hardware_PID_T *)
    &Furuta_Hardware_PID_X);
  Furuta_Hardware_PID_M->contStateDisabled = ((XDis_Furuta_Hardware_PID_T *)
    &Furuta_Hardware_PID_XDis);
  Furuta_Hardware_PID_M->Timing.tStart = (0.0);
  rtsiSetSolverData(&Furuta_Hardware_PID_M->solverInfo, (void *)
                    &Furuta_Hardware_PID_M->intgData);
  rtsiSetSolverName(&Furuta_Hardware_PID_M->solverInfo,"ode3");
  rtmSetTPtr(Furuta_Hardware_PID_M, &Furuta_Hardware_PID_M->Timing.tArray[0]);
  Furuta_Hardware_PID_M->Timing.stepSize0 = 0.005;

  /* InitializeConditions for UnitDelay: '<S6>/Previous count' */
  Furuta_Hardware_PID_DW.Previouscount_DSTATE =
    Furuta_Hardware_PID_P.Previouscount_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S5>/Previous count' */
  Furuta_Hardware_PID_DW.Previouscount_DSTATE_k =
    Furuta_Hardware_PID_P.Previouscount_InitialConditio_l;

  /* InitializeConditions for UnitDelay: '<S2>/UD'
   *
   * Block description for '<S2>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_PID_DW.UD_DSTATE =
    Furuta_Hardware_PID_P.DiscreteDerivative2_ICPrevScale;

  /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
  Furuta_Hardware_PID_DW.DiscreteTransferFcn1_states =
    Furuta_Hardware_PID_P.DiscreteTransferFcn1_InitialSta;

  /* InitializeConditions for UnitDelay: '<S3>/UD'
   *
   * Block description for '<S3>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_PID_DW.UD_DSTATE_g =
    Furuta_Hardware_PID_P.DiscreteDerivative3_ICPrevScale;

  /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
  Furuta_Hardware_PID_DW.DiscreteTransferFcn2_states =
    Furuta_Hardware_PID_P.DiscreteTransferFcn2_InitialSta;

  /* InitializeConditions for Integrator: '<S7>/Integrator' */
  Furuta_Hardware_PID_X.Integrator_CSTATE = Furuta_Hardware_PID_P.Integrator_IC;

  /* Start for MATLABSystem: '<S6>/Quadrature encoder' */
  Furuta_Hardware_PID_DW.obj_h.Index = 0U;
  Furuta_Hardware_PID_DW.obj_h.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PID_DW.obj_h.isSetupComplete = false;
  Furuta_Hardware_PID_DW.obj_h.isInitialized = 1;
  MW_EncoderSetup(27U, 26U, &Furuta_Hardware_PID_DW.obj_h.Index);
  Furuta_Hardware_PID_DW.obj_h.isSetupComplete = true;
  Furuta_Hardware_PID_DW.obj_h.TunablePropsChanged = false;

  /* InitializeConditions for MATLABSystem: '<S6>/Quadrature encoder' */
  MW_EncoderReset(Furuta_Hardware_PID_DW.obj_h.Index);

  /* Start for MATLABSystem: '<S5>/Quadrature encoder' */
  Furuta_Hardware_PID_DW.obj_j.Index = 0U;
  Furuta_Hardware_PID_DW.obj_j.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PID_DW.obj_j.isSetupComplete = false;
  Furuta_Hardware_PID_DW.obj_j.isInitialized = 1;
  MW_EncoderSetup(32U, 33U, &Furuta_Hardware_PID_DW.obj_j.Index);
  Furuta_Hardware_PID_DW.obj_j.isSetupComplete = true;
  Furuta_Hardware_PID_DW.obj_j.TunablePropsChanged = false;

  /* InitializeConditions for MATLABSystem: '<S5>/Quadrature encoder' */
  MW_EncoderReset(Furuta_Hardware_PID_DW.obj_j.Index);

  /* Start for MATLABSystem: '<S4>/AIN1 GPIO12' */
  Furuta_Hardware_PID_DW.obj_a.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PID_DW.obj_a.isInitialized = 1;
  digitalIOSetup(12, 1);
  Furuta_Hardware_PID_DW.obj_a.isSetupComplete = true;

  /* Start for MATLABSystem: '<S4>/AIN2 GPIO14' */
  Furuta_Hardware_PID_DW.obj.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PID_DW.obj.isInitialized = 1;
  digitalIOSetup(14, 1);
  Furuta_Hardware_PID_DW.obj.isSetupComplete = true;

  /* Start for MATLABSystem: '<S4>/PWM GPIO19' */
  Furuta_Hardware_PID_DW.obj_c.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PID_DW.obj_c.isInitialized = 1;
  Furuta_Hardware_PID_DW.obj_c.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_Open(19U,
    1000.0, 255.0);
  Furuta_Hardware_PID_DW.obj_c.isSetupComplete = true;
}

/* Model terminate function */
void Furuta_Hardware_PID_terminate(void)
{
  /* Terminate for MATLABSystem: '<S6>/Quadrature encoder' */
  if (!Furuta_Hardware_PID_DW.obj_h.matlabCodegenIsDeleted) {
    Furuta_Hardware_PID_DW.obj_h.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_PID_DW.obj_h.isInitialized == 1) &&
        Furuta_Hardware_PID_DW.obj_h.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S6>/Quadrature encoder' */

  /* Terminate for MATLABSystem: '<S5>/Quadrature encoder' */
  if (!Furuta_Hardware_PID_DW.obj_j.matlabCodegenIsDeleted) {
    Furuta_Hardware_PID_DW.obj_j.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_PID_DW.obj_j.isInitialized == 1) &&
        Furuta_Hardware_PID_DW.obj_j.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S5>/Quadrature encoder' */

  /* Terminate for MATLABSystem: '<S4>/AIN1 GPIO12' */
  if (!Furuta_Hardware_PID_DW.obj_a.matlabCodegenIsDeleted) {
    Furuta_Hardware_PID_DW.obj_a.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S4>/AIN1 GPIO12' */

  /* Terminate for MATLABSystem: '<S4>/AIN2 GPIO14' */
  if (!Furuta_Hardware_PID_DW.obj.matlabCodegenIsDeleted) {
    Furuta_Hardware_PID_DW.obj.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S4>/AIN2 GPIO14' */

  /* Terminate for MATLABSystem: '<S4>/PWM GPIO19' */
  if (!Furuta_Hardware_PID_DW.obj_c.matlabCodegenIsDeleted) {
    Furuta_Hardware_PID_DW.obj_c.matlabCodegenIsDeleted = true;
    Furuta_Hardw_SystemCore_release(&Furuta_Hardware_PID_DW.obj_c);
  }

  /* End of Terminate for MATLABSystem: '<S4>/PWM GPIO19' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
