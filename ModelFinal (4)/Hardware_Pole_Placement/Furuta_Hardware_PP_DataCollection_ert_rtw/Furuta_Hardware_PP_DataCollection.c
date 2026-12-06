/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_PP_DataCollection.c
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

#include "Furuta_Hardware_PP_DataCollection.h"
#include "Furuta_Hardware_PP_DataCollection_types.h"
#include "Furuta_Hardware_PP_DataCollection_private.h"
#include <math.h>
#include "rt_nonfinite.h"
#include "rtwtypes.h"
#include "multiword_types.h"
#include <float.h>

/* Block signals (default storage) */
B_Furuta_Hardware_PP_DataColl_T Furuta_Hardware_PP_DataCollec_B;

/* Block states (default storage) */
DW_Furuta_Hardware_PP_DataCol_T Furuta_Hardware_PP_DataColle_DW;

/* Real-time model */
static RT_MODEL_Furuta_Hardware_PP_D_T Furuta_Hardware_PP_DataColle_M_;
RT_MODEL_Furuta_Hardware_PP_D_T *const Furuta_Hardware_PP_DataColle_M =
  &Furuta_Hardware_PP_DataColle_M_;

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
void Furuta_Hardware_PP_DataCollection_step(void)
{
  int64m_T tmp;
  real_T DiscreteTransferFcn1_tmp;
  real_T DiscreteTransferFcn2_tmp;
  real_T rtb_TSamp_n;
  real_T v;
  int32_T rtb_Quadratureencoder_l_0;
  uint32_T tmp_0;
  uint32_T tmp_1;
  int16_T rtb_Magnitude;

  /* MATLABSystem: '<S5>/Quadrature encoder' */
  if (Furuta_Hardware_PP_DataColle_DW.obj_h.TunablePropsChanged) {
    Furuta_Hardware_PP_DataColle_DW.obj_h.TunablePropsChanged = false;
  }

  MW_EncoderRead(Furuta_Hardware_PP_DataColle_DW.obj_h.Index,
                 &rtb_Quadratureencoder_l_0);
  MW_EncoderReset(Furuta_Hardware_PP_DataColle_DW.obj_h.Index);

  /* Sum: '<S5>/Accumulate' incorporates:
   *  Gain: '<S5>/CCW sign'
   *  MATLABSystem: '<S5>/Quadrature encoder'
   *  UnitDelay: '<S5>/Previous count'
   */
  Furuta_Hardware_PP_DataCollec_B.Accumulate = mul_s32_loSR
    (Furuta_Hardware_PP_DataCollec_P.CCWsign_Gain, rtb_Quadratureencoder_l_0,
     30U) + Furuta_Hardware_PP_DataColle_DW.Previouscount_DSTATE;

  /* Gain: '<Root>/Gain' */
  tmp_0 = (uint32_T)Furuta_Hardware_PP_DataCollec_P.Gain_Gain;
  tmp_1 = (uint32_T)Furuta_Hardware_PP_DataCollec_B.Accumulate;
  sMultiWordMul(&tmp_0, 1, &tmp_1, 1, &tmp.chunks[0U], 2);

  /* DataTypeConversion: '<Root>/Data Type Conversion' */
  Furuta_Hardware_PP_DataCollec_B.DataTypeConversion = sMultiWord2Double
    (&tmp.chunks[0U], 2, 0) * 3.637978807091713E-12;

  /* MATLABSystem: '<S6>/Quadrature encoder' */
  if (Furuta_Hardware_PP_DataColle_DW.obj_m.TunablePropsChanged) {
    Furuta_Hardware_PP_DataColle_DW.obj_m.TunablePropsChanged = false;
  }

  MW_EncoderRead(Furuta_Hardware_PP_DataColle_DW.obj_m.Index,
                 &rtb_Quadratureencoder_l_0);
  MW_EncoderReset(Furuta_Hardware_PP_DataColle_DW.obj_m.Index);

  /* Sum: '<S6>/Accumulate' incorporates:
   *  Gain: '<S6>/CCW sign'
   *  MATLABSystem: '<S6>/Quadrature encoder'
   *  UnitDelay: '<S6>/Previous count'
   */
  Furuta_Hardware_PP_DataCollec_B.Accumulate_d = mul_s32_loSR
    (Furuta_Hardware_PP_DataCollec_P.CCWsign_Gain_o, rtb_Quadratureencoder_l_0,
     30U) + Furuta_Hardware_PP_DataColle_DW.Previouscount_DSTATE_m;

  /* DataTypeConversion: '<Root>/Data Type Conversion4' incorporates:
   *  DataTypeConversion: '<Root>/Data Type Conversion3'
   *  Gain: '<Root>/Gain1'
   */
  rtb_TSamp_n = Furuta_Hardware_PP_DataCollec_P.Gain1_Gain * (real32_T)
    Furuta_Hardware_PP_DataCollec_B.Accumulate_d;

  /* Bias: '<Root>/Bias' incorporates:
   *  Constant: '<Root>/Constant2'
   *  DataTypeConversion: '<Root>/Data Type Conversion4'
   *  Math: '<Root>/Mod'
   */
  Furuta_Hardware_PP_DataCollec_B.Bias = rt_modd_snf(rtb_TSamp_n,
    Furuta_Hardware_PP_DataCollec_P.Constant2_Value) +
    Furuta_Hardware_PP_DataCollec_P.Bias_Bias;

  /* SampleTimeMath: '<S2>/TSamp'
   *
   * About '<S2>/TSamp':
   *  y = u * K where K = 1 / ( w * Ts )
   *   */
  Furuta_Hardware_PP_DataCollec_B.TSamp =
    Furuta_Hardware_PP_DataCollec_B.DataTypeConversion *
    Furuta_Hardware_PP_DataCollec_P.TSamp_WtEt;

  /* Sum: '<S2>/Diff' incorporates:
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
  Furuta_Hardware_PP_DataCollec_B.Diff = Furuta_Hardware_PP_DataCollec_B.TSamp -
    Furuta_Hardware_PP_DataColle_DW.UD_DSTATE;

  /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
  DiscreteTransferFcn1_tmp = (Furuta_Hardware_PP_DataCollec_B.Diff -
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn1_DenCoef[1] *
    Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn1_states) /
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn1_DenCoef[0];

  /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
  Furuta_Hardware_PP_DataCollec_B.DiscreteTransferFcn1 =
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn1_NumCoef[0] *
    DiscreteTransferFcn1_tmp +
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn1_NumCoef[1] *
    Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn1_states;

  /* SampleTimeMath: '<S3>/TSamp'
   *
   * About '<S3>/TSamp':
   *  y = u * K where K = 1 / ( w * Ts )
   *   */
  rtb_TSamp_n *= Furuta_Hardware_PP_DataCollec_P.TSamp_WtEt_n;

  /* Sum: '<S3>/Diff' incorporates:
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
  Furuta_Hardware_PP_DataCollec_B.Diff_h = rtb_TSamp_n -
    Furuta_Hardware_PP_DataColle_DW.UD_DSTATE_f;

  /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
  DiscreteTransferFcn2_tmp = (Furuta_Hardware_PP_DataCollec_B.Diff_h -
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn2_DenCoef[1] *
    Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn2_states) /
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn2_DenCoef[0];

  /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
  Furuta_Hardware_PP_DataCollec_B.DiscreteTransferFcn2 =
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn2_NumCoef[0] *
    DiscreteTransferFcn2_tmp +
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn2_NumCoef[1] *
    Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn2_states;

  /* SignalConversion generated from: '<S7>/Gain1' */
  Furuta_Hardware_PP_DataCollec_B.x[0] =
    Furuta_Hardware_PP_DataCollec_B.DataTypeConversion;
  Furuta_Hardware_PP_DataCollec_B.x[1] =
    Furuta_Hardware_PP_DataCollec_B.DiscreteTransferFcn1;
  Furuta_Hardware_PP_DataCollec_B.x[2] = Furuta_Hardware_PP_DataCollec_B.Bias;
  Furuta_Hardware_PP_DataCollec_B.x[3] =
    Furuta_Hardware_PP_DataCollec_B.DiscreteTransferFcn2;

  /* Gain: '<S7>/Gain1' */
  Furuta_Hardware_PP_DataCollec_B.V_requested =
    ((-Furuta_Hardware_PP_DataCollec_P.Kv[0] *
      Furuta_Hardware_PP_DataCollec_B.x[0] +
      -Furuta_Hardware_PP_DataCollec_P.Kv[1] *
      Furuta_Hardware_PP_DataCollec_B.x[1]) +
     -Furuta_Hardware_PP_DataCollec_P.Kv[2] * Furuta_Hardware_PP_DataCollec_B.x
     [2]) + -Furuta_Hardware_PP_DataCollec_P.Kv[3] *
    Furuta_Hardware_PP_DataCollec_B.x[3];

  /* Saturate: '<S7>/Saturation' */
  if (Furuta_Hardware_PP_DataCollec_B.V_requested >
      Furuta_Hardware_PP_DataCollec_P.V_max) {
    /* Saturate: '<S7>/Saturation' */
    Furuta_Hardware_PP_DataCollec_B.V_applied =
      Furuta_Hardware_PP_DataCollec_P.V_max;
  } else if (Furuta_Hardware_PP_DataCollec_B.V_requested <
             -Furuta_Hardware_PP_DataCollec_P.V_max) {
    /* Saturate: '<S7>/Saturation' */
    Furuta_Hardware_PP_DataCollec_B.V_applied =
      -Furuta_Hardware_PP_DataCollec_P.V_max;
  } else {
    /* Saturate: '<S7>/Saturation' */
    Furuta_Hardware_PP_DataCollec_B.V_applied =
      Furuta_Hardware_PP_DataCollec_B.V_requested;
  }

  /* End of Saturate: '<S7>/Saturation' */

  /* Gain: '<Root>/Gain3' incorporates:
   *  Abs: '<Root>/Abs'
   */
  Furuta_Hardware_PP_DataCollec_B.PWMlimit =
    Furuta_Hardware_PP_DataCollec_P.Gain3_Gain * fabs
    (Furuta_Hardware_PP_DataCollec_B.Bias);

  /* Relay: '<Root>/Relay' */
  Furuta_Hardware_PP_DataColle_DW.Relay_Mode =
    ((Furuta_Hardware_PP_DataCollec_B.PWMlimit >=
      Furuta_Hardware_PP_DataCollec_P.Relay_OnVal) ||
     ((!(Furuta_Hardware_PP_DataCollec_B.PWMlimit <=
         Furuta_Hardware_PP_DataCollec_P.Relay_OffVal)) &&
      Furuta_Hardware_PP_DataColle_DW.Relay_Mode));
  if (Furuta_Hardware_PP_DataColle_DW.Relay_Mode) {
    /* Relay: '<Root>/Relay' */
    Furuta_Hardware_PP_DataCollec_B.Relay =
      Furuta_Hardware_PP_DataCollec_P.Relay_YOn;
  } else {
    /* Relay: '<Root>/Relay' */
    Furuta_Hardware_PP_DataCollec_B.Relay =
      Furuta_Hardware_PP_DataCollec_P.Relay_YOff;
  }

  /* End of Relay: '<Root>/Relay' */

  /* Switch: '<Root>/Switch' */
  if (Furuta_Hardware_PP_DataCollec_B.Relay != 0.0) {
    /* Switch: '<Root>/Switch' */
    Furuta_Hardware_PP_DataCollec_B.Switch =
      Furuta_Hardware_PP_DataCollec_B.V_applied;
  } else {
    /* Switch: '<Root>/Switch' incorporates:
     *  Constant: '<Root>/Constant'
     */
    Furuta_Hardware_PP_DataCollec_B.Switch =
      Furuta_Hardware_PP_DataCollec_P.Constant_Value;
  }

  /* End of Switch: '<Root>/Switch' */
  /* Gain: '<Root>/Gain2' */
  Furuta_Hardware_PP_DataCollec_B.PWMlimit =
    Furuta_Hardware_PP_DataCollec_P.Gain2_Gain *
    Furuta_Hardware_PP_DataCollec_B.Switch;

  /* Signum: '<S1>/Sign' */
  if (rtIsNaN(Furuta_Hardware_PP_DataCollec_B.PWMlimit)) {
    v = (rtNaN);
  } else if (Furuta_Hardware_PP_DataCollec_B.PWMlimit < 0.0) {
    v = -1.0;
  } else {
    v = (Furuta_Hardware_PP_DataCollec_B.PWMlimit > 0.0);
  }

  /* Product: '<S1>/Product' incorporates:
   *  Abs: '<S1>/Abs1'
   *  Bias: '<S1>/Bias1'
   *  Gain: '<S1>/Gain4'
   *  Signum: '<S1>/Sign'
   */
  Furuta_Hardware_PP_DataCollec_B.PWMlimit =
    (Furuta_Hardware_PP_DataCollec_P.Gain4_Gain * fabs
     (Furuta_Hardware_PP_DataCollec_B.PWMlimit) +
     Furuta_Hardware_PP_DataCollec_P.Bias1_Bias) * v;

  /* Saturate: '<S4>/PWM limit' */
  if (Furuta_Hardware_PP_DataCollec_B.PWMlimit >
      Furuta_Hardware_PP_DataCollec_P.PWMlimit_UpperSat) {
    Furuta_Hardware_PP_DataCollec_B.PWMlimit =
      Furuta_Hardware_PP_DataCollec_P.PWMlimit_UpperSat;
  } else if (Furuta_Hardware_PP_DataCollec_B.PWMlimit <
             Furuta_Hardware_PP_DataCollec_P.PWMlimit_LowerSat) {
    Furuta_Hardware_PP_DataCollec_B.PWMlimit =
      Furuta_Hardware_PP_DataCollec_P.PWMlimit_LowerSat;
  }

  /* End of Saturate: '<S4>/PWM limit' */

  /* DataTypeConversion: '<S4>/Signed PWM' */
  v = fabs(Furuta_Hardware_PP_DataCollec_B.PWMlimit);
  if (v < 4.503599627370496E+15) {
    if (v >= 0.5) {
      Furuta_Hardware_PP_DataCollec_B.PWMlimit = floor
        (Furuta_Hardware_PP_DataCollec_B.PWMlimit + 0.5);
    } else {
      Furuta_Hardware_PP_DataCollec_B.PWMlimit *= 0.0;
    }
  }

  if (rtIsNaN(Furuta_Hardware_PP_DataCollec_B.PWMlimit) || rtIsInf
      (Furuta_Hardware_PP_DataCollec_B.PWMlimit)) {
    v = 0.0;
  } else {
    v = fmod(Furuta_Hardware_PP_DataCollec_B.PWMlimit, 65536.0);
  }

  /* DataTypeConversion: '<S4>/Signed PWM' */
  Furuta_Hardware_PP_DataCollec_B.SignedPWM = (int16_T)(v < 0.0 ? (int32_T)
    (int16_T)-(int16_T)(uint16_T)-v : (int32_T)(int16_T)(uint16_T)v);

  /* Gain: '<S4>/Motor polarity' */
  rtb_Magnitude = (int16_T)((Furuta_Hardware_PP_DataCollec_P.Motorpolarity_Gain *
    Furuta_Hardware_PP_DataCollec_B.SignedPWM) >> 14);

  /* MATLABSystem: '<S4>/AIN1 GPIO12' incorporates:
   *  Constant: '<S8>/Constant'
   *  RelationalOperator: '<S8>/Compare'
   */
  writeDigitalPin(12, (uint8_T)(rtb_Magnitude >
    Furuta_Hardware_PP_DataCollec_P.Constant_Value_m));

  /* MATLABSystem: '<S4>/AIN2 GPIO14' incorporates:
   *  Constant: '<S9>/Constant'
   *  RelationalOperator: '<S9>/Compare'
   */
  writeDigitalPin(14, (uint8_T)(rtb_Magnitude <
    Furuta_Hardware_PP_DataCollec_P.Constant_Value_o));

  /* MATLABSystem: '<S4>/PWM GPIO19' */
  Furuta_Hardware_PP_DataColle_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE =
    MW_PWM_GetHandle(19U);

  /* Abs: '<S4>/Magnitude' */
  if (rtb_Magnitude < 0) {
    rtb_Magnitude = (int16_T)-rtb_Magnitude;
  }

  /* MATLABSystem: '<S4>/PWM GPIO19' incorporates:
   *  Abs: '<S4>/Magnitude'
   *  DataTypeConversion: '<S4>/Duty'
   */
  MW_PWM_SetDutyCycle
    (Furuta_Hardware_PP_DataColle_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE, -((real_T)
      (uint8_T)rtb_Magnitude * 255.0 / 255.0));

  /* Update for UnitDelay: '<S5>/Previous count' */
  Furuta_Hardware_PP_DataColle_DW.Previouscount_DSTATE =
    Furuta_Hardware_PP_DataCollec_B.Accumulate;

  /* Update for UnitDelay: '<S6>/Previous count' */
  Furuta_Hardware_PP_DataColle_DW.Previouscount_DSTATE_m =
    Furuta_Hardware_PP_DataCollec_B.Accumulate_d;

  /* Update for UnitDelay: '<S2>/UD'
   *
   * Block description for '<S2>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_PP_DataColle_DW.UD_DSTATE =
    Furuta_Hardware_PP_DataCollec_B.TSamp;

  /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
  Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn1_states =
    DiscreteTransferFcn1_tmp;

  /* Update for UnitDelay: '<S3>/UD'
   *
   * Block description for '<S3>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_PP_DataColle_DW.UD_DSTATE_f = rtb_TSamp_n;

  /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
  Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn2_states =
    DiscreteTransferFcn2_tmp;

  /* Update absolute time for base rate */
  /* The "clockTick0" counts the number of times the code of this task has
   * been executed. The absolute time is the multiplication of "clockTick0"
   * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
   * overflow during the application lifespan selected.
   */
  Furuta_Hardware_PP_DataColle_M->Timing.taskTime0 =
    ((time_T)(++Furuta_Hardware_PP_DataColle_M->Timing.clockTick0)) *
    Furuta_Hardware_PP_DataColle_M->Timing.stepSize0;
}

/* Model initialize function */
void Furuta_Hardware_PP_DataCollection_initialize(void)
{
  /* Registration code */

  /* initialize non-finites */
  rt_InitInfAndNaN(sizeof(real_T));
  rtmSetTFinal(Furuta_Hardware_PP_DataColle_M, 20.0);
  Furuta_Hardware_PP_DataColle_M->Timing.stepSize0 = 0.005;

  /* External mode info */
  Furuta_Hardware_PP_DataColle_M->Sizes.checksums[0] = (3952010196U);
  Furuta_Hardware_PP_DataColle_M->Sizes.checksums[1] = (4185250575U);
  Furuta_Hardware_PP_DataColle_M->Sizes.checksums[2] = (2107502596U);
  Furuta_Hardware_PP_DataColle_M->Sizes.checksums[3] = (2753587193U);

  {
    static const sysRanDType rtAlwaysEnabled = SUBSYS_RAN_BC_ENABLE;
    static RTWExtModeInfo rt_ExtModeInfo;
    static const sysRanDType *systemRan[7];
    Furuta_Hardware_PP_DataColle_M->extModeInfo = (&rt_ExtModeInfo);
    rteiSetSubSystemActiveVectorAddresses(&rt_ExtModeInfo, systemRan);
    systemRan[0] = &rtAlwaysEnabled;
    systemRan[1] = &rtAlwaysEnabled;
    systemRan[2] = &rtAlwaysEnabled;
    systemRan[3] = &rtAlwaysEnabled;
    systemRan[4] = &rtAlwaysEnabled;
    systemRan[5] = &rtAlwaysEnabled;
    systemRan[6] = &rtAlwaysEnabled;
    rteiSetModelMappingInfoPtr(Furuta_Hardware_PP_DataColle_M->extModeInfo,
      &Furuta_Hardware_PP_DataColle_M->SpecialInfo.mappingInfo);
    rteiSetChecksumsPtr(Furuta_Hardware_PP_DataColle_M->extModeInfo,
                        Furuta_Hardware_PP_DataColle_M->Sizes.checksums);
    rteiSetTPtr(Furuta_Hardware_PP_DataColle_M->extModeInfo, rtmGetTPtr
                (Furuta_Hardware_PP_DataColle_M));
  }

  /* InitializeConditions for UnitDelay: '<S5>/Previous count' */
  Furuta_Hardware_PP_DataColle_DW.Previouscount_DSTATE =
    Furuta_Hardware_PP_DataCollec_P.Previouscount_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S6>/Previous count' */
  Furuta_Hardware_PP_DataColle_DW.Previouscount_DSTATE_m =
    Furuta_Hardware_PP_DataCollec_P.Previouscount_InitialConditio_m;

  /* InitializeConditions for UnitDelay: '<S2>/UD'
   *
   * Block description for '<S2>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_PP_DataColle_DW.UD_DSTATE =
    Furuta_Hardware_PP_DataCollec_P.DiscreteDerivative_ICPrevScaled;

  /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
  Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn1_states =
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn1_InitialSta;

  /* InitializeConditions for UnitDelay: '<S3>/UD'
   *
   * Block description for '<S3>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_PP_DataColle_DW.UD_DSTATE_f =
    Furuta_Hardware_PP_DataCollec_P.DiscreteDerivative1_ICPrevScale;

  /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
  Furuta_Hardware_PP_DataColle_DW.DiscreteTransferFcn2_states =
    Furuta_Hardware_PP_DataCollec_P.DiscreteTransferFcn2_InitialSta;

  /* Start for MATLABSystem: '<S5>/Quadrature encoder' */
  Furuta_Hardware_PP_DataColle_DW.obj_h.Index = 0U;
  Furuta_Hardware_PP_DataColle_DW.obj_h.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PP_DataColle_DW.obj_h.isSetupComplete = false;
  Furuta_Hardware_PP_DataColle_DW.obj_h.isInitialized = 1;
  MW_EncoderSetup(32U, 33U, &Furuta_Hardware_PP_DataColle_DW.obj_h.Index);
  Furuta_Hardware_PP_DataColle_DW.obj_h.isSetupComplete = true;
  Furuta_Hardware_PP_DataColle_DW.obj_h.TunablePropsChanged = false;

  /* InitializeConditions for MATLABSystem: '<S5>/Quadrature encoder' */
  MW_EncoderReset(Furuta_Hardware_PP_DataColle_DW.obj_h.Index);

  /* Start for MATLABSystem: '<S6>/Quadrature encoder' */
  Furuta_Hardware_PP_DataColle_DW.obj_m.Index = 0U;
  Furuta_Hardware_PP_DataColle_DW.obj_m.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PP_DataColle_DW.obj_m.isSetupComplete = false;
  Furuta_Hardware_PP_DataColle_DW.obj_m.isInitialized = 1;
  MW_EncoderSetup(27U, 26U, &Furuta_Hardware_PP_DataColle_DW.obj_m.Index);
  Furuta_Hardware_PP_DataColle_DW.obj_m.isSetupComplete = true;
  Furuta_Hardware_PP_DataColle_DW.obj_m.TunablePropsChanged = false;

  /* InitializeConditions for MATLABSystem: '<S6>/Quadrature encoder' */
  MW_EncoderReset(Furuta_Hardware_PP_DataColle_DW.obj_m.Index);

  /* Start for MATLABSystem: '<S4>/AIN1 GPIO12' */
  Furuta_Hardware_PP_DataColle_DW.obj_l.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PP_DataColle_DW.obj_l.isInitialized = 1;
  digitalIOSetup(12, 1);
  Furuta_Hardware_PP_DataColle_DW.obj_l.isSetupComplete = true;

  /* Start for MATLABSystem: '<S4>/AIN2 GPIO14' */
  Furuta_Hardware_PP_DataColle_DW.obj.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PP_DataColle_DW.obj.isInitialized = 1;
  digitalIOSetup(14, 1);
  Furuta_Hardware_PP_DataColle_DW.obj.isSetupComplete = true;

  /* Start for MATLABSystem: '<S4>/PWM GPIO19' */
  Furuta_Hardware_PP_DataColle_DW.obj_n.matlabCodegenIsDeleted = false;
  Furuta_Hardware_PP_DataColle_DW.obj_n.isInitialized = 1;
  Furuta_Hardware_PP_DataColle_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_Open
    (19U, 1000.0, 255.0);
  Furuta_Hardware_PP_DataColle_DW.obj_n.isSetupComplete = true;
}

/* Model terminate function */
void Furuta_Hardware_PP_DataCollection_terminate(void)
{
  /* Terminate for MATLABSystem: '<S5>/Quadrature encoder' */
  if (!Furuta_Hardware_PP_DataColle_DW.obj_h.matlabCodegenIsDeleted) {
    Furuta_Hardware_PP_DataColle_DW.obj_h.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_PP_DataColle_DW.obj_h.isInitialized == 1) &&
        Furuta_Hardware_PP_DataColle_DW.obj_h.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S5>/Quadrature encoder' */

  /* Terminate for MATLABSystem: '<S6>/Quadrature encoder' */
  if (!Furuta_Hardware_PP_DataColle_DW.obj_m.matlabCodegenIsDeleted) {
    Furuta_Hardware_PP_DataColle_DW.obj_m.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_PP_DataColle_DW.obj_m.isInitialized == 1) &&
        Furuta_Hardware_PP_DataColle_DW.obj_m.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S6>/Quadrature encoder' */
  /* Terminate for MATLABSystem: '<S4>/AIN1 GPIO12' */
  if (!Furuta_Hardware_PP_DataColle_DW.obj_l.matlabCodegenIsDeleted) {
    Furuta_Hardware_PP_DataColle_DW.obj_l.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S4>/AIN1 GPIO12' */

  /* Terminate for MATLABSystem: '<S4>/AIN2 GPIO14' */
  if (!Furuta_Hardware_PP_DataColle_DW.obj.matlabCodegenIsDeleted) {
    Furuta_Hardware_PP_DataColle_DW.obj.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S4>/AIN2 GPIO14' */

  /* Terminate for MATLABSystem: '<S4>/PWM GPIO19' */
  if (!Furuta_Hardware_PP_DataColle_DW.obj_n.matlabCodegenIsDeleted) {
    Furuta_Hardware_PP_DataColle_DW.obj_n.matlabCodegenIsDeleted = true;
    Furuta_Hardw_SystemCore_release(&Furuta_Hardware_PP_DataColle_DW.obj_n);
  }

  /* End of Terminate for MATLABSystem: '<S4>/PWM GPIO19' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
