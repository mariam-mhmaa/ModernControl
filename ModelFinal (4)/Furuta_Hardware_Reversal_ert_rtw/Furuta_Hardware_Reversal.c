/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_Reversal.c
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
#include "Furuta_Hardware_Reversal_types.h"
#include "rt_nonfinite.h"
#include "Furuta_Hardware_Reversal_private.h"
#include <math.h>
#include "rtwtypes.h"

/* Block signals (default storage) */
B_Furuta_Hardware_Reversal_T Furuta_Hardware_Reversal_B;

/* Block states (default storage) */
DW_Furuta_Hardware_Reversal_T Furuta_Hardware_Reversal_DW;

/* Real-time model */
static RT_MODEL_Furuta_Hardware_Reve_T Furuta_Hardware_Reversal_M_;
RT_MODEL_Furuta_Hardware_Reve_T *const Furuta_Hardware_Reversal_M =
  &Furuta_Hardware_Reversal_M_;

/* Forward declaration for local functions */
static void Furuta_Hardw_SystemCore_release(codertarget_arduinobase_inter_T *obj);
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

real_T rt_roundd_snf(real_T u)
{
  real_T y;
  if (fabs(u) < 4.503599627370496E+15) {
    if (u >= 0.5) {
      y = floor(u + 0.5);
    } else if (u > -0.5) {
      y = u * 0.0;
    } else {
      y = ceil(u - 0.5);
    }
  } else {
    y = u;
  }

  return y;
}

static void Furuta_Hardw_SystemCore_release(codertarget_arduinobase_inter_T *obj)
{
  /* Start for MATLABSystem: '<S1>/PWM GPIO19' */
  if ((obj->isInitialized == 1) && obj->isSetupComplete) {
    obj->PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(19U);
    MW_PWM_SetDutyCycle(obj->PWMDriverObj.MW_PWM_HANDLE, -0.0);
    obj->PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(19U);
    MW_PWM_Close(obj->PWMDriverObj.MW_PWM_HANDLE);
  }

  /* End of Start for MATLABSystem: '<S1>/PWM GPIO19' */
}

/* Model step function */
void Furuta_Hardware_Reversal_step(void)
{
  real_T progress;
  real_T pwm;
  real_T x;
  int32_T amp;
  uint32_T tmp;
  uint32_T tmp_0;
  int16_T rtb_Magnitude;

  /* MATLABSystem: '<S2>/Quadrature encoder' */
  if (Furuta_Hardware_Reversal_DW.obj_h.TunablePropsChanged) {
    Furuta_Hardware_Reversal_DW.obj_h.TunablePropsChanged = false;
  }

  MW_EncoderRead(Furuta_Hardware_Reversal_DW.obj_h.Index, &amp);
  MW_EncoderReset(Furuta_Hardware_Reversal_DW.obj_h.Index);

  /* Sum: '<S2>/Accumulate' incorporates:
   *  Gain: '<S2>/CCW sign'
   *  MATLABSystem: '<S2>/Quadrature encoder'
   *  UnitDelay: '<S2>/Previous count'
   */
  Furuta_Hardware_Reversal_B.Accumulate = mul_s32_loSR
    (Furuta_Hardware_Reversal_P.CCWsign_Gain, amp, 30U) +
    Furuta_Hardware_Reversal_DW.Previouscount_DSTATE;

  /* MATLAB Function: '<Root>/Revolution Limiter' incorporates:
   *  Constant: '<Root>/Constant'
   */
  pwm = 0.0;
  if (!(Furuta_Hardware_Reversal_DW.state == 3.0)) {
    if (rtIsInf(Furuta_Hardware_Reversal_P.Constant_Value) || rtIsNaN
        (Furuta_Hardware_Reversal_P.Constant_Value)) {
      Furuta_Hardware_Reversal_DW.state = 3.0;
    } else {
      x = rt_roundd_snf(Furuta_Hardware_Reversal_P.Constant_Value);
      if ((x <= 0.0) || rtIsNaN(x)) {
        x = 0.0;
      }

      if (x >= 255.0) {
        amp = 255;
      } else {
        amp = (int32_T)x;
      }

      if (Furuta_Hardware_Reversal_DW.state == 0.0) {
        if (amp != 0) {
          Furuta_Hardware_Reversal_DW.origin =
            Furuta_Hardware_Reversal_B.Accumulate;
          Furuta_Hardware_Reversal_DW.lastCount =
            Furuta_Hardware_Reversal_B.Accumulate;
          Furuta_Hardware_Reversal_DW.direction = 1.0;
          Furuta_Hardware_Reversal_DW.best = 0.0;
          Furuta_Hardware_Reversal_DW.stalled = 0.0;
          Furuta_Hardware_Reversal_DW.state = 1.0;
          pwm = amp;
        }
      } else {
        x = (real_T)Furuta_Hardware_Reversal_B.Accumulate -
          Furuta_Hardware_Reversal_DW.origin;
        if ((amp == 0) && (Furuta_Hardware_Reversal_DW.state != 4.0)) {
          Furuta_Hardware_Reversal_DW.state = 4.0;
          Furuta_Hardware_Reversal_DW.paused = 0.0;
          Furuta_Hardware_Reversal_DW.quiet = 0.0;
        }

        if (Furuta_Hardware_Reversal_DW.state == 4.0) {
          if (Furuta_Hardware_Reversal_DW.paused + 1.0 <= 400.0) {
            Furuta_Hardware_Reversal_DW.paused++;
          } else {
            Furuta_Hardware_Reversal_DW.paused = 400.0;
          }

          if (Furuta_Hardware_Reversal_B.Accumulate ==
              Furuta_Hardware_Reversal_DW.lastCount) {
            if (Furuta_Hardware_Reversal_DW.quiet + 1.0 <= 20.0) {
              Furuta_Hardware_Reversal_DW.quiet++;
            } else {
              Furuta_Hardware_Reversal_DW.quiet = 20.0;
            }
          } else {
            Furuta_Hardware_Reversal_DW.quiet = 0.0;
          }

          if ((Furuta_Hardware_Reversal_DW.paused >= 400.0) &&
              (Furuta_Hardware_Reversal_DW.quiet < 20.0)) {
            Furuta_Hardware_Reversal_DW.state = 3.0;
          } else if ((amp > 0) && (Furuta_Hardware_Reversal_DW.paused >= 50.0) &&
                     (Furuta_Hardware_Reversal_DW.quiet >= 20.0)) {
            if (x >= 2700.0) {
              Furuta_Hardware_Reversal_DW.direction = -1.0;
            } else if (x <= 0.0) {
              Furuta_Hardware_Reversal_DW.direction = 1.0;
            }

            Furuta_Hardware_Reversal_DW.best =
              Furuta_Hardware_Reversal_DW.direction * x;
            Furuta_Hardware_Reversal_DW.stalled = 0.0;
            Furuta_Hardware_Reversal_DW.state = 1.0;
          }

          Furuta_Hardware_Reversal_DW.lastCount =
            Furuta_Hardware_Reversal_B.Accumulate;
        } else if (Furuta_Hardware_Reversal_DW.state == 1.0) {
          progress = Furuta_Hardware_Reversal_DW.direction * x;
          if (progress > Furuta_Hardware_Reversal_DW.best) {
            Furuta_Hardware_Reversal_DW.best = progress;
            Furuta_Hardware_Reversal_DW.stalled = 0.0;
          } else {
            Furuta_Hardware_Reversal_DW.stalled++;
          }

          if (Furuta_Hardware_Reversal_DW.best - progress > 30.0) {
            Furuta_Hardware_Reversal_DW.state = 3.0;
          } else if (Furuta_Hardware_Reversal_DW.stalled >= 200.0) {
            Furuta_Hardware_Reversal_DW.state = 3.0;
          } else {
            if (((Furuta_Hardware_Reversal_DW.direction > 0.0) && (x >= 2700.0))
                || ((Furuta_Hardware_Reversal_DW.direction < 0.0) && (x <= 0.0)))
            {
              Furuta_Hardware_Reversal_DW.state = 2.0;
              Furuta_Hardware_Reversal_DW.paused = 0.0;
              Furuta_Hardware_Reversal_DW.quiet = 0.0;
            } else {
              pwm = Furuta_Hardware_Reversal_DW.direction * (real_T)amp;
            }

            Furuta_Hardware_Reversal_DW.lastCount =
              Furuta_Hardware_Reversal_B.Accumulate;
          }
        } else if (Furuta_Hardware_Reversal_DW.state == 2.0) {
          Furuta_Hardware_Reversal_DW.paused++;
          if (Furuta_Hardware_Reversal_B.Accumulate ==
              Furuta_Hardware_Reversal_DW.lastCount) {
            Furuta_Hardware_Reversal_DW.quiet++;
          } else {
            Furuta_Hardware_Reversal_DW.quiet = 0.0;
          }

          if (Furuta_Hardware_Reversal_DW.paused >= 400.0) {
            Furuta_Hardware_Reversal_DW.state = 3.0;
          } else {
            if ((Furuta_Hardware_Reversal_DW.paused >= 50.0) &&
                (Furuta_Hardware_Reversal_DW.quiet >= 20.0)) {
              Furuta_Hardware_Reversal_DW.direction =
                -Furuta_Hardware_Reversal_DW.direction;
              if (x >= 2700.0) {
                Furuta_Hardware_Reversal_DW.direction = -1.0;
              }

              if (x <= 0.0) {
                Furuta_Hardware_Reversal_DW.direction = 1.0;
              }

              Furuta_Hardware_Reversal_DW.best =
                Furuta_Hardware_Reversal_DW.direction * x;
              Furuta_Hardware_Reversal_DW.stalled = 0.0;
              Furuta_Hardware_Reversal_DW.state = 1.0;
            }

            Furuta_Hardware_Reversal_DW.lastCount =
              Furuta_Hardware_Reversal_B.Accumulate;
          }
        } else {
          Furuta_Hardware_Reversal_DW.lastCount =
            Furuta_Hardware_Reversal_B.Accumulate;
        }
      }
    }
  }

  /* End of MATLAB Function: '<Root>/Revolution Limiter' */

  /* Saturate: '<S1>/PWM limit' */
  if (pwm > Furuta_Hardware_Reversal_P.PWMlimit_UpperSat) {
    pwm = Furuta_Hardware_Reversal_P.PWMlimit_UpperSat;
  } else if (pwm < Furuta_Hardware_Reversal_P.PWMlimit_LowerSat) {
    pwm = Furuta_Hardware_Reversal_P.PWMlimit_LowerSat;
  }

  /* End of Saturate: '<S1>/PWM limit' */

  /* DataTypeConversion: '<S1>/Signed PWM' */
  x = fabs(pwm);
  if (x < 4.503599627370496E+15) {
    if (x >= 0.5) {
      pwm = floor(pwm + 0.5);
    } else {
      pwm *= 0.0;
    }
  }

  if (rtIsNaN(pwm) || rtIsInf(pwm)) {
    pwm = 0.0;
  } else {
    pwm = fmod(pwm, 65536.0);
  }

  /* DataTypeConversion: '<S1>/Signed PWM' */
  Furuta_Hardware_Reversal_B.SignedPWM = (int16_T)(pwm < 0.0 ? (int32_T)(int16_T)
    -(int16_T)(uint16_T)-pwm : (int32_T)(int16_T)(uint16_T)pwm);

  /* Gain: '<S1>/Motor polarity' */
  rtb_Magnitude = (int16_T)((Furuta_Hardware_Reversal_P.Motorpolarity_Gain *
    Furuta_Hardware_Reversal_B.SignedPWM) >> 14);

  /* MATLABSystem: '<S1>/AIN1 GPIO12' incorporates:
   *  Constant: '<S5>/Constant'
   *  RelationalOperator: '<S5>/Compare'
   */
  writeDigitalPin(12, (uint8_T)(rtb_Magnitude >
    Furuta_Hardware_Reversal_P.Constant_Value_m));

  /* MATLABSystem: '<S1>/AIN2 GPIO14' incorporates:
   *  Constant: '<S6>/Constant'
   *  RelationalOperator: '<S6>/Compare'
   */
  writeDigitalPin(14, (uint8_T)(rtb_Magnitude <
    Furuta_Hardware_Reversal_P.Constant_Value_o));

  /* MATLABSystem: '<S1>/PWM GPIO19' */
  Furuta_Hardware_Reversal_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE =
    MW_PWM_GetHandle(19U);

  /* Abs: '<S1>/Magnitude' */
  if (rtb_Magnitude < 0) {
    rtb_Magnitude = (int16_T)-rtb_Magnitude;
  }

  /* MATLABSystem: '<S1>/PWM GPIO19' incorporates:
   *  Abs: '<S1>/Magnitude'
   *  DataTypeConversion: '<S1>/Duty'
   */
  MW_PWM_SetDutyCycle
    (Furuta_Hardware_Reversal_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE, -((real_T)
      (uint8_T)rtb_Magnitude * 255.0 / 255.0));

  /* Gain: '<Root>/Gain' */
  tmp = (uint32_T)Furuta_Hardware_Reversal_P.Gain_Gain;
  tmp_0 = (uint32_T)Furuta_Hardware_Reversal_B.Accumulate;
  sMultiWordMul(&tmp, 1, &tmp_0, 1, &Furuta_Hardware_Reversal_B.Gain.chunks[0U],
                2);

  /* MATLABSystem: '<S3>/Quadrature encoder' */
  if (Furuta_Hardware_Reversal_DW.obj_m.TunablePropsChanged) {
    Furuta_Hardware_Reversal_DW.obj_m.TunablePropsChanged = false;
  }

  MW_EncoderRead(Furuta_Hardware_Reversal_DW.obj_m.Index, &amp);
  MW_EncoderReset(Furuta_Hardware_Reversal_DW.obj_m.Index);

  /* Sum: '<S3>/Accumulate' incorporates:
   *  Gain: '<S3>/CCW sign'
   *  MATLABSystem: '<S3>/Quadrature encoder'
   *  UnitDelay: '<S3>/Previous count'
   */
  Furuta_Hardware_Reversal_B.Accumulate_d = mul_s32_loSR
    (Furuta_Hardware_Reversal_P.CCWsign_Gain_o, amp, 31U) +
    Furuta_Hardware_Reversal_DW.Previouscount_DSTATE_m;

  /* Gain: '<Root>/Gain1' */
  tmp = (uint32_T)Furuta_Hardware_Reversal_P.Gain1_Gain;
  tmp_0 = (uint32_T)Furuta_Hardware_Reversal_B.Accumulate_d;
  sMultiWordMul(&tmp, 1, &tmp_0, 1, &Furuta_Hardware_Reversal_B.Gain1.chunks[0U],
                2);

  /* Update for UnitDelay: '<S2>/Previous count' */
  Furuta_Hardware_Reversal_DW.Previouscount_DSTATE =
    Furuta_Hardware_Reversal_B.Accumulate;

  /* Update for UnitDelay: '<S3>/Previous count' */
  Furuta_Hardware_Reversal_DW.Previouscount_DSTATE_m =
    Furuta_Hardware_Reversal_B.Accumulate_d;

  /* Update absolute time for base rate */
  /* The "clockTick0" counts the number of times the code of this task has
   * been executed. The absolute time is the multiplication of "clockTick0"
   * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
   * overflow during the application lifespan selected.
   */
  Furuta_Hardware_Reversal_M->Timing.taskTime0 =
    ((time_T)(++Furuta_Hardware_Reversal_M->Timing.clockTick0)) *
    Furuta_Hardware_Reversal_M->Timing.stepSize0;
}

/* Model initialize function */
void Furuta_Hardware_Reversal_initialize(void)
{
  /* Registration code */

  /* initialize non-finites */
  rt_InitInfAndNaN(sizeof(real_T));
  rtmSetTFinal(Furuta_Hardware_Reversal_M, 20.0);
  Furuta_Hardware_Reversal_M->Timing.stepSize0 = 0.005;

  /* External mode info */
  Furuta_Hardware_Reversal_M->Sizes.checksums[0] = (3826755956U);
  Furuta_Hardware_Reversal_M->Sizes.checksums[1] = (981580339U);
  Furuta_Hardware_Reversal_M->Sizes.checksums[2] = (2263175645U);
  Furuta_Hardware_Reversal_M->Sizes.checksums[3] = (2352745600U);

  {
    static const sysRanDType rtAlwaysEnabled = SUBSYS_RAN_BC_ENABLE;
    static RTWExtModeInfo rt_ExtModeInfo;
    static const sysRanDType *systemRan[7];
    Furuta_Hardware_Reversal_M->extModeInfo = (&rt_ExtModeInfo);
    rteiSetSubSystemActiveVectorAddresses(&rt_ExtModeInfo, systemRan);
    systemRan[0] = &rtAlwaysEnabled;
    systemRan[1] = &rtAlwaysEnabled;
    systemRan[2] = &rtAlwaysEnabled;
    systemRan[3] = &rtAlwaysEnabled;
    systemRan[4] = &rtAlwaysEnabled;
    systemRan[5] = &rtAlwaysEnabled;
    systemRan[6] = &rtAlwaysEnabled;
    rteiSetModelMappingInfoPtr(Furuta_Hardware_Reversal_M->extModeInfo,
      &Furuta_Hardware_Reversal_M->SpecialInfo.mappingInfo);
    rteiSetChecksumsPtr(Furuta_Hardware_Reversal_M->extModeInfo,
                        Furuta_Hardware_Reversal_M->Sizes.checksums);
    rteiSetTPtr(Furuta_Hardware_Reversal_M->extModeInfo, rtmGetTPtr
                (Furuta_Hardware_Reversal_M));
  }

  /* InitializeConditions for UnitDelay: '<S2>/Previous count' */
  Furuta_Hardware_Reversal_DW.Previouscount_DSTATE =
    Furuta_Hardware_Reversal_P.Previouscount_InitialCondition;

  /* InitializeConditions for UnitDelay: '<S3>/Previous count' */
  Furuta_Hardware_Reversal_DW.Previouscount_DSTATE_m =
    Furuta_Hardware_Reversal_P.Previouscount_InitialConditio_m;

  /* SystemInitialize for MATLAB Function: '<Root>/Revolution Limiter' */
  Furuta_Hardware_Reversal_DW.direction = 1.0;

  /* Start for MATLABSystem: '<S2>/Quadrature encoder' */
  Furuta_Hardware_Reversal_DW.obj_h.Index = 0U;
  Furuta_Hardware_Reversal_DW.obj_h.matlabCodegenIsDeleted = false;
  Furuta_Hardware_Reversal_DW.obj_h.isSetupComplete = false;
  Furuta_Hardware_Reversal_DW.obj_h.isInitialized = 1;
  MW_EncoderSetup(32U, 33U, &Furuta_Hardware_Reversal_DW.obj_h.Index);
  Furuta_Hardware_Reversal_DW.obj_h.isSetupComplete = true;
  Furuta_Hardware_Reversal_DW.obj_h.TunablePropsChanged = false;

  /* InitializeConditions for MATLABSystem: '<S2>/Quadrature encoder' */
  MW_EncoderReset(Furuta_Hardware_Reversal_DW.obj_h.Index);

  /* Start for MATLABSystem: '<S1>/AIN1 GPIO12' */
  Furuta_Hardware_Reversal_DW.obj_l.matlabCodegenIsDeleted = false;
  Furuta_Hardware_Reversal_DW.obj_l.isInitialized = 1;
  digitalIOSetup(12, 1);
  Furuta_Hardware_Reversal_DW.obj_l.isSetupComplete = true;

  /* Start for MATLABSystem: '<S1>/AIN2 GPIO14' */
  Furuta_Hardware_Reversal_DW.obj.matlabCodegenIsDeleted = false;
  Furuta_Hardware_Reversal_DW.obj.isInitialized = 1;
  digitalIOSetup(14, 1);
  Furuta_Hardware_Reversal_DW.obj.isSetupComplete = true;

  /* Start for MATLABSystem: '<S1>/PWM GPIO19' */
  Furuta_Hardware_Reversal_DW.obj_n.matlabCodegenIsDeleted = false;
  Furuta_Hardware_Reversal_DW.obj_n.isInitialized = 1;
  Furuta_Hardware_Reversal_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_Open(19U,
    1000.0, 255.0);
  Furuta_Hardware_Reversal_DW.obj_n.isSetupComplete = true;

  /* Start for MATLABSystem: '<S3>/Quadrature encoder' */
  Furuta_Hardware_Reversal_DW.obj_m.Index = 0U;
  Furuta_Hardware_Reversal_DW.obj_m.matlabCodegenIsDeleted = false;
  Furuta_Hardware_Reversal_DW.obj_m.isSetupComplete = false;
  Furuta_Hardware_Reversal_DW.obj_m.isInitialized = 1;
  MW_EncoderSetup(27U, 26U, &Furuta_Hardware_Reversal_DW.obj_m.Index);
  Furuta_Hardware_Reversal_DW.obj_m.isSetupComplete = true;
  Furuta_Hardware_Reversal_DW.obj_m.TunablePropsChanged = false;

  /* InitializeConditions for MATLABSystem: '<S3>/Quadrature encoder' */
  MW_EncoderReset(Furuta_Hardware_Reversal_DW.obj_m.Index);
}

/* Model terminate function */
void Furuta_Hardware_Reversal_terminate(void)
{
  /* Terminate for MATLABSystem: '<S2>/Quadrature encoder' */
  if (!Furuta_Hardware_Reversal_DW.obj_h.matlabCodegenIsDeleted) {
    Furuta_Hardware_Reversal_DW.obj_h.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_Reversal_DW.obj_h.isInitialized == 1) &&
        Furuta_Hardware_Reversal_DW.obj_h.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S2>/Quadrature encoder' */

  /* Terminate for MATLABSystem: '<S1>/AIN1 GPIO12' */
  if (!Furuta_Hardware_Reversal_DW.obj_l.matlabCodegenIsDeleted) {
    Furuta_Hardware_Reversal_DW.obj_l.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S1>/AIN1 GPIO12' */

  /* Terminate for MATLABSystem: '<S1>/AIN2 GPIO14' */
  if (!Furuta_Hardware_Reversal_DW.obj.matlabCodegenIsDeleted) {
    Furuta_Hardware_Reversal_DW.obj.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S1>/AIN2 GPIO14' */

  /* Terminate for MATLABSystem: '<S1>/PWM GPIO19' */
  if (!Furuta_Hardware_Reversal_DW.obj_n.matlabCodegenIsDeleted) {
    Furuta_Hardware_Reversal_DW.obj_n.matlabCodegenIsDeleted = true;
    Furuta_Hardw_SystemCore_release(&Furuta_Hardware_Reversal_DW.obj_n);
  }

  /* End of Terminate for MATLABSystem: '<S1>/PWM GPIO19' */
  /* Terminate for MATLABSystem: '<S3>/Quadrature encoder' */
  if (!Furuta_Hardware_Reversal_DW.obj_m.matlabCodegenIsDeleted) {
    Furuta_Hardware_Reversal_DW.obj_m.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_Reversal_DW.obj_m.isInitialized == 1) &&
        Furuta_Hardware_Reversal_DW.obj_m.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S3>/Quadrature encoder' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
