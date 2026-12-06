/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_SAC_BC.c
 *
 * Code generated for Simulink model 'Furuta_Hardware_SAC_BC'.
 *
 * Model version                  : 1.70
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Nov 30 20:18:37 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "Furuta_Hardware_SAC_BC.h"
#include "Furuta_Hardware_SAC_BC_types.h"
#include "rtwtypes.h"
#include "Furuta_Hardware_SAC_BC_private.h"
#include <math.h>
#include "rt_nonfinite.h"
#include <string.h>
#include <float.h>

/* Block signals (default storage) */
B_Furuta_Hardware_SAC_BC_T Furuta_Hardware_SAC_BC_B;

/* Block states (default storage) */
DW_Furuta_Hardware_SAC_BC_T Furuta_Hardware_SAC_BC_DW;

/* Real-time model */
static RT_MODEL_Furuta_Hardware_SAC__T Furuta_Hardware_SAC_BC_M_;
RT_MODEL_Furuta_Hardware_SAC__T *const Furuta_Hardware_SAC_BC_M =
  &Furuta_Hardware_SAC_BC_M_;

/* Forward declaration for local functions */
static void macroKernel2254261886554769944(int32_T M, int32_T K, int32_T N,
  const real32_T *A, int32_T LDA, const real32_T *B, int32_T LDB, real32_T *C,
  int32_T LDC);
static void matrixMultiply22542618865547699(int32_T M, int32_T K, int32_T N,
  int32_T blockSizeM, int32_T blockSizeK, int32_T blockSizeN, const real32_T *A,
  const real32_T *B, real32_T *C);
static void Furuta_Hardware_SAC_BC_predict(const real32_T inputsT_0_f1[5],
  real32_T *outputs_0, real32_T *outputs_1);
static void Furuta_Ha_genrand_uint32_vector(uint32_T mt[625], uint32_T u[2]);
static real_T Furuta_Hardware_SAC_BC_genrandu(uint32_T mt[625]);
static real32_T Furuta_Hardware_SAC_BC_randn(void);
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

int32_T div_s32_floor(int32_T numerator, int32_T denominator)
{
  int32_T quotient;
  uint32_T absDenominator;
  uint32_T absNumerator;
  uint32_T tempAbsQuotient;
  boolean_T quotientNeedsNegation;
  if (denominator == 0) {
    quotient = numerator >= 0 ? MAX_int32_T : MIN_int32_T;

    /* Divide by zero handler */
  } else {
    absNumerator = numerator < 0 ? ~(uint32_T)/*MW:OvOk*/ numerator + 1U :
      (uint32_T)numerator;
    absDenominator = denominator < 0 ? ~(uint32_T)/*MW:OvOk*/ denominator + 1U :
      (uint32_T)denominator;
    quotientNeedsNegation = ((numerator < 0) != (denominator < 0));
    tempAbsQuotient = absNumerator / absDenominator;
    if (quotientNeedsNegation) {
      absNumerator %= absDenominator;
      if (absNumerator > 0U) {
        tempAbsQuotient++;
      }
    }

    quotient = quotientNeedsNegation ? -/*MW:OvOk*/ ((int32_T)tempAbsQuotient) :
      (int32_T)tempAbsQuotient;
  }

  return quotient;
}

int32_T div_nde_s32_floor(int32_T numerator, int32_T denominator)
{
  return (((numerator < 0) != (denominator < 0)) && (numerator % denominator !=
           0) ? -1 : 0) + numerator / denominator;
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

void microKernel1486340404044671885(int32_T K, const real32_T *A, int32_T LDA,
  const real32_T *B, real32_T *C)
{
  int32_T idxA;
  int32_T idxB;
  int32_T k;
  real32_T c;
  idxA = 0;
  idxB = 0;
  c = C[0];
  for (k = 0; k < K; k++) {
    c += A[idxA] * B[idxB];
    idxA += LDA;
    idxB++;
  }

  C[0] = c;
}

void microKernel7347842497252249152(int32_T K, const real32_T *A, int32_T LDA,
  const real32_T *B, real32_T *C)
{
  int32_T idxA;
  int32_T idxB;
  int32_T k;
  real32_T bTemp;
  real32_T c;
  real32_T c_0;
  real32_T c_1;
  real32_T c_2;
  real32_T c_3;
  real32_T c_4;
  real32_T c_5;
  idxA = 1;
  idxB = 0;
  c = C[0];
  c_0 = C[1];
  c_1 = C[2];
  c_2 = C[3];
  c_3 = C[4];
  c_4 = C[5];
  c_5 = C[6];
  for (k = 0; k < K; k++) {
    bTemp = B[idxB];
    c += A[idxA - 1] * bTemp;
    c_0 += A[idxA] * bTemp;
    c_1 += A[idxA + 1] * bTemp;
    c_2 += A[idxA + 2] * bTemp;
    c_3 += A[idxA + 3] * bTemp;
    c_4 += A[idxA + 4] * bTemp;
    c_5 += A[idxA + 5] * bTemp;
    idxA += LDA;
    idxB++;
  }

  C[0] = c;
  C[1] = c_0;
  C[2] = c_1;
  C[3] = c_2;
  C[4] = c_3;
  C[5] = c_4;
  C[6] = c_5;
}

static void macroKernel2254261886554769944(int32_T M, int32_T K, int32_T N,
  const real32_T *A, int32_T LDA, const real32_T *B, int32_T LDB, real32_T *C,
  int32_T LDC)
{
  int32_T idxB;
  int32_T idxC;
  Furuta_Hardware_SAC_BC_B.j = 0;
  idxB = 0;
  while (Furuta_Hardware_SAC_BC_B.j < N) {
    idxC = LDC * Furuta_Hardware_SAC_BC_B.j;
    Furuta_Hardware_SAC_BC_B.i_b = 0;
    Furuta_Hardware_SAC_BC_B.idxA = 0;
    while (Furuta_Hardware_SAC_BC_B.i_b <= M - 7) {
      microKernel7347842497252249152(K, &A[Furuta_Hardware_SAC_BC_B.idxA], LDA,
        &B[idxB], &C[idxC]);
      Furuta_Hardware_SAC_BC_B.idxA += 7;
      idxC += 7;
      Furuta_Hardware_SAC_BC_B.i_b += 7;
    }

    while (Furuta_Hardware_SAC_BC_B.i_b <= M - 1) {
      microKernel1486340404044671885(K, &A[Furuta_Hardware_SAC_BC_B.idxA], LDA,
        &B[idxB], &C[idxC]);
      Furuta_Hardware_SAC_BC_B.idxA++;
      idxC++;
      Furuta_Hardware_SAC_BC_B.i_b++;
    }

    idxB += LDB;
    Furuta_Hardware_SAC_BC_B.j++;
  }
}

static void matrixMultiply22542618865547699(int32_T M, int32_T K, int32_T N,
  int32_T blockSizeM, int32_T blockSizeK, int32_T blockSizeN, const real32_T *A,
  const real32_T *B, real32_T *C)
{
  memset(C, 0, (uint32_T)(M * N * (int32_T)sizeof(real32_T)));
  if (blockSizeM >= M) {
    blockSizeM = M;
  } else {
    blockSizeM = div_nde_s32_floor(blockSizeM, 7) * 7;
    if (blockSizeM <= 0) {
      blockSizeM = 1;
    }
  }

  if (blockSizeN >= N) {
    blockSizeN = N;
  } else if (blockSizeN <= 0) {
    blockSizeN = 1;
  }

  Furuta_Hardware_SAC_BC_B.i0_ub = div_s32_floor(M - 1, blockSizeM);
  Furuta_Hardware_SAC_BC_B.k0_ub = div_s32_floor(K - 1, blockSizeK);
  Furuta_Hardware_SAC_BC_B.j1 = 0;
  while (Furuta_Hardware_SAC_BC_B.j1 < N) {
    if (Furuta_Hardware_SAC_BC_B.j1 > N - blockSizeN) {
      Furuta_Hardware_SAC_BC_B.N2 = N - Furuta_Hardware_SAC_BC_B.j1;
    } else {
      Furuta_Hardware_SAC_BC_B.N2 = blockSizeN;
    }

    for (Furuta_Hardware_SAC_BC_B.k0 = 1; Furuta_Hardware_SAC_BC_B.k0 <=
         Furuta_Hardware_SAC_BC_B.k0_ub + 1; Furuta_Hardware_SAC_BC_B.k0++) {
      Furuta_Hardware_SAC_BC_B.k = (Furuta_Hardware_SAC_BC_B.k0 - 1) *
        blockSizeK;
      if (Furuta_Hardware_SAC_BC_B.k > K - blockSizeK) {
        Furuta_Hardware_SAC_BC_B.K2 = K - Furuta_Hardware_SAC_BC_B.k;
      } else {
        Furuta_Hardware_SAC_BC_B.K2 = blockSizeK;
      }

      for (Furuta_Hardware_SAC_BC_B.i0 = 1; Furuta_Hardware_SAC_BC_B.i0 <=
           Furuta_Hardware_SAC_BC_B.i0_ub + 1; Furuta_Hardware_SAC_BC_B.i0++) {
        Furuta_Hardware_SAC_BC_B.i_k = (Furuta_Hardware_SAC_BC_B.i0 - 1) *
          blockSizeM;
        if (Furuta_Hardware_SAC_BC_B.i_k > M - blockSizeM) {
          Furuta_Hardware_SAC_BC_B.i_c = M - Furuta_Hardware_SAC_BC_B.i_k;
        } else {
          Furuta_Hardware_SAC_BC_B.i_c = blockSizeM;
        }

        macroKernel2254261886554769944(Furuta_Hardware_SAC_BC_B.i_c,
          Furuta_Hardware_SAC_BC_B.K2, Furuta_Hardware_SAC_BC_B.N2,
          &A[Furuta_Hardware_SAC_BC_B.i_k + M * Furuta_Hardware_SAC_BC_B.k], M,
          &B[Furuta_Hardware_SAC_BC_B.k + K * Furuta_Hardware_SAC_BC_B.j1], K,
          &C[Furuta_Hardware_SAC_BC_B.i_k + M * Furuta_Hardware_SAC_BC_B.j1], M);
      }
    }

    Furuta_Hardware_SAC_BC_B.j1 += blockSizeN;
  }
}

/* Function for MATLAB Function: '<S7>/PolicyWrapper' */
static void Furuta_Hardware_SAC_BC_predict(const real32_T inputsT_0_f1[5],
  real32_T *outputs_0, real32_T *outputs_1)
{
  static const real32_T tmp[160] = { 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, -1.0F, -0.0F,
    -0.0F, -0.0F, -0.0F, 0.0343644917F, 0.0133766858F, 0.00224885903F,
    0.034607321F, -0.00169828418F, -0.0407298431F, -0.121160798F, 0.0216509048F,
    0.123208366F, -0.109613128F, -0.032662496F, 0.0294621196F, -0.1231196F,
    0.0999686047F, -0.140661508F, 0.0138779059F, -0.0686093271F, 0.0790761784F,
    0.0792101771F, -0.169473231F, 0.076655753F, -0.100769386F, 0.0F, 1.0F, 0.0F,
    0.0F, 0.0F, -0.0F, -1.0F, -0.0F, -0.0F, -0.0F, -0.123699106F, 0.010769112F,
    -0.181415617F, -0.0594855174F, -0.167603269F, -0.0598464906F, 0.0655956194F,
    0.142196849F, 0.0836263224F, 0.0575578474F, -0.100731164F, 0.0233385526F,
    0.0511597432F, 0.0362066329F, -0.178071171F, -0.0633717179F, 0.0046828445F,
    -0.00852983F, -0.134264901F, -0.0265311226F, 0.0287715923F, 0.0394879617F,
    0.0F, 0.0F, 1.0F, 0.0F, 0.0F, -0.0F, -0.0F, -1.0F, -0.0F, -0.0F,
    -0.133989379F, -0.0969168916F, -0.0671690479F, 0.18706122F, 0.0341567174F,
    -0.0670938715F, -0.0157309733F, 0.0427936167F, -0.0256832521F, 0.0307020396F,
    -0.157439217F, 0.0392636433F, 0.172045469F, -0.18334122F, 0.0800698325F,
    0.171588734F, 0.0321810581F, 0.0226398483F, 0.151056F, -0.157221541F,
    -0.0886475518F, 0.000163015924F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, -0.0F, -0.0F,
    -0.0F, -1.0F, -0.0F, 0.214933142F, 0.000722823432F, -0.0745869875F,
    0.0914033726F, -0.0550416708F, 0.15018554F, 0.0508770309F, -0.0631464F,
    0.0283522569F, -0.0135420319F, 0.204355627F, 0.0251794644F, 0.0990287364F,
    -0.0297976788F, -0.0174093861F, 0.0159627236F, -0.0399753451F,
    -0.0445508808F, 0.0111050187F, -0.0932699144F, 0.0457385F, 0.0861297697F,
    0.0F, 0.0F, 0.0F, 0.0F, 1.0F, -0.0F, -0.0F, -0.0F, -0.0F, -1.0F,
    -0.0129025923F, -0.147127405F, -0.0382364094F, 0.0664343759F,
    -0.00977606792F, 0.135348126F, 0.00996748637F, 0.037681438F, 0.146490023F,
    -0.0939771459F, -0.0606860034F, 0.150192484F, -0.0143925231F,
    -0.00707971351F, -0.132830814F, -0.0467904732F, -0.0898824707F,
    -0.0755415037F, 0.0431388021F, -0.0160044935F, -0.091936022F, -0.117750637F
  };

  static const real32_T b[32] = { 0.0203344915F, -0.0F, -0.0F, -0.0F, -0.0F,
    -0.0203344915F, 0.0F, 0.0F, 0.0F, 0.0F, -0.0314534716F, -0.0092894081F,
    -0.0900795F, -0.0740139037F, 0.0192490369F, -0.0382494107F, 0.0607031137F,
    -0.0307323113F, -0.0692367256F, -0.0399393737F, -0.0556948259F,
    0.00642046565F, 0.040806029F, -0.0537389182F, -0.0342717394F, -0.0758002F,
    0.0570196323F, -0.0772159174F, -0.01841278F, -0.00418741163F,
    -0.00981423538F, 0.00957158953F };

  static const real32_T c[32] = { 0.0180070363F, 0.289417267F, 0.545003235F,
    0.556473494F, 0.0F, -0.0180070363F, -0.289417267F, -0.545003235F,
    -0.556473494F, -0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F
  };

  matrixMultiply22542618865547699(32, 5, 1, 64, 64, 64, &(&tmp[0])[0],
    &inputsT_0_f1[0], &Furuta_Hardware_SAC_BC_B.outT_f3_0_f1[0]);
  for (Furuta_Hardware_SAC_BC_B.dim1 = 0; Furuta_Hardware_SAC_BC_B.dim1 < 32;
       Furuta_Hardware_SAC_BC_B.dim1++) {
    Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m =
      Furuta_Hardware_SAC_BC_B.outT_f3_0_f1[Furuta_Hardware_SAC_BC_B.dim1] +
      b[Furuta_Hardware_SAC_BC_B.dim1];
    if ((Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m <= 0.0F) || rtIsNaNF
        (Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m)) {
      Furuta_Hardware_SAC_BC_B.outT_f3_0_f1[Furuta_Hardware_SAC_BC_B.dim1] =
        0.0F;
    } else {
      Furuta_Hardware_SAC_BC_B.outT_f3_0_f1[Furuta_Hardware_SAC_BC_B.dim1] =
        Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m;
    }
  }

  Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m = 0.0F;
  for (Furuta_Hardware_SAC_BC_B.dim1 = 0; Furuta_Hardware_SAC_BC_B.dim1 < 5;
       Furuta_Hardware_SAC_BC_B.dim1++) {
    Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m += 0.0F *
      inputsT_0_f1[Furuta_Hardware_SAC_BC_B.dim1];
  }

  *outputs_1 = (real32_T)log((real32_T)exp(-(real32_T)fabs
    (Furuta_Hardware_SAC_BC_B.outT_f3_0_f1_m - 3.4915204F)) + 1.0F);
  *outputs_0 = 0.0F;
  for (Furuta_Hardware_SAC_BC_B.dim1 = 0; Furuta_Hardware_SAC_BC_B.dim1 < 32;
       Furuta_Hardware_SAC_BC_B.dim1++) {
    *outputs_0 += c[Furuta_Hardware_SAC_BC_B.dim1] *
      Furuta_Hardware_SAC_BC_B.outT_f3_0_f1[Furuta_Hardware_SAC_BC_B.dim1];
  }
}

/* Function for MATLAB Function: '<S7>/PolicyWrapper' */
static void Furuta_Ha_genrand_uint32_vector(uint32_T mt[625], uint32_T u[2])
{
  int32_T j;
  int32_T kk;
  uint32_T mti;
  uint32_T y;
  for (j = 0; j < 2; j++) {
    mti = mt[624] + 1U;
    if (mt[624] + 1U >= 625U) {
      for (kk = 0; kk < 227; kk++) {
        mti = (mt[kk + 1] & 2147483647U) | (mt[kk] & 2147483648U);
        if ((mti & 1U) == 0U) {
          mti >>= 1U;
        } else {
          mti = mti >> 1U ^ 2567483615U;
        }

        mt[kk] = mt[kk + 397] ^ mti;
      }

      for (kk = 0; kk < 396; kk++) {
        mti = (mt[kk + 227] & 2147483648U) | (mt[kk + 228] & 2147483647U);
        if ((mti & 1U) == 0U) {
          mti >>= 1U;
        } else {
          mti = mti >> 1U ^ 2567483615U;
        }

        mt[kk + 227] = mt[kk] ^ mti;
      }

      mti = (mt[623] & 2147483648U) | (mt[0] & 2147483647U);
      if ((mti & 1U) == 0U) {
        mti >>= 1U;
      } else {
        mti = mti >> 1U ^ 2567483615U;
      }

      mt[623] = mt[396] ^ mti;
      mti = 1U;
    }

    y = mt[(int32_T)mti - 1];
    mt[624] = mti;
    y ^= y >> 11U;
    y ^= y << 7U & 2636928640U;
    y ^= y << 15U & 4022730752U;
    u[j] = y >> 18U ^ y;
  }
}

/* Function for MATLAB Function: '<S7>/PolicyWrapper' */
static real_T Furuta_Hardware_SAC_BC_genrandu(uint32_T mt[625])
{
  real_T r;
  int32_T exitg1;
  int32_T k;
  uint32_T b_u[2];
  uint32_T u_idx_0;
  uint32_T u_idx_1;
  boolean_T b_isvalid;
  boolean_T exitg2;

  /* ========================= COPYRIGHT NOTICE ============================ */
  /*  This is a uniform (0,1) pseudorandom number generator based on: */
  /*  */
  /*  A C-program for MT19937, with initialization improved 2002/1/26. */
  /*  Coded by Takuji Nishimura and Makoto Matsumoto. */
  /*  */
  /*  Copyright (C) 1997 - 2002, Makoto Matsumoto and Takuji Nishimura, */
  /*  All rights reserved. */
  /*  */
  /*  Redistribution and use in source and binary forms, with or without */
  /*  modification, are permitted provided that the following conditions */
  /*  are met: */
  /*  */
  /*    1. Redistributions of source code must retain the above copyright */
  /*       notice, this list of conditions and the following disclaimer. */
  /*  */
  /*    2. Redistributions in binary form must reproduce the above copyright */
  /*       notice, this list of conditions and the following disclaimer */
  /*       in the documentation and/or other materials provided with the */
  /*       distribution. */
  /*  */
  /*    3. The names of its contributors may not be used to endorse or */
  /*       promote products derived from this software without specific */
  /*       prior written permission. */
  /*  */
  /*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS */
  /*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT */
  /*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR */
  /*  A PARTICULAR PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT */
  /*  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, */
  /*  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT */
  /*  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, */
  /*  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY */
  /*  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT */
  /*  (INCLUDING  NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE */
  /*  OF THIS  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. */
  /*  */
  /* =============================   END   ================================= */
  do {
    exitg1 = 0;
    Furuta_Ha_genrand_uint32_vector(mt, b_u);
    u_idx_0 = b_u[0] >> 5U;
    u_idx_1 = b_u[1] >> 6U;
    if ((u_idx_0 == 0U) && (u_idx_1 == 0U)) {
      b_isvalid = ((mt[624] >= 1U) && (mt[624] < 625U));
      if (b_isvalid) {
        b_isvalid = false;
        k = 1;
        exitg2 = false;
        while ((!exitg2) && (k < 625)) {
          if (mt[k - 1] == 0U) {
            k++;
          } else {
            b_isvalid = true;
            exitg2 = true;
          }
        }
      }

      if (!b_isvalid) {
        mt[0] = 5489U;
        mt[624] = 624U;
      }
    } else {
      exitg1 = 1;
    }
  } while (exitg1 == 0);

  r = ((real_T)u_idx_0 * 6.7108864E+7 + (real_T)u_idx_1) *
    1.1102230246251565E-16;
  return r;
}

/* Function for MATLAB Function: '<S7>/PolicyWrapper' */
static real32_T Furuta_Hardware_SAC_BC_randn(void)
{
  real_T c_u;
  uint32_T u32[2];
  uint32_T i;
  static const real_T b[257] = { 0.0, 0.215241895984875, 0.286174591792068,
    0.335737519214422, 0.375121332878378, 0.408389134611989, 0.43751840220787,
    0.46363433679088, 0.487443966139235, 0.50942332960209, 0.529909720661557,
    0.549151702327164, 0.567338257053817, 0.584616766106378, 0.601104617755991,
    0.61689699000775, 0.63207223638606, 0.646695714894993, 0.660822574244419,
    0.674499822837293, 0.687767892795788, 0.700661841106814, 0.713212285190975,
    0.725446140909999, 0.737387211434295, 0.749056662017815, 0.760473406430107,
    0.771654424224568, 0.782615023307232, 0.793369058840623, 0.80392911698997,
    0.814306670135215, 0.824512208752291, 0.834555354086381, 0.844444954909153,
    0.854189171008163, 0.863795545553308, 0.87327106808886, 0.882622229585165,
    0.891855070732941, 0.900975224461221, 0.909987953496718, 0.91889818364959,
    0.927710533401999, 0.936429340286575, 0.945058684468165, 0.953602409881086,
    0.96206414322304, 0.970447311064224, 0.978755155294224, 0.986990747099062,
    0.99515699963509, 1.00325667954467, 1.01129241744, 1.01926671746548,
    1.02718196603564, 1.03504043983344, 1.04284431314415, 1.05059566459093,
    1.05829648333067, 1.06594867476212, 1.07355406579244, 1.0811144097034,
    1.08863139065398, 1.09610662785202, 1.10354167942464, 1.11093804601357,
    1.11829717411934, 1.12562045921553, 1.13290924865253, 1.14016484436815,
    1.14738850542085, 1.15458145035993, 1.16174485944561, 1.16887987673083,
    1.17598761201545, 1.18306914268269, 1.19012551542669, 1.19715774787944,
    1.20416683014438, 1.2111537262437, 1.21811937548548, 1.22506469375653,
    1.23199057474614, 1.23889789110569, 1.24578749554863, 1.2526602218949,
    1.25951688606371, 1.26635828701823, 1.27318520766536, 1.27999841571382,
    1.28679866449324, 1.29358669373695, 1.30036323033084, 1.30712898903073,
    1.31388467315022, 1.32063097522106, 1.32736857762793, 1.33409815321936,
    1.3408203658964, 1.34753587118059, 1.35424531676263, 1.36094934303328,
    1.36764858359748, 1.37434366577317, 1.38103521107586, 1.38772383568998,
    1.39441015092814, 1.40109476367925, 1.4077782768464, 1.41446128977547,
    1.42114439867531, 1.42782819703026, 1.43451327600589, 1.44120022484872,
    1.44788963128058, 1.45458208188841, 1.46127816251028, 1.46797845861808,
    1.47468355569786, 1.48139403962819, 1.48811049705745, 1.49483351578049,
    1.50156368511546, 1.50830159628131, 1.51504784277671, 1.521803020761,
    1.52856772943771, 1.53534257144151, 1.542128153229, 1.54892508547417,
    1.55573398346918, 1.56255546753104, 1.56939016341512, 1.57623870273591,
    1.58310172339603, 1.58997987002419, 1.59687379442279, 1.60378415602609,
    1.61071162236983, 1.61765686957301, 1.62462058283303, 1.63160345693487,
    1.63860619677555, 1.64562951790478, 1.65267414708306, 1.65974082285818,
    1.66683029616166, 1.67394333092612, 1.68108070472517, 1.68824320943719,
    1.69543165193456, 1.70264685479992, 1.7098896570713, 1.71716091501782,
    1.72446150294804, 1.73179231405296, 1.73915426128591, 1.74654827828172,
    1.75397532031767, 1.76143636531891, 1.76893241491127, 1.77646449552452,
    1.78403365954944, 1.79164098655216, 1.79928758454972, 1.80697459135082,
    1.81470317596628, 1.82247454009388, 1.83028991968276, 1.83815058658281,
    1.84605785028518, 1.8540130597602, 1.86201760539967, 1.87007292107127,
    1.878180486293, 1.88634182853678, 1.8945585256707, 1.90283220855043,
    1.91116456377125, 1.91955733659319, 1.92801233405266, 1.93653142827569,
    1.94511656000868, 1.95376974238465, 1.96249306494436, 1.97128869793366,
    1.98015889690048, 1.98910600761744, 1.99813247135842, 2.00724083056053,
    2.0164337349062, 2.02571394786385, 2.03508435372962, 2.04454796521753,
    2.05410793165065, 2.06376754781173, 2.07353026351874, 2.0833996939983,
    2.09337963113879, 2.10347405571488, 2.11368715068665, 2.12402331568952,
    2.13448718284602, 2.14508363404789, 2.15581781987674, 2.16669518035431,
    2.17772146774029, 2.18890277162636, 2.20024554661128, 2.21175664288416,
    2.22344334009251, 2.23531338492992, 2.24737503294739, 2.25963709517379,
    2.27210899022838, 2.28480080272449, 2.29772334890286, 2.31088825060137,
    2.32430801887113, 2.33799614879653, 2.35196722737914, 2.36623705671729,
    2.38082279517208, 2.39574311978193, 2.41101841390112, 2.42667098493715,
    2.44272531820036, 2.4592083743347, 2.47614993967052, 2.49358304127105,
    2.51154444162669, 2.53007523215985, 2.54922155032478, 2.56903545268184,
    2.58957598670829, 2.61091051848882, 2.63311639363158, 2.65628303757674,
    2.68051464328574, 2.70593365612306, 2.73268535904401, 2.76094400527999,
    2.79092117400193, 2.82287739682644, 2.85713873087322, 2.89412105361341,
    2.93436686720889, 2.97860327988184, 3.02783779176959, 3.08352613200214,
    3.147889289518, 3.2245750520478, 3.32024473383983, 3.44927829856143,
    3.65415288536101, 3.91075795952492 };

  static const real_T c[257] = { 1.0, 0.977101701267673, 0.959879091800108,
    0.9451989534423, 0.932060075959231, 0.919991505039348, 0.908726440052131,
    0.898095921898344, 0.887984660755834, 0.878309655808918, 0.869008688036857,
    0.860033621196332, 0.851346258458678, 0.842915653112205, 0.834716292986884,
    0.826726833946222, 0.818929191603703, 0.811307874312656, 0.803849483170964,
    0.796542330422959, 0.789376143566025, 0.782341832654803, 0.775431304981187,
    0.768637315798486, 0.761953346836795, 0.755373506507096, 0.748892447219157,
    0.742505296340151, 0.736207598126863, 0.729995264561476, 0.72386453346863,
    0.717811932630722, 0.711834248878248, 0.705928501332754, 0.700091918136512,
    0.694321916126117, 0.688616083004672, 0.682972161644995, 0.677388036218774,
    0.671861719897082, 0.66639134390875, 0.660975147776663, 0.655611470579697,
    0.650298743110817, 0.645035480820822, 0.639820277453057, 0.634651799287624,
    0.629528779924837, 0.624450015547027, 0.619414360605834, 0.614420723888914,
    0.609468064925773, 0.604555390697468, 0.599681752619125, 0.594846243767987,
    0.590047996332826, 0.585286179263371, 0.580559996100791, 0.575868682972354,
    0.571211506735253, 0.566587763256165, 0.561996775814525, 0.557437893618766,
    0.552910490425833, 0.548413963255266, 0.543947731190026, 0.539511234256952,
    0.535103932380458, 0.530725304403662, 0.526374847171684, 0.522052074672322,
    0.517756517229756, 0.513487720747327, 0.509245245995748, 0.505028667943468,
    0.500837575126149, 0.49667156905249, 0.492530263643869, 0.488413284705458,
    0.484320269426683, 0.480250865909047, 0.476204732719506, 0.47218153846773,
    0.468180961405694, 0.464202689048174, 0.460246417812843, 0.456311852678716,
    0.452398706861849, 0.448506701507203, 0.444635565395739, 0.440785034665804,
    0.436954852547985, 0.433144769112652, 0.429354541029442, 0.425583931338022,
    0.421832709229496, 0.418100649837848, 0.414387534040891, 0.410693148270188,
    0.407017284329473, 0.403359739221114, 0.399720314980197, 0.396098818515832,
    0.392495061459315, 0.388908860018789, 0.385340034840077, 0.381788410873393,
    0.378253817245619, 0.374736087137891, 0.371235057668239, 0.367750569779032,
    0.364282468129004, 0.360830600989648, 0.357394820145781, 0.353974980800077,
    0.350570941481406, 0.347182563956794, 0.343809713146851, 0.340452257044522,
    0.337110066637006, 0.333783015830718, 0.330470981379163, 0.327173842813601,
    0.323891482376391, 0.320623784956905, 0.317370638029914, 0.314131931596337,
    0.310907558126286, 0.307697412504292, 0.30450139197665, 0.301319396100803,
    0.298151326696685, 0.294997087799962, 0.291856585617095, 0.288729728482183,
    0.285616426815502, 0.282516593083708, 0.279430141761638, 0.276356989295668,
    0.273297054068577, 0.270250256365875, 0.267216518343561, 0.264195763997261,
    0.261187919132721, 0.258192911337619, 0.255210669954662, 0.252241126055942,
    0.249284212418529, 0.246339863501264, 0.24340801542275, 0.240488605940501,
    0.237581574431238, 0.23468686187233, 0.231804410824339, 0.228934165414681,
    0.226076071322381, 0.223230075763918, 0.220396127480152, 0.217574176724331,
    0.214764175251174, 0.211966076307031, 0.209179834621125, 0.206405406397881,
    0.203642749310335, 0.200891822494657, 0.198152586545776, 0.195425003514135,
    0.192709036903589, 0.190004651670465, 0.187311814223801, 0.1846304924268,
    0.181960655599523, 0.179302274522848, 0.176655321443735, 0.174019770081839,
    0.171395595637506, 0.168782774801212, 0.166181285764482, 0.163591108232366,
    0.161012223437511, 0.158444614155925, 0.15588826472448, 0.153343161060263,
    0.150809290681846, 0.148286642732575, 0.145775208005994, 0.143274978973514,
    0.140785949814445, 0.138308116448551, 0.135841476571254, 0.133386029691669,
    0.130941777173644, 0.12850872228, 0.126086870220186, 0.123676228201597,
    0.12127680548479, 0.11888861344291, 0.116511665625611, 0.114145977827839,
    0.111791568163838, 0.109448457146812, 0.107116667774684, 0.104796225622487,
    0.102487158941935, 0.10018949876881, 0.0979032790388625, 0.095628536713009,
    0.093365311912691, 0.0911136480663738, 0.0888735920682759,
    0.0866451944505581, 0.0844285095703535, 0.082223595813203,
    0.0800305158146631, 0.0778493367020961, 0.0756801303589272,
    0.0735229737139814, 0.0713779490588905, 0.0692451443970068,
    0.0671246538277886, 0.065016577971243, 0.0629210244377582, 0.06083810834954,
    0.0587679529209339, 0.0567106901062031, 0.0546664613248891,
    0.0526354182767924, 0.0506177238609479, 0.0486135532158687,
    0.0466230949019305, 0.0446465522512946, 0.0426841449164746,
    0.0407361106559411, 0.0388027074045262, 0.0368842156885674,
    0.0349809414617162, 0.0330932194585786, 0.0312214171919203,
    0.0293659397581334, 0.0275272356696031, 0.0257058040085489,
    0.0239022033057959, 0.0221170627073089, 0.0203510962300445,
    0.0186051212757247, 0.0168800831525432, 0.0151770883079353,
    0.0134974506017399, 0.0118427578579079, 0.0102149714397015,
    0.00861658276939875, 0.00705087547137324, 0.00552240329925101,
    0.00403797259336304, 0.00260907274610216, 0.0012602859304986,
    0.000477467764609386 };

  int32_T exitg1;
  do {
    exitg1 = 0;
    Furuta_Ha_genrand_uint32_vector(Furuta_Hardware_SAC_BC_DW.state, u32);
    i = (u32[1] >> 24U) + 1U;
    Furuta_Hardware_SAC_BC_B.b_r = (((real_T)(u32[0] >> 3U) * 1.6777216E+7 +
      (real_T)(u32[1] & 16777215U)) * 2.2204460492503131E-16 - 1.0) * b[(int32_T)
      i];
    if (fabs(Furuta_Hardware_SAC_BC_B.b_r) <= b[(int32_T)i - 1]) {
      exitg1 = 1;
    } else if (i < 256U) {
      Furuta_Hardware_SAC_BC_B.x = Furuta_Hardware_SAC_BC_genrandu
        (Furuta_Hardware_SAC_BC_DW.state);
      c_u = c[(int32_T)i];
      if ((c[(int32_T)i - 1] - c_u) * Furuta_Hardware_SAC_BC_B.x + c_u < exp
          (-0.5 * Furuta_Hardware_SAC_BC_B.b_r * Furuta_Hardware_SAC_BC_B.b_r))
      {
        exitg1 = 1;
      }
    } else {
      do {
        Furuta_Hardware_SAC_BC_B.x = Furuta_Hardware_SAC_BC_genrandu
          (Furuta_Hardware_SAC_BC_DW.state);
        Furuta_Hardware_SAC_BC_B.x = log(Furuta_Hardware_SAC_BC_B.x) *
          0.273661237329758;
        c_u = Furuta_Hardware_SAC_BC_genrandu(Furuta_Hardware_SAC_BC_DW.state);
      } while (!(-2.0 * log(c_u) > Furuta_Hardware_SAC_BC_B.x *
                 Furuta_Hardware_SAC_BC_B.x));

      if (Furuta_Hardware_SAC_BC_B.b_r < 0.0) {
        Furuta_Hardware_SAC_BC_B.b_r = Furuta_Hardware_SAC_BC_B.x -
          3.65415288536101;
      } else {
        Furuta_Hardware_SAC_BC_B.b_r = 3.65415288536101 -
          Furuta_Hardware_SAC_BC_B.x;
      }

      exitg1 = 1;
    }
  } while (exitg1 == 0);

  return (real32_T)Furuta_Hardware_SAC_BC_B.b_r;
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
void Furuta_Hardware_SAC_BC_step(void)
{
  int16_T rtb_SignedPWM;
  boolean_T tmp;

  /* MATLABSystem: '<S5>/Quadrature encoder' */
  if (Furuta_Hardware_SAC_BC_DW.obj_h.TunablePropsChanged) {
    Furuta_Hardware_SAC_BC_DW.obj_h.TunablePropsChanged = false;
  }

  MW_EncoderRead(Furuta_Hardware_SAC_BC_DW.obj_h.Index,
                 &Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c);
  MW_EncoderReset(Furuta_Hardware_SAC_BC_DW.obj_h.Index);

  /* Sum: '<S5>/Accumulate' incorporates:
   *  Gain: '<S5>/CCW sign'
   *  MATLABSystem: '<S5>/Quadrature encoder'
   *  UnitDelay: '<S5>/Previous count'
   */
  Furuta_Hardware_SAC_BC_DW.Previouscount_DSTATE += mul_s32_loSR
    (Furuta_Hardware_SAC_BC_P.CCWsign_Gain,
     Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c, 30U);

  /* Gain: '<Root>/Gain' incorporates:
   *  UnitDelay: '<S5>/Previous count'
   */
  Furuta_Hardware_SAC_BC_B.u = (uint32_T)Furuta_Hardware_SAC_BC_P.Gain_Gain;
  Furuta_Hardware_SAC_BC_B.u1 = (uint32_T)
    Furuta_Hardware_SAC_BC_DW.Previouscount_DSTATE;
  sMultiWordMul(&Furuta_Hardware_SAC_BC_B.u, 1, &Furuta_Hardware_SAC_BC_B.u1, 1,
                &Furuta_Hardware_SAC_BC_B.Gain.chunks[0U], 2);

  /* SampleTimeMath: '<S2>/TSamp' incorporates:
   *  DataTypeConversion: '<Root>/Data Type Conversion'
   *
   * About '<S2>/TSamp':
   *  y = u * K where K = 1 / ( w * Ts )
   *   */
  Furuta_Hardware_SAC_BC_B.TSamp = sMultiWord2Double
    (&Furuta_Hardware_SAC_BC_B.Gain.chunks[0U], 2, 0) * 3.637978807091713E-12 *
    Furuta_Hardware_SAC_BC_P.TSamp_WtEt;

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
  Furuta_Hardware_SAC_BC_B.DiscreteTransferFcn1_tmp =
    ((Furuta_Hardware_SAC_BC_B.TSamp - Furuta_Hardware_SAC_BC_DW.UD_DSTATE) -
     Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn1_DenCoef[1] *
     Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn1_states) /
    Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn1_DenCoef[0];

  /* MATLABSystem: '<S6>/Quadrature encoder' */
  if (Furuta_Hardware_SAC_BC_DW.obj_m.TunablePropsChanged) {
    Furuta_Hardware_SAC_BC_DW.obj_m.TunablePropsChanged = false;
  }

  MW_EncoderRead(Furuta_Hardware_SAC_BC_DW.obj_m.Index,
                 &Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c);
  MW_EncoderReset(Furuta_Hardware_SAC_BC_DW.obj_m.Index);

  /* Sum: '<S6>/Accumulate' incorporates:
   *  Gain: '<S6>/CCW sign'
   *  MATLABSystem: '<S6>/Quadrature encoder'
   *  UnitDelay: '<S6>/Previous count'
   */
  Furuta_Hardware_SAC_BC_DW.Previouscount_DSTATE_m += mul_s32_loSR
    (Furuta_Hardware_SAC_BC_P.CCWsign_Gain_o,
     Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c, 30U);

  /* DataTypeConversion: '<Root>/Data Type Conversion4' incorporates:
   *  DataTypeConversion: '<Root>/Data Type Conversion3'
   *  Gain: '<Root>/Gain1'
   *  UnitDelay: '<S6>/Previous count'
   */
  Furuta_Hardware_SAC_BC_B.TSamp_f = Furuta_Hardware_SAC_BC_P.Gain1_Gain *
    (real32_T)Furuta_Hardware_SAC_BC_DW.Previouscount_DSTATE_m;

  /* Bias: '<Root>/Bias' incorporates:
   *  Constant: '<Root>/Constant2'
   *  DataTypeConversion: '<Root>/Data Type Conversion4'
   *  Math: '<Root>/Mod'
   */
  Furuta_Hardware_SAC_BC_B.Switch = rt_modd_snf(Furuta_Hardware_SAC_BC_B.TSamp_f,
    Furuta_Hardware_SAC_BC_P.Constant2_Value) +
    Furuta_Hardware_SAC_BC_P.Bias_Bias;

  /* SampleTimeMath: '<S3>/TSamp'
   *
   * About '<S3>/TSamp':
   *  y = u * K where K = 1 / ( w * Ts )
   *   */
  Furuta_Hardware_SAC_BC_B.TSamp_f *= Furuta_Hardware_SAC_BC_P.TSamp_WtEt_n;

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
  Furuta_Hardware_SAC_BC_B.DiscreteTransferFcn2_tmp =
    ((Furuta_Hardware_SAC_BC_B.TSamp_f - Furuta_Hardware_SAC_BC_DW.UD_DSTATE_f)
     - Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn2_DenCoef[1] *
     Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn2_states) /
    Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn2_DenCoef[0];

  /* Bias: '<Root>/Bias1' incorporates:
   *  DataTypeConversion: '<Root>/Data Type Conversion'
   *  DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1'
   *  DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2'
   *  Gain: '<Root>/Gain5'
   *  Gain: '<Root>/Gain6'
   *  Gain: '<Root>/Gain7'
   *  Gain: '<Root>/Gain8'
   *  UnitDelay: '<Root>/Unit Delay'
   */
  Furuta_Hardware_SAC_BC_B.Bias1[0] = sMultiWord2Double
    (&Furuta_Hardware_SAC_BC_B.Gain.chunks[0U], 2, 0) * 3.637978807091713E-12 *
    Furuta_Hardware_SAC_BC_P.Gain5_Gain + Furuta_Hardware_SAC_BC_P.SACArmBias[0];
  Furuta_Hardware_SAC_BC_B.Bias1[1] =
    (Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn1_NumCoef[0] *
     Furuta_Hardware_SAC_BC_B.DiscreteTransferFcn1_tmp +
     Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn1_NumCoef[1] *
     Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn1_states) *
    Furuta_Hardware_SAC_BC_P.Gain6_Gain + Furuta_Hardware_SAC_BC_P.SACArmBias[1];
  Furuta_Hardware_SAC_BC_B.Bias1[2] = Furuta_Hardware_SAC_BC_P.Gain7_Gain *
    Furuta_Hardware_SAC_BC_B.Switch + Furuta_Hardware_SAC_BC_P.SACArmBias[2];
  Furuta_Hardware_SAC_BC_B.Bias1[3] =
    (Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn2_NumCoef[0] *
     Furuta_Hardware_SAC_BC_B.DiscreteTransferFcn2_tmp +
     Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn2_NumCoef[1] *
     Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn2_states) *
    Furuta_Hardware_SAC_BC_P.Gain8_Gain + Furuta_Hardware_SAC_BC_P.SACArmBias[3];
  Furuta_Hardware_SAC_BC_B.Bias1[4] = Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE
    + Furuta_Hardware_SAC_BC_P.SACArmBias[4];

  /* MATLAB Function: '<S7>/PolicyWrapper' */
  if (!Furuta_Hardware_SAC_BC_DW.policy_not_empty) {
    Furuta_Hardware_SAC_BC_DW.gobj_1.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.gobj_1.isInitialized = 1;
    Furuta_Hardware_SAC_BC_DW.gobj_1.isSetupComplete = true;
    Furuta_Hardware_SAC_BC_DW.policy.UseMaxLikelihoodAction_ = true;
    Furuta_Hardware_SAC_BC_DW.policy.Model_ = &Furuta_Hardware_SAC_BC_DW.gobj_1;
    Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.Scale_ = 1.0;
    Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.Bias_ = 0.0;
    Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.UpperBoundedIdx_ = true;
    Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.LowerBoundedIdx_ = true;
    Furuta_Hardware_SAC_BC_DW.policy.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.policy.isInitialized = 1;
    Furuta_Hardware_SAC_BC_DW.policy.isSetupComplete = true;
    Furuta_Hardware_SAC_BC_DW.policy_not_empty = true;
  }

  for (Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c = 0;
       Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c < 5;
       Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c++) {
    /* Bias: '<Root>/Bias1' */
    Furuta_Hardware_SAC_BC_B.Sign =
      Furuta_Hardware_SAC_BC_B.Bias1[Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c];
    if (Furuta_Hardware_SAC_BC_B.Sign <= (rtInf)) {
      Furuta_Hardware_SAC_BC_B.observations[Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c]
        = (real32_T)Furuta_Hardware_SAC_BC_B.Sign;
    } else {
      Furuta_Hardware_SAC_BC_B.observations[Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c]
        = (rtInfF);
    }
  }

  Furuta_Hardware_SAC_BC_predict(Furuta_Hardware_SAC_BC_B.observations,
    &Furuta_Hardware_SAC_BC_B.action, &Furuta_Hardware_SAC_BC_B.g_Data);
  if (!Furuta_Hardware_SAC_BC_DW.policy.UseMaxLikelihoodAction_) {
    Furuta_Hardware_SAC_BC_B.r = Furuta_Hardware_SAC_BC_randn();
    Furuta_Hardware_SAC_BC_B.action += Furuta_Hardware_SAC_BC_B.g_Data *
      Furuta_Hardware_SAC_BC_B.r;
  }

  Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c = 0;
  tmp = ((Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.UpperBoundedIdx_ &&
          (Furuta_Hardware_SAC_BC_B.action > 0.0F)) ||
         (Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.LowerBoundedIdx_ &&
          (Furuta_Hardware_SAC_BC_B.action < 0.0F)) ||
         (Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.UpperBoundedIdx_ &&
          Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.LowerBoundedIdx_));
  if (tmp) {
    for (Furuta_Hardware_SAC_BC_B.i = 0; Furuta_Hardware_SAC_BC_B.i < 1;
         Furuta_Hardware_SAC_BC_B.i++) {
      Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c++;
    }
  }

  if (Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c - 1 >= 0) {
    Furuta_Hardware_SAC_BC_B.d_data = Furuta_Hardware_SAC_BC_B.action;
  }

  for (Furuta_Hardware_SAC_BC_B.i = 0; Furuta_Hardware_SAC_BC_B.i <
       Furuta_Hardware_SAC_BC_B.rtb_Quadratureencoder_l_c;
       Furuta_Hardware_SAC_BC_B.i++) {
    Furuta_Hardware_SAC_BC_B.d_data_tmp = 0;
    Furuta_Hardware_SAC_BC_B.d_data = tanh(Furuta_Hardware_SAC_BC_B.d_data);
  }

  Furuta_Hardware_SAC_BC_B.e_idx_0 = Furuta_Hardware_SAC_BC_B.action;
  if (tmp) {
    Furuta_Hardware_SAC_BC_B.e_idx_0 = Furuta_Hardware_SAC_BC_B.d_data;
  }

  /* Gain: '<Root>/Gain3' incorporates:
   *  Abs: '<Root>/Abs'
   */
  Furuta_Hardware_SAC_BC_B.Switch = Furuta_Hardware_SAC_BC_P.Gain3_Gain * fabs
    (Furuta_Hardware_SAC_BC_B.Switch);

  /* Relay: '<Root>/Relay' */
  Furuta_Hardware_SAC_BC_DW.Relay_Mode = ((Furuta_Hardware_SAC_BC_B.Switch >=
    Furuta_Hardware_SAC_BC_P.Relay_OnVal) || ((!(Furuta_Hardware_SAC_BC_B.Switch
    <= Furuta_Hardware_SAC_BC_P.Relay_OffVal)) &&
    Furuta_Hardware_SAC_BC_DW.Relay_Mode));
  if (Furuta_Hardware_SAC_BC_DW.Relay_Mode) {
    Furuta_Hardware_SAC_BC_B.Sign = Furuta_Hardware_SAC_BC_P.Relay_YOn;
  } else {
    Furuta_Hardware_SAC_BC_B.Sign = Furuta_Hardware_SAC_BC_P.Relay_YOff;
  }

  /* Switch: '<Root>/Switch' incorporates:
   *  Constant: '<Root>/Constant'
   *  Gain: '<Root>/Gain4'
   *  MATLAB Function: '<S7>/PolicyWrapper'
   *  Relay: '<Root>/Relay'
   */
  if (Furuta_Hardware_SAC_BC_B.Sign != 0.0) {
    Furuta_Hardware_SAC_BC_B.Switch = (Furuta_Hardware_SAC_BC_B.e_idx_0 *
      Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.Scale_ +
      Furuta_Hardware_SAC_BC_DW.policy.ActionBounder_.Bias_) *
      Furuta_Hardware_SAC_BC_P.Gain4_Gain;
  } else {
    Furuta_Hardware_SAC_BC_B.Switch = Furuta_Hardware_SAC_BC_P.Constant_Value;
  }

  /* End of Switch: '<Root>/Switch' */

  /* Saturate: '<Root>/Saturation' */
  if (Furuta_Hardware_SAC_BC_B.Switch >
      Furuta_Hardware_SAC_BC_P.Saturation_UpperSat) {
    Furuta_Hardware_SAC_BC_B.Switch =
      Furuta_Hardware_SAC_BC_P.Saturation_UpperSat;
  } else if (Furuta_Hardware_SAC_BC_B.Switch <
             Furuta_Hardware_SAC_BC_P.Saturation_LowerSat) {
    Furuta_Hardware_SAC_BC_B.Switch =
      Furuta_Hardware_SAC_BC_P.Saturation_LowerSat;
  }

  /* DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn3' incorporates:
   *  Saturate: '<Root>/Saturation'
   */
  Furuta_Hardware_SAC_BC_B.Switch = (Furuta_Hardware_SAC_BC_B.Switch -
    Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn3_DenCoef[1] *
    Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn3_states) /
    Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn3_DenCoef[0];

  /* DataTypeConversion: '<S4>/Signed PWM' incorporates:
   *  DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn3'
   *  Gain: '<Root>/Gain2'
   *  UnitDelay: '<Root>/Unit Delay'
   */
  Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE =
    Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn3_NumCoef[0] *
    Furuta_Hardware_SAC_BC_B.Switch +
    Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn3_NumCoef[1] *
    Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn3_states;
  Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE *=
    Furuta_Hardware_SAC_BC_P.Gain2_Gain;

  /* Signum: '<S1>/Sign' incorporates:
   *  UnitDelay: '<Root>/Unit Delay'
   */
  if (rtIsNaN(Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE)) {
    Furuta_Hardware_SAC_BC_B.Sign = (rtNaN);
  } else if (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE < 0.0) {
    Furuta_Hardware_SAC_BC_B.Sign = -1.0;
  } else {
    Furuta_Hardware_SAC_BC_B.Sign = (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE >
      0.0);
  }

  /* End of Signum: '<S1>/Sign' */

  /* DataTypeConversion: '<S4>/Signed PWM' incorporates:
   *  Abs: '<S1>/Abs1'
   *  Bias: '<S1>/Bias1'
   *  Gain: '<S1>/Gain4'
   *  Product: '<S1>/Product'
   *  UnitDelay: '<Root>/Unit Delay'
   */
  Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE = fabs
    (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE);
  Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE =
    (Furuta_Hardware_SAC_BC_P.Gain4_Gain_g *
     Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE +
     Furuta_Hardware_SAC_BC_P.Bias1_Bias) * Furuta_Hardware_SAC_BC_B.Sign;

  /* Saturate: '<S4>/Saturation' incorporates:
   *  UnitDelay: '<Root>/Unit Delay'
   */
  if (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE >
      Furuta_Hardware_SAC_BC_P.Saturation_UpperSat_e) {
    /* DataTypeConversion: '<S4>/Signed PWM' */
    Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE =
      Furuta_Hardware_SAC_BC_P.Saturation_UpperSat_e;
  } else if (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE <
             Furuta_Hardware_SAC_BC_P.Saturation_LowerSat_j) {
    /* DataTypeConversion: '<S4>/Signed PWM' */
    Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE =
      Furuta_Hardware_SAC_BC_P.Saturation_LowerSat_j;
  }

  /* End of Saturate: '<S4>/Saturation' */

  /* DataTypeConversion: '<S4>/Signed PWM' incorporates:
   *  DataTypeConversion: '<Root>/Data Type Conversion2'
   *  Gain: '<Root>/Gain9'
   *  UnitDelay: '<Root>/Unit Delay'
   */
  Furuta_Hardware_SAC_BC_B.Sign = fabs
    (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE);
  if (Furuta_Hardware_SAC_BC_B.Sign < 4.503599627370496E+15) {
    if (Furuta_Hardware_SAC_BC_B.Sign >= 0.5) {
      Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE = floor
        (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE + 0.5);
    } else {
      Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE *= 0.0;
    }
  }

  if (rtIsNaN(Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE) || rtIsInf
      (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE)) {
    Furuta_Hardware_SAC_BC_B.Sign = 0.0;
  } else {
    Furuta_Hardware_SAC_BC_B.Sign = fmod
      (Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE, 65536.0);
  }

  rtb_SignedPWM = (int16_T)(Furuta_Hardware_SAC_BC_B.Sign < 0.0 ? (int32_T)
    (int16_T)-(int16_T)(uint16_T)-Furuta_Hardware_SAC_BC_B.Sign : (int32_T)
    (int16_T)(uint16_T)Furuta_Hardware_SAC_BC_B.Sign);
  Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE = rtb_SignedPWM;
  Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE *=
    Furuta_Hardware_SAC_BC_P.Gain9_Gain;

  /* Gain: '<S4>/Motor polarity' */
  rtb_SignedPWM = (int16_T)((Furuta_Hardware_SAC_BC_P.Motorpolarity_Gain *
    rtb_SignedPWM) >> 14);

  /* MATLABSystem: '<S4>/AIN1 GPIO12' incorporates:
   *  Constant: '<S8>/Constant'
   *  RelationalOperator: '<S8>/Compare'
   */
  writeDigitalPin(12, (uint8_T)(rtb_SignedPWM >
    Furuta_Hardware_SAC_BC_P.Constant_Value_m));

  /* MATLABSystem: '<S4>/AIN2 GPIO14' incorporates:
   *  Constant: '<S9>/Constant'
   *  RelationalOperator: '<S9>/Compare'
   */
  writeDigitalPin(14, (uint8_T)(rtb_SignedPWM <
    Furuta_Hardware_SAC_BC_P.Constant_Value_o));

  /* MATLABSystem: '<S4>/PWM GPIO19' */
  Furuta_Hardware_SAC_BC_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle
    (19U);

  /* Abs: '<S4>/Magnitude' */
  if (rtb_SignedPWM < 0) {
    rtb_SignedPWM = (int16_T)-rtb_SignedPWM;
  }

  /* MATLABSystem: '<S4>/PWM GPIO19' incorporates:
   *  Abs: '<S4>/Magnitude'
   *  DataTypeConversion: '<S4>/Duty'
   */
  MW_PWM_SetDutyCycle(Furuta_Hardware_SAC_BC_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE,
                      -((real_T)(uint8_T)rtb_SignedPWM * 255.0 / 255.0));

  /* Update for UnitDelay: '<S2>/UD'
   *
   * Block description for '<S2>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_SAC_BC_DW.UD_DSTATE = Furuta_Hardware_SAC_BC_B.TSamp;

  /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
  Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn1_states =
    Furuta_Hardware_SAC_BC_B.DiscreteTransferFcn1_tmp;

  /* Update for UnitDelay: '<S3>/UD'
   *
   * Block description for '<S3>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Hardware_SAC_BC_DW.UD_DSTATE_f = Furuta_Hardware_SAC_BC_B.TSamp_f;

  /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
  Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn2_states =
    Furuta_Hardware_SAC_BC_B.DiscreteTransferFcn2_tmp;

  /* Update for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn3' */
  Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn3_states =
    Furuta_Hardware_SAC_BC_B.Switch;
}

/* Model initialize function */
void Furuta_Hardware_SAC_BC_initialize(void)
{
  /* Registration code */

  /* initialize non-finites */
  rt_InitInfAndNaN(sizeof(real_T));

  {
    static const uint32_T tmp[625] = { 5489U, 1301868182U, 2938499221U,
      2950281878U, 1875628136U, 751856242U, 944701696U, 2243192071U, 694061057U,
      219885934U, 2066767472U, 3182869408U, 485472502U, 2336857883U, 1071588843U,
      3418470598U, 951210697U, 3693558366U, 2923482051U, 1793174584U,
      2982310801U, 1586906132U, 1951078751U, 1808158765U, 1733897588U,
      431328322U, 4202539044U, 530658942U, 1714810322U, 3025256284U, 3342585396U,
      1937033938U, 2640572511U, 1654299090U, 3692403553U, 4233871309U,
      3497650794U, 862629010U, 2943236032U, 2426458545U, 1603307207U,
      1133453895U, 3099196360U, 2208657629U, 2747653927U, 931059398U, 761573964U,
      3157853227U, 785880413U, 730313442U, 124945756U, 2937117055U, 3295982469U,
      1724353043U, 3021675344U, 3884886417U, 4010150098U, 4056961966U,
      699635835U, 2681338818U, 1339167484U, 720757518U, 2800161476U, 2376097373U,
      1532957371U, 3902664099U, 1238982754U, 3725394514U, 3449176889U,
      3570962471U, 4287636090U, 4087307012U, 3603343627U, 202242161U,
      2995682783U, 1620962684U, 3704723357U, 371613603U, 2814834333U,
      2111005706U, 624778151U, 2094172212U, 4284947003U, 1211977835U, 991917094U,
      1570449747U, 2962370480U, 1259410321U, 170182696U, 146300961U, 2836829791U,
      619452428U, 2723670296U, 1881399711U, 1161269684U, 1675188680U,
      4132175277U, 780088327U, 3409462821U, 1036518241U, 1834958505U,
      3048448173U, 161811569U, 618488316U, 44795092U, 3918322701U, 1924681712U,
      3239478144U, 383254043U, 4042306580U, 2146983041U, 3992780527U,
      3518029708U, 3545545436U, 3901231469U, 1896136409U, 2028528556U,
      2339662006U, 501326714U, 2060962201U, 2502746480U, 561575027U, 581893337U,
      3393774360U, 1778912547U, 3626131687U, 2175155826U, 319853231U, 986875531U,
      819755096U, 2915734330U, 2688355739U, 3482074849U, 2736559U, 2296975761U,
      1029741190U, 2876812646U, 690154749U, 579200347U, 4027461746U, 1285330465U,
      2701024045U, 4117700889U, 759495121U, 3332270341U, 2313004527U,
      2277067795U, 4131855432U, 2722057515U, 1264804546U, 3848622725U,
      2211267957U, 4100593547U, 959123777U, 2130745407U, 3194437393U, 486673947U,
      1377371204U, 17472727U, 352317554U, 3955548058U, 159652094U, 1232063192U,
      3835177280U, 49423123U, 3083993636U, 733092U, 2120519771U, 2573409834U,
      1112952433U, 3239502554U, 761045320U, 1087580692U, 2540165110U, 641058802U,
      1792435497U, 2261799288U, 1579184083U, 627146892U, 2165744623U,
      2200142389U, 2167590760U, 2381418376U, 1793358889U, 3081659520U,
      1663384067U, 2009658756U, 2689600308U, 739136266U, 2304581039U,
      3529067263U, 591360555U, 525209271U, 3131882996U, 294230224U, 2076220115U,
      3113580446U, 1245621585U, 1386885462U, 3203270426U, 123512128U, 12350217U,
      354956375U, 4282398238U, 3356876605U, 3888857667U, 157639694U, 2616064085U,
      1563068963U, 2762125883U, 4045394511U, 4180452559U, 3294769488U,
      1684529556U, 1002945951U, 3181438866U, 22506664U, 691783457U, 2685221343U,
      171579916U, 3878728600U, 2475806724U, 2030324028U, 3331164912U,
      1708711359U, 1970023127U, 2859691344U, 2588476477U, 2748146879U,
      136111222U, 2967685492U, 909517429U, 2835297809U, 3206906216U, 3186870716U,
      341264097U, 2542035121U, 3353277068U, 548223577U, 3170936588U, 1678403446U,
      297435620U, 2337555430U, 466603495U, 1132321815U, 1208589219U, 696392160U,
      894244439U, 2562678859U, 470224582U, 3306867480U, 201364898U, 2075966438U,
      1767227936U, 2929737987U, 3674877796U, 2654196643U, 3692734598U,
      3528895099U, 2796780123U, 3048728353U, 842329300U, 191554730U, 2922459673U,
      3489020079U, 3979110629U, 1022523848U, 2202932467U, 3583655201U,
      3565113719U, 587085778U, 4176046313U, 3013713762U, 950944241U, 396426791U,
      3784844662U, 3477431613U, 3594592395U, 2782043838U, 3392093507U,
      3106564952U, 2829419931U, 1358665591U, 2206918825U, 3170783123U, 31522386U,
      2988194168U, 1782249537U, 1105080928U, 843500134U, 1225290080U,
      1521001832U, 3605886097U, 2802786495U, 2728923319U, 3996284304U,
      903417639U, 1171249804U, 1020374987U, 2824535874U, 423621996U, 1988534473U,
      2493544470U, 1008604435U, 1756003503U, 1488867287U, 1386808992U,
      732088248U, 1780630732U, 2482101014U, 976561178U, 1543448953U, 2602866064U,
      2021139923U, 1952599828U, 2360242564U, 2117959962U, 2753061860U,
      2388623612U, 4138193781U, 2962920654U, 2284970429U, 766920861U,
      3457264692U, 2879611383U, 815055854U, 2332929068U, 1254853997U,
      3740375268U, 3799380844U, 4091048725U, 2006331129U, 1982546212U,
      686850534U, 1907447564U, 2682801776U, 2780821066U, 998290361U, 1342433871U,
      4195430425U, 607905174U, 3902331779U, 2454067926U, 1708133115U,
      1170874362U, 2008609376U, 3260320415U, 2211196135U, 433538229U,
      2728786374U, 2189520818U, 262554063U, 1182318347U, 3710237267U,
      1221022450U, 715966018U, 2417068910U, 2591870721U, 2870691989U,
      3418190842U, 4238214053U, 1540704231U, 1575580968U, 2095917976U,
      4078310857U, 2313532447U, 2110690783U, 4056346629U, 4061784526U,
      1123218514U, 551538993U, 597148360U, 4120175196U, 3581618160U, 3181170517U,
      422862282U, 3227524138U, 1713114790U, 662317149U, 1230418732U, 928171837U,
      1324564878U, 1928816105U, 1786535431U, 2878099422U, 3290185549U,
      539474248U, 1657512683U, 552370646U, 1671741683U, 3655312128U, 1552739510U,
      2605208763U, 1441755014U, 181878989U, 3124053868U, 1447103986U,
      3183906156U, 1728556020U, 3502241336U, 3055466967U, 1013272474U,
      818402132U, 1715099063U, 2900113506U, 397254517U, 4194863039U, 1009068739U,
      232864647U, 2540223708U, 2608288560U, 2415367765U, 478404847U, 3455100648U,
      3182600021U, 2115988978U, 434269567U, 4117179324U, 3461774077U, 887256537U,
      3545801025U, 286388911U, 3451742129U, 1981164769U, 786667016U, 3310123729U,
      3097811076U, 2224235657U, 2959658883U, 3370969234U, 2514770915U,
      3345656436U, 2677010851U, 2206236470U, 271648054U, 2342188545U,
      4292848611U, 3646533909U, 3754009956U, 3803931226U, 4160647125U,
      1477814055U, 4043852216U, 1876372354U, 3133294443U, 3871104810U,
      3177020907U, 2074304428U, 3479393793U, 759562891U, 164128153U, 1839069216U,
      2114162633U, 3989947309U, 3611054956U, 1333547922U, 835429831U, 494987340U,
      171987910U, 1252001001U, 370809172U, 3508925425U, 2535703112U, 1276855041U,
      1922855120U, 835673414U, 3030664304U, 613287117U, 171219893U, 3423096126U,
      3376881639U, 2287770315U, 1658692645U, 1262815245U, 3957234326U,
      1168096164U, 2968737525U, 2655813712U, 2132313144U, 3976047964U,
      326516571U, 353088456U, 3679188938U, 3205649712U, 2654036126U, 1249024881U,
      880166166U, 691800469U, 2229503665U, 1673458056U, 4032208375U, 1851778863U,
      2563757330U, 376742205U, 1794655231U, 340247333U, 1505873033U, 396524441U,
      879666767U, 3335579166U, 3260764261U, 3335999539U, 506221798U, 4214658741U,
      975887814U, 2080536343U, 3360539560U, 571586418U, 138896374U, 4234352651U,
      2737620262U, 3928362291U, 1516365296U, 38056726U, 3599462320U, 3585007266U,
      3850961033U, 471667319U, 1536883193U, 2310166751U, 1861637689U,
      2530999841U, 4139843801U, 2710569485U, 827578615U, 2012334720U,
      2907369459U, 3029312804U, 2820112398U, 1965028045U, 35518606U, 2478379033U,
      643747771U, 1924139484U, 4123405127U, 3811735531U, 3429660832U,
      3285177704U, 1948416081U, 1311525291U, 1183517742U, 1739192232U,
      3979815115U, 2567840007U, 4116821529U, 213304419U, 4125718577U,
      1473064925U, 2442436592U, 1893310111U, 4195361916U, 3747569474U,
      828465101U, 2991227658U, 750582866U, 1205170309U, 1409813056U, 678418130U,
      1171531016U, 3821236156U, 354504587U, 4202874632U, 3882511497U,
      1893248677U, 1903078632U, 26340130U, 2069166240U, 3657122492U, 3725758099U,
      831344905U, 811453383U, 3447711422U, 2434543565U, 4166886888U, 3358210805U,
      4142984013U, 2988152326U, 3527824853U, 982082992U, 2809155763U, 190157081U,
      3340214818U, 2365432395U, 2548636180U, 2894533366U, 3474657421U,
      2372634704U, 2845748389U, 43024175U, 2774226648U, 1987702864U, 3186502468U,
      453610222U, 4204736567U, 1392892630U, 2471323686U, 2470534280U,
      3541393095U, 4269885866U, 3909911300U, 759132955U, 1482612480U, 667715263U,
      1795580598U, 2337923983U, 3390586366U, 581426223U, 1515718634U, 476374295U,
      705213300U, 363062054U, 2084697697U, 2407503428U, 2292957699U, 2426213835U,
      2199989172U, 1987356470U, 4026755612U, 2147252133U, 270400031U,
      1367820199U, 2369854699U, 2844269403U, 79981964U, 624U };

    /* InitializeConditions for UnitDelay: '<S5>/Previous count' */
    Furuta_Hardware_SAC_BC_DW.Previouscount_DSTATE =
      Furuta_Hardware_SAC_BC_P.Previouscount_InitialCondition;

    /* InitializeConditions for UnitDelay: '<S2>/UD'
     *
     * Block description for '<S2>/UD':
     *
     *  Store in Global RAM
     */
    Furuta_Hardware_SAC_BC_DW.UD_DSTATE =
      Furuta_Hardware_SAC_BC_P.DiscreteDerivative_ICPrevScaled;

    /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn1' */
    Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn1_states =
      Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn1_InitialSta;

    /* InitializeConditions for UnitDelay: '<S6>/Previous count' */
    Furuta_Hardware_SAC_BC_DW.Previouscount_DSTATE_m =
      Furuta_Hardware_SAC_BC_P.Previouscount_InitialConditio_m;

    /* InitializeConditions for UnitDelay: '<S3>/UD'
     *
     * Block description for '<S3>/UD':
     *
     *  Store in Global RAM
     */
    Furuta_Hardware_SAC_BC_DW.UD_DSTATE_f =
      Furuta_Hardware_SAC_BC_P.DiscreteDerivative1_ICPrevScale;

    /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn2' */
    Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn2_states =
      Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn2_InitialSta;

    /* InitializeConditions for DataTypeConversion: '<S4>/Signed PWM' incorporates:
     *  UnitDelay: '<Root>/Unit Delay'
     */
    Furuta_Hardware_SAC_BC_DW.UnitDelay_DSTATE =
      Furuta_Hardware_SAC_BC_P.UnitDelay_InitialCondition;

    /* InitializeConditions for DiscreteTransferFcn: '<Root>/Discrete Transfer Fcn3' */
    Furuta_Hardware_SAC_BC_DW.DiscreteTransferFcn3_states =
      Furuta_Hardware_SAC_BC_P.DiscreteTransferFcn3_InitialSta;

    /* SystemInitialize for MATLAB Function: '<S7>/PolicyWrapper' */
    memcpy(&Furuta_Hardware_SAC_BC_DW.state[0], &tmp[0], 625U * sizeof(uint32_T));
    Furuta_Hardware_SAC_BC_DW.gobj_1.matlabCodegenIsDeleted = true;
    Furuta_Hardware_SAC_BC_DW.policy.matlabCodegenIsDeleted = true;

    /* Start for MATLABSystem: '<S5>/Quadrature encoder' */
    Furuta_Hardware_SAC_BC_DW.obj_h.Index = 0U;
    Furuta_Hardware_SAC_BC_DW.obj_h.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.obj_h.isSetupComplete = false;
    Furuta_Hardware_SAC_BC_DW.obj_h.isInitialized = 1;
    MW_EncoderSetup(32U, 33U, &Furuta_Hardware_SAC_BC_DW.obj_h.Index);
    Furuta_Hardware_SAC_BC_DW.obj_h.isSetupComplete = true;
    Furuta_Hardware_SAC_BC_DW.obj_h.TunablePropsChanged = false;

    /* InitializeConditions for MATLABSystem: '<S5>/Quadrature encoder' */
    MW_EncoderReset(Furuta_Hardware_SAC_BC_DW.obj_h.Index);

    /* Start for MATLABSystem: '<S6>/Quadrature encoder' */
    Furuta_Hardware_SAC_BC_DW.obj_m.Index = 0U;
    Furuta_Hardware_SAC_BC_DW.obj_m.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.obj_m.isSetupComplete = false;
    Furuta_Hardware_SAC_BC_DW.obj_m.isInitialized = 1;
    MW_EncoderSetup(27U, 26U, &Furuta_Hardware_SAC_BC_DW.obj_m.Index);
    Furuta_Hardware_SAC_BC_DW.obj_m.isSetupComplete = true;
    Furuta_Hardware_SAC_BC_DW.obj_m.TunablePropsChanged = false;

    /* InitializeConditions for MATLABSystem: '<S6>/Quadrature encoder' */
    MW_EncoderReset(Furuta_Hardware_SAC_BC_DW.obj_m.Index);

    /* Start for MATLABSystem: '<S4>/AIN1 GPIO12' */
    Furuta_Hardware_SAC_BC_DW.obj_l.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.obj_l.isInitialized = 1;
    digitalIOSetup(12, 1);
    Furuta_Hardware_SAC_BC_DW.obj_l.isSetupComplete = true;

    /* Start for MATLABSystem: '<S4>/AIN2 GPIO14' */
    Furuta_Hardware_SAC_BC_DW.obj.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.obj.isInitialized = 1;
    digitalIOSetup(14, 1);
    Furuta_Hardware_SAC_BC_DW.obj.isSetupComplete = true;

    /* Start for MATLABSystem: '<S4>/PWM GPIO19' */
    Furuta_Hardware_SAC_BC_DW.obj_n.matlabCodegenIsDeleted = false;
    Furuta_Hardware_SAC_BC_DW.obj_n.isInitialized = 1;
    Furuta_Hardware_SAC_BC_DW.obj_n.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_Open(19U,
      1000.0, 255.0);
    Furuta_Hardware_SAC_BC_DW.obj_n.isSetupComplete = true;
  }
}

/* Model terminate function */
void Furuta_Hardware_SAC_BC_terminate(void)
{
  /* Terminate for MATLABSystem: '<S5>/Quadrature encoder' */
  if (!Furuta_Hardware_SAC_BC_DW.obj_h.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.obj_h.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_SAC_BC_DW.obj_h.isInitialized == 1) &&
        Furuta_Hardware_SAC_BC_DW.obj_h.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S5>/Quadrature encoder' */

  /* Terminate for MATLABSystem: '<S6>/Quadrature encoder' */
  if (!Furuta_Hardware_SAC_BC_DW.obj_m.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.obj_m.matlabCodegenIsDeleted = true;
    if ((Furuta_Hardware_SAC_BC_DW.obj_m.isInitialized == 1) &&
        Furuta_Hardware_SAC_BC_DW.obj_m.isSetupComplete) {
      MW_EncoderRelease();
    }
  }

  /* End of Terminate for MATLABSystem: '<S6>/Quadrature encoder' */

  /* Terminate for MATLAB Function: '<S7>/PolicyWrapper' */
  if (!Furuta_Hardware_SAC_BC_DW.policy.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.policy.matlabCodegenIsDeleted = true;
    if (Furuta_Hardware_SAC_BC_DW.policy.isInitialized == 1) {
      Furuta_Hardware_SAC_BC_DW.policy.isInitialized = 2;
    }
  }

  if (!Furuta_Hardware_SAC_BC_DW.gobj_1.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.gobj_1.matlabCodegenIsDeleted = true;
    if (Furuta_Hardware_SAC_BC_DW.gobj_1.isInitialized == 1) {
      Furuta_Hardware_SAC_BC_DW.gobj_1.isInitialized = 2;
    }
  }

  /* End of Terminate for MATLAB Function: '<S7>/PolicyWrapper' */

  /* Terminate for MATLABSystem: '<S4>/AIN1 GPIO12' */
  if (!Furuta_Hardware_SAC_BC_DW.obj_l.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.obj_l.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S4>/AIN1 GPIO12' */

  /* Terminate for MATLABSystem: '<S4>/AIN2 GPIO14' */
  if (!Furuta_Hardware_SAC_BC_DW.obj.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.obj.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<S4>/AIN2 GPIO14' */

  /* Terminate for MATLABSystem: '<S4>/PWM GPIO19' */
  if (!Furuta_Hardware_SAC_BC_DW.obj_n.matlabCodegenIsDeleted) {
    Furuta_Hardware_SAC_BC_DW.obj_n.matlabCodegenIsDeleted = true;
    Furuta_Hardw_SystemCore_release(&Furuta_Hardware_SAC_BC_DW.obj_n);
  }

  /* End of Terminate for MATLABSystem: '<S4>/PWM GPIO19' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
