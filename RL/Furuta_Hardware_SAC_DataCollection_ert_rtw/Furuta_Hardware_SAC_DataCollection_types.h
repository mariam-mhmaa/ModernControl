/*
 * Academic License - for use in teaching, academic research, and meeting
 * course requirements at degree granting institutions only.  Not for
 * government, commercial, or other organizational use.
 *
 * File: Furuta_Hardware_SAC_DataCollection_types.h
 *
 * Code generated for Simulink model 'Furuta_Hardware_SAC_DataCollection'.
 *
 * Model version                  : 1.64
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Nov 29 16:23:40 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef Furuta_Hardware_SAC_DataCollection_types_h_
#define Furuta_Hardware_SAC_DataCollection_types_h_
#include "rtwtypes.h"
#include "MW_SVD.h"
#ifndef struct_tag_um27AmhtbslH2i5VSgy0RG
#define struct_tag_um27AmhtbslH2i5VSgy0RG

struct tag_um27AmhtbslH2i5VSgy0RG
{
  int32_T __dummy;
};

#endif                                 /* struct_tag_um27AmhtbslH2i5VSgy0RG */

#ifndef typedef_b_arduinodriver_ArduinoDigita_T
#define typedef_b_arduinodriver_ArduinoDigita_T

typedef struct tag_um27AmhtbslH2i5VSgy0RG b_arduinodriver_ArduinoDigita_T;

#endif                             /* typedef_b_arduinodriver_ArduinoDigita_T */

#ifndef struct_tag_lLXm9RMdC1wJGOFiPwVXeD
#define struct_tag_lLXm9RMdC1wJGOFiPwVXeD

struct tag_lLXm9RMdC1wJGOFiPwVXeD
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  b_arduinodriver_ArduinoDigita_T DigitalIODriverObj;
};

#endif                                 /* struct_tag_lLXm9RMdC1wJGOFiPwVXeD */

#ifndef typedef_codertarget_arduinobase_block_T
#define typedef_codertarget_arduinobase_block_T

typedef struct tag_lLXm9RMdC1wJGOFiPwVXeD codertarget_arduinobase_block_T;

#endif                             /* typedef_codertarget_arduinobase_block_T */

#ifndef struct_tag_7VFuPw0vSNrn5pRgG8Mc4C
#define struct_tag_7VFuPw0vSNrn5pRgG8Mc4C

struct tag_7VFuPw0vSNrn5pRgG8Mc4C
{
  MW_Handle_Type MW_PWM_HANDLE;
};

#endif                                 /* struct_tag_7VFuPw0vSNrn5pRgG8Mc4C */

#ifndef typedef_e_matlabshared_ioclient_perip_T
#define typedef_e_matlabshared_ioclient_perip_T

typedef struct tag_7VFuPw0vSNrn5pRgG8Mc4C e_matlabshared_ioclient_perip_T;

#endif                             /* typedef_e_matlabshared_ioclient_perip_T */

#ifndef struct_tag_RWocY1aAVmuibq0rYX5t0G
#define struct_tag_RWocY1aAVmuibq0rYX5t0G

struct tag_RWocY1aAVmuibq0rYX5t0G
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  e_matlabshared_ioclient_perip_T PWMDriverObj;
};

#endif                                 /* struct_tag_RWocY1aAVmuibq0rYX5t0G */

#ifndef typedef_codertarget_arduinobase_inter_T
#define typedef_codertarget_arduinobase_inter_T

typedef struct tag_RWocY1aAVmuibq0rYX5t0G codertarget_arduinobase_inter_T;

#endif                             /* typedef_codertarget_arduinobase_inter_T */

#ifndef struct_tag_FHZ7JioS7qem7UEAKh2LfE
#define struct_tag_FHZ7JioS7qem7UEAKh2LfE

struct tag_FHZ7JioS7qem7UEAKh2LfE
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  boolean_T TunablePropsChanged;
  uint8_T Index;
};

#endif                                 /* struct_tag_FHZ7JioS7qem7UEAKh2LfE */

#ifndef typedef_codertarget_arduinobase_int_o_T
#define typedef_codertarget_arduinobase_int_o_T

typedef struct tag_FHZ7JioS7qem7UEAKh2LfE codertarget_arduinobase_int_o_T;

#endif                             /* typedef_codertarget_arduinobase_int_o_T */

/* Custom Type definition for MATLAB Function: '<S7>/PolicyWrapper' */
#ifndef struct_tag_xviDWIkgrKK5ptWTEU1YkF
#define struct_tag_xviDWIkgrKK5ptWTEU1YkF

struct tag_xviDWIkgrKK5ptWTEU1YkF
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
};

#endif                                 /* struct_tag_xviDWIkgrKK5ptWTEU1YkF */

#ifndef typedef_rl_codegen_model_DLNetworkMod_T
#define typedef_rl_codegen_model_DLNetworkMod_T

typedef struct tag_xviDWIkgrKK5ptWTEU1YkF rl_codegen_model_DLNetworkMod_T;

#endif                             /* typedef_rl_codegen_model_DLNetworkMod_T */

#ifndef struct_tag_qf7cEtWHKxC9k0EUuPw6sF
#define struct_tag_qf7cEtWHKxC9k0EUuPw6sF

struct tag_qf7cEtWHKxC9k0EUuPw6sF
{
  real_T Scale_;
  real_T Bias_;
  boolean_T UpperBoundedIdx_;
  boolean_T LowerBoundedIdx_;
};

#endif                                 /* struct_tag_qf7cEtWHKxC9k0EUuPw6sF */

#ifndef typedef_c_rl_codegen_policy_internal__T
#define typedef_c_rl_codegen_policy_internal__T

typedef struct tag_qf7cEtWHKxC9k0EUuPw6sF c_rl_codegen_policy_internal__T;

#endif                             /* typedef_c_rl_codegen_policy_internal__T */

#ifndef struct_tag_wAj9fEIXGwkb8NXKS0U6gF
#define struct_tag_wAj9fEIXGwkb8NXKS0U6gF

struct tag_wAj9fEIXGwkb8NXKS0U6gF
{
  boolean_T matlabCodegenIsDeleted;
  int32_T isInitialized;
  boolean_T isSetupComplete;
  rl_codegen_model_DLNetworkMod_T *Model_;
  boolean_T UseMaxLikelihoodAction_;
  c_rl_codegen_policy_internal__T ActionBounder_;
};

#endif                                 /* struct_tag_wAj9fEIXGwkb8NXKS0U6gF */

#ifndef typedef_c_rl_codegen_policy_rlContinu_T
#define typedef_c_rl_codegen_policy_rlContinu_T

typedef struct tag_wAj9fEIXGwkb8NXKS0U6gF c_rl_codegen_policy_rlContinu_T;

#endif                             /* typedef_c_rl_codegen_policy_rlContinu_T */

/* Parameters (default storage) */
typedef struct P_Furuta_Hardware_SAC_DataCol_T_ P_Furuta_Hardware_SAC_DataCol_T;

/* Forward declaration for rtModel */
typedef struct tag_RTM_Furuta_Hardware_SAC_D_T RT_MODEL_Furuta_Hardware_SAC__T;

#endif                         /* Furuta_Hardware_SAC_DataCollection_types_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
