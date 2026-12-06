#ifndef FURUTA_RAM_LOGGER_H
#define FURUTA_RAM_LOGGER_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint8_t furuta_gate(float th0,float w0,float th1,float w1,float v,uint8_t relay);
uint8_t furuta_record(float th0,float w0,float th1,float w1,float v,float pwm,uint8_t gate);
#ifdef __cplusplus
}
#endif
#endif
