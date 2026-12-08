#ifndef ROUND_FOC_CURRENT_H
#define ROUND_FOC_CURRENT_H

#include "motor.h"

#define CURRENT_ZERO_SAMPLES 1024u
#define CURRENT_WAVE_SAMPLES  256u

typedef struct { uint16_t u, w; } CurrentRaw;

typedef struct {
    MotorTelemetry motor;
    CurrentRaw raw;
    uint32_t cycles;             /* CM4 DWT timestamp at ADC group completion IRQ. */
} CurrentFrame;

bool current_set_zero(uint32_t sum_u, uint32_t sum_w);
int current_u_ma(CurrentRaw raw);
int current_w_ma(CurrentRaw raw);
CurrentRaw current_latest(void);
void current_publish_motor(MotorTelemetry motor);
void current_record(CurrentRaw raw, uint32_t cycles, unsigned vector, unsigned duty);
bool current_wave_start(void);
void current_wave_cancel(void);
bool current_wave_ready(void);
CurrentFrame current_wave_frame(unsigned index);  /* Only while ready, index < CURRENT_WAVE_SAMPLES. */

#endif
