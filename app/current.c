#include "current.h"

static CurrentRaw current_zero;   /* IAR Watch: measured zero in 12-bit ADC codes. */
static volatile uint32_t latest_pair;

/* Foreground publishes complete encoder/control snapshots. The ADC IRQ supplies
   the vector and duty of the PWM period in which the pair was actually sampled. */
static volatile MotorTelemetry motor_context[2];
static volatile unsigned context_index;
static volatile CurrentFrame wave[CURRENT_WAVE_SAMPLES];
static volatile enum { WAVE_IDLE, WAVE_FILLING, WAVE_READY } wave_state;
static volatile unsigned wave_used;

bool current_set_zero(uint32_t sum_u, uint32_t sum_w)
{
    unsigned u = (sum_u + CURRENT_ZERO_SAMPLES / 2u) / CURRENT_ZERO_SAMPLES;
    unsigned w = (sum_w + CURRENT_ZERO_SAMPLES / 2u) / CURRENT_ZERO_SAMPLES;
    current_zero = (CurrentRaw){(uint16_t)u, (uint16_t)w};
    /* Half-supply reference, allow +/-5% of ADC full scale for this board check. */
    return u >= 1843u && u <= 2253u && w >= 1843u && w <= 2253u;
}

static int milliamps(uint16_t code, uint16_t zero)
{
    /* 3315 mV VAREF, 5 milliohm shunt, INA240A1 gain 20: 100 mV/A. */
    int32_t scaled = ((int32_t)code - zero) * 33150;
    return (int)((scaled + (scaled < 0 ? -2048 : 2048)) / 4096);
}

int current_u_ma(CurrentRaw raw) { return milliamps(raw.u, current_zero.u); }
int current_w_ma(CurrentRaw raw) { return milliamps(raw.w, current_zero.w); }

CurrentRaw current_latest(void)
{
    uint32_t pair = latest_pair;
    return (CurrentRaw){(uint16_t)pair, (uint16_t)(pair >> 16)};
}

void current_publish_motor(MotorTelemetry motor)
{
    unsigned next = context_index ^ 1u;
    motor_context[next] = motor;
    context_index = next;
}

void current_record(CurrentRaw raw, uint32_t cycles, unsigned vector, unsigned duty)
{
    latest_pair = (uint32_t)raw.u | ((uint32_t)raw.w << 16);
    if (wave_state != WAVE_FILLING) return;
    MotorTelemetry motor = motor_context[context_index];
    motor.vector = (uint8_t)vector;
    motor.duty_permille = duty;
    wave[wave_used++] = (CurrentFrame){motor, raw, cycles};
    if (wave_used == CURRENT_WAVE_SAMPLES) wave_state = WAVE_READY;
}

bool current_wave_start(void)
{
    if (wave_state != WAVE_IDLE) return false;
    wave_used = 0;
    wave_state = WAVE_FILLING;
    return true;
}

void current_wave_cancel(void) { wave_state = WAVE_IDLE; }
bool current_wave_ready(void) { return wave_state == WAVE_READY; }
CurrentFrame current_wave_frame(unsigned index) { return wave[index]; }
