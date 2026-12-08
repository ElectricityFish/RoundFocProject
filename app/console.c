#include "console.h"
#include "motor.h"
#include "board.h"
#include "current.h"
#include <stdio.h>
#include <string.h>

static bool rejected;
static unsigned replay_index;
static uint32_t replay_start;

static bool is_space(char c) { return c == ' ' || c == '\t'; }
static bool is_digit(char c) { return c >= '0' && c <= '9'; }

/* scale is 1 for rpm, 10 for duty and 1000 for the two PI gains. */
static bool read_number(const char **cursor, unsigned scale, unsigned limit, unsigned *result)
{
    const char *p = *cursor;
    if (!is_digit(*p)) return false;
    unsigned value = 0;
    do {
        value = value * 10u + (unsigned)(*p++ - '0');
        if (value > limit / scale) return false;
    } while (is_digit(*p));
    value *= scale;
    if (*p == '.' && scale > 1u) {
        ++p;
        if (!is_digit(*p)) return false;
        while (is_digit(*p)) {
            scale /= 10u;
            if (scale == 0) return false;
            value += (unsigned)(*p++ - '0') * scale;
        }
    }
    if (value > limit) return false;
    *result = value;
    *cursor = p;
    return true;
}

static bool execute(char *line, uint32_t tick)
{
    while (is_space(*line)) ++line;
    size_t length = strlen(line);
    while (length && is_space(line[length - 1])) line[--length] = '\0';
    if (!length) return true;
    if (strcmp(line, "stop") == 0) {
        motor_stop();
        current_wave_cancel();
        return true;
    }
    if (strcmp(line, "wave") == 0) {
        if (!current_wave_start()) return false;
        replay_index = 0;
        return true;
    }
    if (strcmp(line, "cal") == 0) return motor_calibrate(tick);
    char *end = line;
    while (*end && !is_space(*end)) ++end;
    if (!*end) return false;
    *end++ = '\0';
    const char *args = end;
    while (is_space(*args)) ++args;
    unsigned value;
    if (strcmp(line, "run") == 0) {
        if (!read_number(&args, 10u, MAX_DUTY_PERMILLE, &value)) return false;
        if (*args == '%') ++args;
        if (*args || !motor_run(tick, value)) return false;
        if (!value) current_wave_cancel();
        return true;
    }
    if (strcmp(line, "speed") == 0) {
        if (!read_number(&args, 1u, MAX_SPEED_RPM, &value) || *args || !motor_speed(tick, value))
            return false;
        if (!value) current_wave_cancel();
        return true;
    }
    if (strcmp(line, "pi") == 0) {
        unsigned ki;
        if (!read_number(&args, 1000u, MAX_PI_GAIN_MILLI, &value) || !is_space(*args)) return false;
        while (is_space(*args)) ++args;
        return read_number(&args, 1000u, MAX_PI_GAIN_MILLI, &ki) && !*args && motor_set_pi(value, ki);
    }
    return false;
}

void console_input(int byte, uint32_t tick)
{
    static char line[32];
    static size_t used;
    static bool discard;
    if (byte == '\r' || byte == '\n') {
        if (used || discard) {
            line[used] = '\0';
            rejected = discard || !execute(line, tick);
            current_publish_motor(motor_telemetry());
        }
        used = 0;
        discard = false;
    } else if (byte < 0 || (byte != '\t' && (byte < ' ' || byte > '~')) || used == sizeof(line) - 1) {
        discard = true;
    } else if (!discard) {
        line[used++] = (char)byte;
    }
}

static bool send_frame(MotorTelemetry t, CurrentRaw raw, int state, long wave_us)
{
    /* Truncate at 359.9 rather than round a valid last encoder count to 360.0. */
    unsigned angle10 = (unsigned)((uint32_t)t.raw_angle * 3600u / ENCODER_COUNTS);
    int iu = current_u_ma(raw), iw = current_w_ma(raw);
    unsigned u = (unsigned)(iu < 0 ? -iu : iu), w = (unsigned)(iw < 0 ? -iw : iw);
    char frame[80];
    int n = snprintf(frame, sizeof(frame), "%u.%u,%ld,%u,%d,%u,%u.%u,%s%u.%03u,%s%u.%03u,%ld\r\n",
                     angle10 / 10u, angle10 % 10u, (long)t.rpm, (unsigned)t.vector, state,
                     t.target_rpm, t.duty_permille / 10u, t.duty_permille % 10u,
                     iu < 0 ? "-" : "", u / 1000u, u % 1000u,
                     iw < 0 ? "-" : "", w / 1000u, w % 1000u, wave_us);
    return n > 0 && (size_t)n < sizeof(frame) && board_uart_send(frame, (size_t)n);
}

void console_report(void)
{
    MotorTelemetry live = motor_telemetry();
    if (current_wave_ready() && !rejected) {
        CurrentFrame frame = current_wave_frame(replay_index);
        if (live.state >= 0 || live.state == frame.motor.state) {
            if (replay_index == 0) replay_start = frame.cycles;
            long us = (long)((frame.cycles - replay_start) / board_cycles_per_us());
            if (send_frame(frame.motor, frame.raw, frame.motor.state, us) &&
                ++replay_index == CURRENT_WAVE_SAMPLES) current_wave_cancel();
            return;
        }
        current_wave_cancel();  /* Show a new live motor fault immediately. */
    }
    int state = rejected && live.state >= 0 ? -6 : (int)live.state;
    if (send_frame(live, current_latest(), state, -1)) rejected = false;
}
