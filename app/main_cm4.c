#include "cy_project.h"
#include "board.h"
#include "motor.h"
#include "console.h"
#include "current.h"

static volatile uint32_t ticks;

void SysTick_Handler(void)
{
    ++ticks;
}

static void fault_loop(char *frame, size_t length)
{
    bridge_off();
    for (;;) {
        board_uart_send(frame, length);
        Cy_SysLib_Delay(100);
    }
}

int main(void)
{
    static char board_fault[] = "0.0,0,0,-7,0,0.0,0.000,0.000,-1\r\n";
    static char current_fault[] = "0.0,0,0,-8,0,0.0,0.000,0.000,-1\r\n";
    SystemCoreClockUpdate();
    if (!board_init() || SysTick_Config(SystemCoreClock / CONTROL_HZ) != 0u)
        fault_loop(board_fault, sizeof(board_fault) - 1u);
    __enable_irq();
    if (!board_current_init()) fault_loop(current_fault, sizeof(current_fault) - 1u);
    motor_init();
    current_publish_motor(motor_telemetry());
    uint32_t serviced = ticks, reported = ticks;
    for (;;) {
        uint32_t now = ticks;
        if (now != serviced) {
            if (!board_current_fresh()) fault_loop(current_fault, sizeof(current_fault) - 1u);
            uint16_t raw = 0;
            bool valid = encoder_read(&raw);
            motor_sample(now, valid, raw);
            current_publish_motor(motor_telemetry());
            serviced = now;
        }
        /* Bound serial processing per visit so a flood cannot monopolize commutation. */
        for (unsigned i = 0; i < 8; ++i) {
            int byte = board_uart_get();
            if (byte == -1) break;
            console_input(byte, ticks);
        }
        if (now - reported >= (current_wave_ready() ? TICKS_MS(5) : TICKS_MS(20))) {
            reported = now;
            console_report();
        }
    }
}
