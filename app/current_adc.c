#include "current_adc.h"
#include "board.h"
#include "current.h"
#include "adc/cy_adc.h"
#include "gpio/cy_gpio.h"
#include "sysint/cy_sysint.h"
#include "tcpwm/cy_tcpwm_counter.h"
#include "trigmux/cy_trigmux.h"

/* CYT2BL: TCPWM0 tr_out1[256] has a dedicated connection to SAR0 CH0. */
#define SAMPLE_TIMER TCPWM0_GRP1_CNT0
#define DISCARD_PAIRS 32u
static const cy_stc_adc_interrupt_source_t group_done = {.grpDone = true};
static uint32_t period_counts;
static volatile bool paused, discard_next;
static volatile unsigned sample_vector, sample_duty;
static volatile uint32_t last_pair_cycles;
static volatile uint32_t zero_pairs, zero_sum_u, zero_sum_w;

static void adc_group_done(void)
{
    uint32_t now = DWT->CYCCNT;
    CurrentRaw raw;
    cy_stc_adc_ch_status_t u, w;
    Cy_Adc_Channel_ClearInterruptStatus(&PASS0_SAR0->CH[1], &group_done);
    Cy_Adc_Channel_GetResult(&PASS0_SAR0->CH[0], &raw.u, &u);
    Cy_Adc_Channel_GetResult(&PASS0_SAR0->CH[1], &raw.w, &w);
    /* A second group-done since the acknowledge can straddle these reads. */
    if (!u.valid || !w.valid || PASS0_SAR0->CH[1].unINTR.stcField.u1GRP_DONE || paused) return;
    if (discard_next) {
        discard_next = false;   /* Drain any pair already in flight at the vector change. */
        return;
    }
    last_pair_cycles = now;
    current_record(raw, now, sample_vector, sample_duty);
    if (zero_pairs < DISCARD_PAIRS + CURRENT_ZERO_SAMPLES) {
        if (zero_pairs >= DISCARD_PAIRS) {
            zero_sum_u += raw.u;
            zero_sum_w += raw.w;
        }
        ++zero_pairs;
    }
}

void current_adc_pause(void)
{
    paused = true;
    Cy_Tcpwm_Counter_Disable(SAMPLE_TIMER);
    discard_next = true;
}

void current_adc_start(volatile stc_TCPWM_GRP_CNT_t *source, uint32_t on_counts,
                       unsigned vector, unsigned duty)
{
    /* Center of the longer plateau. Even at 50% duty, both apertures are
       separated from the switching edges by several microseconds. */
    uint32_t compare = on_counts >= period_counts / 2u ? on_counts / 2u :
                                                        (period_counts + on_counts) / 2u;
    Cy_Tcpwm_Counter_SetCompare0(SAMPLE_TIMER, compare);
    Cy_Tcpwm_Counter_SetCounter(SAMPLE_TIMER, 0);
    Cy_Tcpwm_Counter_Enable(SAMPLE_TIMER);
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    sample_vector = vector;
    sample_duty = duty;
    if (source != NULL) Cy_Tcpwm_TriggerStart(source);
    Cy_Tcpwm_TriggerStart(SAMPLE_TIMER);
    paused = false;
    __set_PRIMASK(saved);
}

unsigned board_cycles_per_us(void) { return SystemCoreClock / 1000000u; }

bool board_current_fresh(void)
{
    uint32_t last = last_pair_cycles;
    return DWT->CYCCNT - last < SystemCoreClock / 200u; /* 5 ms */
}

bool current_adc_init(uint32_t peri_hz, uint32_t period)
{
    period_counts = period;
    uint32_t divider = (peri_hz + 20000000u - 1u) / 20000000u;
    Cy_GPIO_Pin_FastInit(GPIO_PRT6, 5, CY_GPIO_DM_ANALOG, 0, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT6, 6, CY_GPIO_DM_ANALOG, 0, HSIOM_SEL_GPIO);
    if (Cy_SysClk_PeriphSetDivider(CY_SYSCLK_DIV_16_BIT, 1, divider - 1u) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphAssignDivider(PCLK_PASS0_CLOCK_SAR0, CY_SYSCLK_DIV_16_BIT, 1) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphEnableDivider(CY_SYSCLK_DIV_16_BIT, 1) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphAssignDivider(PCLK_TCPWM0_CLOCKS256, CY_SYSCLK_DIV_16_BIT, 0) != CY_SYSCLK_SUCCESS)
        return false;

    const cy_stc_adc_config_t sar = {
        .powerupTime = 15, .sarMuxEnable = true, .adcEnable = true, .sarIpEnable = true
    };
    cy_stc_adc_channel_config_t channel = {
        .triggerSelection = CY_ADC_TRIGGER_TCPWM, .pinAddress = CY_ADC_PIN_ADDRESS_AN5,
        .portAddress = CY_ADC_PORT_ADDRESS_SARMUX0, .sampleTime = 16
    };
    if (Cy_Adc_Init(PASS0_SAR0, &sar) != CY_ADC_SUCCESS ||
        Cy_Adc_Channel_Init(&PASS0_SAR0->CH[0], &channel) != CY_ADC_SUCCESS) return false;
    channel.triggerSelection = CY_ADC_TRIGGER_OFF;
    channel.pinAddress = CY_ADC_PIN_ADDRESS_AN6;
    channel.isGroupEnd = true;
    channel.mask = group_done;
    if (Cy_Adc_Channel_Init(&PASS0_SAR0->CH[1], &channel) != CY_ADC_SUCCESS) return false;
    Cy_Adc_Channel_Enable(&PASS0_SAR0->CH[1]);
    Cy_Adc_Channel_Enable(&PASS0_SAR0->CH[0]);

    const cy_stc_tcpwm_counter_config_t timer = {
        .period = period - 1u, .compare0 = period / 2u, .compareOrCapture = CY_TCPWM_COUNTER_MODE_COMPARE,
        .countInput = CY_TCPWM_INPUT1, .countInputMode = CY_TCPWM_INPUT_LEVEL,
        .trigger1EventCfg = CY_TCPWM_COUNTER_CC0_MATCH
    };
    const cy_stc_sysint_irq_t irq = {
        .sysIntSrc = pass_0_interrupts_sar_1_IRQn, .intIdx = CPUIntIdx2_IRQn, .isEnabled = true
    };
    if (Cy_Tcpwm_Counter_Init(SAMPLE_TIMER, &timer) != CY_RET_SUCCESS ||
        Cy_TrigMux_Connect1To1(TRIG_OUT_1TO1_1_TCPWM_TO_PASS_CH_TR0, 0, TRIGGER_TYPE_EDGE, 0) != CY_TRIGMUX_SUCCESS ||
        Cy_SysInt_InitIRQ(&irq) != CY_SYSINT_SUCCESS) return false;
    Cy_SysInt_SetSystemIrqVector(irq.sysIntSrc, adc_group_done);
    NVIC_SetPriority(irq.intIdx, 4u);
    NVIC_EnableIRQ(irq.intIdx);
    current_adc_start(NULL, 0, 0, 0);

    uint32_t start = DWT->CYCCNT;
    while (zero_pairs < DISCARD_PAIRS + CURRENT_ZERO_SAMPLES) {
        if (DWT->CYCCNT - start >= SystemCoreClock / 5u) return false;
    }
    return current_set_zero(zero_sum_u, zero_sum_w);
}
