#include "board.h"
#include "motor.h"
#include "cy_project.h"
#include "adc/cy_adc.h"
#include "gpio/cy_gpio.h"
#include "scb/cy_scb_spi.h"
#include "scb/cy_scb_uart.h"
#include "tcpwm/cy_tcpwm_pwm.h"

#define PWM_HZ              20000u
#define BRIDGE_BLANK_US     2u
#define BOOTSTRAP_US        60u
#define DRV_NSLEEP_PORT     GPIO_PRT0
#define DRV_NSLEEP_PIN      0u
#define DRV_NFAULT_PORT     GPIO_PRT0
#define DRV_NFAULT_PIN      1u
#define DRV_SLEEP_US        50u
#define DRV_WAKE_MIN_MS     2u
#define DRV_WAKE_MAX_MS     10u
#define TLE5012_PON_MS      10u
#define TLE5012_CMD_STAT    0x8001u
#define TLE5012_CMD_AVAL    0x8021u
#define SPI_OVERSAMPLE      8u
#define SPI_HZ              2000000u
#define UART_OVERSAMPLE     16u
#define UART_BAUD           115200u
#define VBUS_ADC_PORT       GPIO_PRT7
#define VBUS_ADC_PIN        2u
#define VBUS_ADC_HZ         10000000u
#define VBUS_VREF_MV        3300u      /* VREFH = VDDA = 3.3 V (U6 RT9013-33GB) */
#define VBUS_R_TOP_OHM      10000u     /* R15 = 10 kOhm (Bat -> ADC_bat) */
#define VBUS_R_BOT_OHM      1000u      /* R16 = 1 kOhm  (ADC_bat -> GND) */
#define VBUS_ADC_FULL_SCALE 4096u      /* 12-bit SAR ADC */

typedef struct {
    volatile stc_GPIO_PRT_t *port;
    unsigned high, low;
    en_hsiom_sel_t pwm_mux;
    volatile stc_TCPWM_GRP_CNT_t *counter;
    en_clk_dst_t clock;
} Phase;

static const Phase phases[] = {
    {GPIO_PRT14, 0, 1, P14_0_TCPWM0_LINE48, TCPWM0_GRP0_CNT48, PCLK_TCPWM0_CLOCKS48},
    {GPIO_PRT18, 4, 5, P18_4_TCPWM0_LINE53, TCPWM0_GRP0_CNT53, PCLK_TCPWM0_CLOCKS53},
    {GPIO_PRT18, 6, 7, P18_6_TCPWM0_LINE51, TCPWM0_GRP0_CNT51, PCLK_TCPWM0_CLOCKS51}
};

/* Indices advance the stator field by +60 electrical degrees from U+ V-. */
static const uint8_t drive_pair[6][2] = {{0,1}, {0,2}, {1,2}, {1,0}, {2,0}, {2,1}};
static unsigned active_vector = 6, active_duty;
static uint32_t pwm_counts;

/* CM4 IAR Watch: counts since reset and the last TLE5012B 16-bit SSC replies. */
static volatile struct {
    uint32_t valid_samples, transfer_errors, crc_errors, safety_errors;
    uint16_t aval, safety, stat;
    bool stat_received;
} encoder_diag;

/* CM4 IAR Watch: last 16x-averaged PASS0_SAR0 AN10 (P7.2) reading and converted bus voltage. */
static volatile struct {
    uint16_t raw;
    uint16_t mv;
} vbus_diag;

void bridge_off(void)
{
    /* High-side GPIO latches always contain zero. Remove the PWM route first. */
    for (unsigned i = 0; i < 3; ++i) {
        Cy_GPIO_SetHSIOM(phases[i].port, phases[i].high, HSIOM_SEL_GPIO);
        Cy_GPIO_Clr(phases[i].port, phases[i].low);
        Cy_Tcpwm_Pwm_Disable(phases[i].counter);
    }
    __DSB();
    active_vector = 6;
    active_duty = 0;
}

bool board_driver_fault(void)
{
    return Cy_GPIO_Read(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == 0u;
}

static bool driver_wake(unsigned min_ms)
{
    Cy_GPIO_Set(DRV_NSLEEP_PORT, DRV_NSLEEP_PIN);
    __DSB();
    for (unsigned ms = 0; ms < DRV_WAKE_MAX_MS; ++ms) {
        Cy_SysLib_DelayUs(1000u);
        if (ms + 1u >= min_ms && !board_driver_fault()) return true;
    }
    return !board_driver_fault();
}

bool board_driver_reset(void)
{
    /* DRV8328 requires all INHx/INLx low before driving nSLEEP low to clear latched faults. */
    bridge_off();
    Cy_GPIO_Clr(DRV_NSLEEP_PORT, DRV_NSLEEP_PIN);
    __DSB();
    Cy_SysLib_DelayUs(DRV_SLEEP_US);
    return driver_wake(DRV_WAKE_MIN_MS);
}

void bridge_drive(unsigned vector, unsigned duty)
{
    if (vector >= 6 || duty == 0 || duty > MAX_DUTY_PERMILLE) {
        bridge_off();
        return;
    }
    if (vector == active_vector && duty == active_duty) return;

    bool starting = active_vector == 6;
    const Phase *source = &phases[drive_pair[vector][0]];
    const Phase *sink = &phases[drive_pair[vector][1]];
    bridge_off();
    Cy_SysLib_DelayUs(BRIDGE_BLANK_US);
    if (starting) {
        /* Charge all three bootstrap capacitors with every high-side MOSFET off. */
        for (unsigned i = 0; i < 3; ++i) Cy_GPIO_Set(phases[i].port, phases[i].low);
        __DSB();
        Cy_SysLib_DelayUs(BOOTSTRAP_US);
        for (unsigned i = 0; i < 3; ++i) Cy_GPIO_Clr(phases[i].port, phases[i].low);
        __DSB();
        Cy_SysLib_DelayUs(BRIDGE_BLANK_US);
    }
    Cy_Tcpwm_Pwm_SetCompare0(source->counter, (pwm_counts * duty + 500u) / 1000u);
    Cy_Tcpwm_Pwm_SetCounter(source->counter, 0);
    Cy_GPIO_Set(sink->port, sink->low);
    Cy_GPIO_SetHSIOM(source->port, source->high, source->pwm_mux);
    Cy_Tcpwm_Pwm_Enable(source->counter);
    Cy_Tcpwm_TriggerStart(source->counter);
    active_vector = vector;
    active_duty = duty;
}

static bool scb_clock(en_clk_dst_t clock, unsigned divider, uint32_t target)
{
    const cy_en_divider_types_t type = CY_SYSCLK_DIV_24_5_BIT;
    uint32_t actual;
    return Cy_SysClk_PeriphSetFracDividerAuto(type, divider, target, &actual) == CY_SYSCLK_SUCCESS &&
           actual >= target - target / 100u && actual <= target + target / 100u &&
           Cy_SysClk_PeriphAssignDivider(clock, type, divider) == CY_SYSCLK_SUCCESS &&
           Cy_SysClk_PeriphEnableDivider(type, divider) == CY_SYSCLK_SUCCESS;
}

static bool ssc_read_reg(uint16_t command, uint16_t *data, uint16_t *safety);
static uint8_t tle5012_crc8(uint16_t command, uint16_t data);

static bool vbus_poll(void)
{
    cy_stc_adc_interrupt_source_t intr = {0};
    if (Cy_Adc_Channel_GetInterruptStatus(PASS0_SAR0_CH0, &intr) == CY_ADC_SUCCESS && intr.grpDone) {
        uint16_t raw = 0;
        cy_stc_adc_ch_status_t status = {0};
        static const cy_stc_adc_interrupt_source_t clear_all = {
            .grpDone = true, .grpCancelled = true, .grpOverflow = true,
            .chRange = true, .chPulse = true, .chOverflow = true
        };
        if (Cy_Adc_Channel_GetResult(PASS0_SAR0_CH0, &raw, &status) == CY_ADC_SUCCESS && status.valid) {
            uint32_t scale_mv = VBUS_VREF_MV * (VBUS_R_TOP_OHM + VBUS_R_BOT_OHM) / VBUS_R_BOT_OHM;
            uint32_t mv = ((uint32_t)raw * scale_mv + VBUS_ADC_FULL_SCALE / 2u) / VBUS_ADC_FULL_SCALE;
            vbus_diag.raw = raw;
            vbus_diag.mv = (uint16_t)mv;
        }
        Cy_Adc_Channel_ClearInterruptStatus(PASS0_SAR0_CH0, &clear_all);
        Cy_Adc_Channel_SoftwareTrigger(PASS0_SAR0_CH0);
        return true;
    }
    cy_stc_adc_group_status_t grp = {0};
    if (Cy_Adc_Channel_GetGroupStatus(PASS0_SAR0_CH0, &grp) == CY_ADC_SUCCESS && !grp.grpBusy) {
        Cy_Adc_Channel_SoftwareTrigger(PASS0_SAR0_CH0);
    }
    return false;
}

unsigned board_bus_voltage_mv(void)
{
    (void)vbus_poll();
    return vbus_diag.mv;
}

bool board_init(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        Cy_GPIO_Pin_FastInit(phases[i].port, phases[i].high, CY_GPIO_DM_STRONG_IN_OFF, 0, HSIOM_SEL_GPIO);
        Cy_GPIO_Pin_FastInit(phases[i].port, phases[i].low, CY_GPIO_DM_STRONG_IN_OFF, 0, HSIOM_SEL_GPIO);
    }
    /* Keep DRV8328A asleep while PWM pins settle, then wake after peripheral setup. */
    Cy_GPIO_Pin_FastInit(DRV_NSLEEP_PORT, DRV_NSLEEP_PIN, CY_GPIO_DM_STRONG_IN_OFF, 0, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(DRV_NFAULT_PORT, DRV_NFAULT_PIN, CY_GPIO_DM_HIGHZ, 0, HSIOM_SEL_GPIO);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    Cy_GPIO_Pin_FastInit(GPIO_PRT7, 0, CY_GPIO_DM_HIGHZ, 0, P7_0_SCB5_UART_RX);
    Cy_GPIO_Pin_FastInit(GPIO_PRT7, 1, CY_GPIO_DM_STRONG_IN_OFF, 1, P7_1_SCB5_UART_TX);
    const cy_stc_scb_uart_config_t uart = {
        .uartMode = CY_SCB_UART_STANDARD, .oversample = UART_OVERSAMPLE, .dataWidth = 8,
        .stopBits = CY_SCB_UART_STOP_BITS_1, .parity = CY_SCB_UART_PARITY_NONE,
        .dropOnFrameError = true, .breakWidth = 11
    };
    if (!scb_clock(PCLK_SCB5_CLOCK, 0, UART_BAUD * UART_OVERSAMPLE) ||
        Cy_SCB_UART_Init(SCB5, &uart, NULL) != CY_SCB_UART_SUCCESS) return false;
    Cy_SCB_UART_Enable(SCB5);

    /* TLE5012B 3-wire SSC: P13.0 reads SSC_DATA directly; P13.1 drives via 470 ohm only during TX. */
    Cy_GPIO_Pin_FastInit(GPIO_PRT13, 3, CY_GPIO_DM_STRONG_IN_OFF, 1, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT13, 0, CY_GPIO_DM_HIGHZ, 0, P13_0_SCB3_SPI_MISO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT13, 1, CY_GPIO_DM_ANALOG, 0, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(GPIO_PRT13, 2, CY_GPIO_DM_STRONG_IN_OFF, 0, P13_2_SCB3_SPI_CLK);
    const cy_stc_scb_spi_config_t spi = {
        .spiMode = CY_SCB_SPI_MASTER, .subMode = CY_SCB_SPI_MOTOROLA,
        .sclkMode = CY_SCB_SPI_CPHA1_CPOL0, .oversample = SPI_OVERSAMPLE,
        .rxDataWidth = 16, .txDataWidth = 16, .enableMsbFirst = true, .enableTransferSeperation = false
    };
    if (!scb_clock(PCLK_SCB3_CLOCK, 1, SPI_HZ * SPI_OVERSAMPLE) ||
        Cy_SCB_SPI_Init(SCB3, &spi, NULL) != CY_SCB_SPI_SUCCESS) return false;
    Cy_SCB_SPI_Enable(SCB3);

    uint32_t peri_hz;
    if (Cy_SysClk_GetClkPeriFrequency(&peri_hz) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphSetDivider(CY_SYSCLK_DIV_16_BIT, 0, 0) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphEnableDivider(CY_SYSCLK_DIV_16_BIT, 0) != CY_SYSCLK_SUCCESS) return false;
    pwm_counts = (peri_hz + PWM_HZ / 2u) / PWM_HZ;
    if (pwm_counts < 1000 || pwm_counts > 65536u) return false;
    const cy_stc_tcpwm_pwm_config_t pwm = {
        .pwmMode = CY_TCPWM_PWM_MODE_PWM, .period = pwm_counts - 1u,
        .cc0MatchMode = CY_TCPWM_PWM_TR_CTRL2_CLEAR, .overflowMode = CY_TCPWM_PWM_TR_CTRL2_SET,
        .cc1MatchMode = CY_TCPWM_PWM_TR_CTRL2_NO_CHANGE, .underflowMode = CY_TCPWM_PWM_TR_CTRL2_NO_CHANGE,
        .countInput = CY_TCPWM_INPUT1, .countInputMode = CY_TCPWM_INPUT_LEVEL,
        .pwmOnDisable = CY_TCPWM_PWM_OUT_MODE_LOW
    };
    for (unsigned i = 0; i < 3; ++i) {
        if (Cy_SysClk_PeriphAssignDivider(phases[i].clock, CY_SYSCLK_DIV_16_BIT, 0) != CY_SYSCLK_SUCCESS ||
            Cy_Tcpwm_Pwm_Init(phases[i].counter, &pwm) != CY_RET_SUCCESS) return false;
    }

    /* Bus voltage ADC: P7.2 (ADC_bat = PASS0_SARMUX_PADS10 = PASS0_SAR0 AN10), 10 kOhm / 1 kOhm. */
    Cy_GPIO_Pin_FastInit(VBUS_ADC_PORT, VBUS_ADC_PIN, CY_GPIO_DM_ANALOG, 0, HSIOM_SEL_GPIO);
    uint32_t adc_div = (peri_hz + VBUS_ADC_HZ - 1u) / VBUS_ADC_HZ;
    if (adc_div == 0u || adc_div > 65536u ||
        Cy_SysClk_PeriphSetDivider(CY_SYSCLK_DIV_16_BIT, 1, adc_div - 1u) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphAssignDivider(PCLK_PASS0_CLOCK_SAR0, CY_SYSCLK_DIV_16_BIT, 1) != CY_SYSCLK_SUCCESS ||
        Cy_SysClk_PeriphEnableDivider(CY_SYSCLK_DIV_16_BIT, 1) != CY_SYSCLK_SUCCESS) return false;
    const cy_stc_adc_config_t adc_cfg = {
        .preconditionTime = 0u, .powerupTime = 0u, .enableIdlePowerDown = false,
        .msbStretchMode = CY_ADC_MSB_STRETCH_MODE_1CYCLE, .enableHalfLsbConv = false,
        .sarMuxEnable = true, .adcEnable = true, .sarIpEnable = true
    };
    if (Cy_Adc_Init(PASS0_SAR0, &adc_cfg) != CY_ADC_SUCCESS) return false;
    const cy_stc_adc_channel_config_t vbus_ch = {
        .triggerSelection = CY_ADC_TRIGGER_OFF, .channelPriority = 0u,
        .preenptionType = CY_ADC_PREEMPTION_ABORT_CANCEL, .isGroupEnd = true,
        .doneLevel = CY_ADC_DONE_LEVEL_PULSE, .pinAddress = CY_ADC_PIN_ADDRESS_AN10,
        .portAddress = CY_ADC_PORT_ADDRESS_SARMUX0, .extMuxSelect = 0u, .extMuxEnable = false,
        .preconditionMode = CY_ADC_PRECONDITION_MODE_OFF,
        .overlapDiagMode = CY_ADC_OVERLAP_DIAG_MODE_OFF, .sampleTime = 16u,
        .calibrationValueSelect = CY_ADC_CALIBRATION_VALUE_REGULAR,
        .postProcessingMode = CY_ADC_POST_PROCESSING_MODE_AVG,
        .resultAlignment = CY_ADC_RESULT_ALIGNMENT_RIGHT,
        .signExtention = CY_ADC_SIGN_EXTENTION_UNSIGNED, .averageCount = 15u, .rightShift = 4u,
        .rangeDetectionMode = CY_ADC_RANGE_DETECTION_MODE_BELOW_LO,
        .rangeDetectionLoThreshold = 0u, .rangeDetectionHiThreshold = 0u, .mask = {0}
    };
    if (Cy_Adc_Channel_Init(PASS0_SAR0_CH0, &vbus_ch) != CY_ADC_SUCCESS) return false;
    Cy_Adc_Channel_Enable(PASS0_SAR0_CH0);

    /* Wake DRV8328A and allow TLE5012B power-on BIST (tPon <= 7 ms) and SAR analog to settle.
       Do not fail init if PVDD is absent; nFAULT is reported as MOTOR_DRIVER_FAULT. */
    (void)driver_wake(TLE5012_PON_MS);

    /* Prime the first 16x-averaged bus voltage sample so the first telemetry frame is populated. */
    Cy_Adc_Channel_SoftwareTrigger(PASS0_SAR0_CH0);
    for (unsigned i = 0; i < 40u && !vbus_poll(); ++i) Cy_SysLib_DelayUs(10u);

    /* Read STAT once to clear power-on S_RST so Safety Word bit 15 returns to 1. */
    uint16_t stat = 0, safety = 0;
    if (ssc_read_reg(TLE5012_CMD_STAT, &stat, &safety) &&
        (safety & 0xFFu) == tle5012_crc8(TLE5012_CMD_STAT, stat)) {
        encoder_diag.stat = stat;
        encoder_diag.stat_received = true;
    }
    return true;
}

static void ssc_tx_enable(void)
{
    Cy_GPIO_SetHSIOM(GPIO_PRT13, 1, P13_1_SCB3_SPI_MOSI);
    Cy_GPIO_SetDrivemode(GPIO_PRT13, 1, CY_GPIO_DM_STRONG_IN_OFF);
    __DSB();
}

static void ssc_tx_release(void)
{
    Cy_GPIO_SetDrivemode(GPIO_PRT13, 1, CY_GPIO_DM_ANALOG);
    Cy_GPIO_SetHSIOM(GPIO_PRT13, 1, HSIOM_SEL_GPIO);
    __DSB();
}

static bool spi_xfer16(uint16_t tx, uint16_t *rx)
{
    bool ok = Cy_SCB_SPI_Write(SCB3, tx) == 1u;
    uint32_t start = DWT->CYCCNT;
    while (ok && (Cy_SCB_SPI_GetNumInRxFifo(SCB3) == 0u || Cy_SCB_SPI_IsBusBusy(SCB3))) {
        ok = DWT->CYCCNT - start < SystemCoreClock / 25000u; /* 40 us per word */
    }
    if (ok) {
        uint16_t word = (uint16_t)Cy_SCB_SPI_Read(SCB3);
        if (rx) *rx = word;
        return true;
    }
    ++encoder_diag.transfer_errors;
    /* SDL 8.7.0 SPI_Disable clears all of CTRL, including MODE, MEM_WIDTH and OVS. */
    SCB3->unCTRL.stcField.u1ENABLED = 0u;
    Cy_SCB_SPI_ClearRxFifo(SCB3);
    Cy_SCB_SPI_ClearTxFifo(SCB3);
    Cy_SCB_SPI_Enable(SCB3);
    return false;
}

/* TLE5012B 3-wire SSC holds CSQ low across Command -> twr_delay -> Data -> Safety Word. */
static bool ssc_read_reg(uint16_t command, uint16_t *data, uint16_t *safety)
{
    Cy_SCB_SPI_ClearRxFifo(SCB3);
    ssc_tx_enable();
    Cy_GPIO_Clr(GPIO_PRT13, 3);
    Cy_SysLib_DelayUs(1); /* tCSs >= 105 ns */
    bool ok = spi_xfer16(command, NULL);
    ssc_tx_release();
    if (ok) {
        Cy_SysLib_DelayUs(1); /* twr_delay >= 130 ns */
        ok = spi_xfer16(0xFFFFu, data) && spi_xfer16(0xFFFFu, safety);
    }
    Cy_SysLib_DelayUs(1); /* tCSh >= 105 ns */
    Cy_GPIO_Set(GPIO_PRT13, 3);
    Cy_SysLib_DelayUs(1); /* tCSoff >= 600 ns */
    return ok;
}

/* SAE J1850 CRC-8 (poly 0x1D, seed 0xFF, inverted remainder) over Command + Data (MSB first). */
static uint8_t tle5012_crc8(uint16_t command, uint16_t data)
{
    const uint8_t bytes[4] = {
        (uint8_t)(command >> 8), (uint8_t)(command & 0xFFu),
        (uint8_t)(data >> 8), (uint8_t)(data & 0xFFu)
    };
    uint8_t crc = 0xFFu;
    for (unsigned i = 0; i < 4u; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8u; ++bit) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x1Du : 0u));
        }
    }
    return (uint8_t)(~crc);
}

bool encoder_read(uint16_t *angle)
{
    uint16_t aval = 0, safety = 0;
    if (!ssc_read_reg(TLE5012_CMD_AVAL, &aval, &safety)) return false;
    encoder_diag.aval = aval;
    encoder_diag.safety = safety;
    if ((safety & 0xFFu) != tle5012_crc8(TLE5012_CMD_AVAL, aval)) {
        ++encoder_diag.crc_errors;
        return false;
    }
    if ((safety & 0xF000u) != 0xF000u) {
        ++encoder_diag.safety_errors;
        /* Reading STAT captures the cause (S_RST/S_MAGOL/S_XYOL/S_VR) and clears latched flags. */
        uint16_t stat = 0, stat_safety = 0;
        bool received = ssc_read_reg(TLE5012_CMD_STAT, &stat, &stat_safety) &&
                        (stat_safety & 0xFFu) == tle5012_crc8(TLE5012_CMD_STAT, stat);
        if (received) encoder_diag.stat = stat;
        encoder_diag.stat_received = received;
        return false;
    }
    ++encoder_diag.valid_samples;
    *angle = aval & 0x7FFFu;
    return true;
}

int board_uart_get(void)
{
    const uint32_t errors = CY_SCB_UART_RX_OVERFLOW | CY_SCB_UART_RX_ERR_FRAME |
                            CY_SCB_UART_RX_ERR_PARITY | CY_SCB_UART_RX_BREAK_DETECT;
    if (Cy_SCB_UART_GetRxFifoStatus(SCB5) & errors) {
        Cy_SCB_UART_ClearRxFifo(SCB5);
        Cy_SCB_UART_ClearRxFifoStatus(SCB5, errors);
        return -2; /* Discard the damaged line through its next terminator. */
    }
    /* SDL 8.7.0 Get() reads RX_FIFO_RD directly, even when it is empty. */
    if (Cy_SCB_UART_GetNumInRxFifo(SCB5) == 0) return -1;
    return (int)(Cy_SCB_UART_Get(SCB5) & 0xFFu);
}

void board_uart_send(char *frame, size_t length)
{
    if (length <= Cy_SCB_GetFifoSize(SCB5) - Cy_SCB_UART_GetNumInTxFifo(SCB5)) {
        (void)Cy_SCB_UART_PutArray(SCB5, frame, length);
    }
}
