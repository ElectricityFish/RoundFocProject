#ifndef ROUND_FOC_CURRENT_ADC_H
#define ROUND_FOC_CURRENT_ADC_H

#include "cy_project.h"

bool current_adc_init(uint32_t peri_hz, uint32_t period);
void current_adc_pause(void);
void current_adc_start(volatile stc_TCPWM_GRP_CNT_t *source, uint32_t on_counts,
                       unsigned vector, unsigned duty);

#endif
