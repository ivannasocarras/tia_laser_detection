// Pin definitions 
#pragma once

#include "driver/gpio.h"
#include "driver/adc.h"

// ***************** Status LED *****************
#define TARGET_LED_GPIO GPIO_NUM_2

// ***************** Photodiode Zone 1 *****************
#define ZONE1_ADC_GPIO     GPIO_NUM_34
#define ZONE1_ADC_CHANNEL  ADC1_CHANNEL_6  // ADC1, channel 6 → GPIO34
