#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/adc.h"
#include "esp_log.h"
#include "math.h"     
#include "pins.h"  

static const char *TAG = "TargetBoardZone1";

// ADC & analog parameters 
#define ADC_MAX_COUNTS      4095.0f
#define ADC_VREF_VOLTS      3.3f

// Feedback resistor of OPA2380 TIA (Rf) 
#define ZONE1_TIA_RF_OHMS   1000000.0f   // 1 MΩ 

// Sampling & calibration 
#define MAIN_LOOP_DELAY_MS          50      // 20 Hz main loop
#define SAMPLES_PER_READING         16      // average 16 samples each pass

#define ZONE1_CALIBRATION_SAMPLES   200     // number of averaged readings
#define ZONE1_CALIBRATION_DELAY_MS  20      // delay between calibration reads

// Hit detection based on delta = baseline - raw 
// Calibration will estimate noise_peak = max |delta| (no laser should be used during this time)
//    HIT_MARGIN = max(noise_peak * NOISE_MULTIPLIER, MIN_HIT_MARGIN_COUNTS)
//    RELEASE_MARGIN = HIT_MARGIN * RELEASE_MARGIN_FRACTION
//
#define NOISE_MULTIPLIER            10.0f   // how far above noise we require
#define MIN_HIT_MARGIN_COUNTS       150     

#define RELEASE_MARGIN_FRACTION     0.5f    

#define HIT_STREAK_REQUIRED         5       // 5 * 50ms = 250ms to enter hit
#define RELEASE_STREAK_REQUIRED     5       // 250ms to exit hit

// Global state 
static int  zone1_baseline        = 0;
static int  zone1_hit_margin      = 0;
static int  zone1_release_margin  = 0;

static bool zone1_hit_latched     = false;
static int  zone1_hit_streak      = 0;
static int  zone1_release_streak  = 0;

// Helpers 
static void init_status_led(void)
{
    gpio_config_t io_conf = 
    {
        .pin_bit_mask = (1ULL << TARGET_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    gpio_set_level(TARGET_LED_GPIO, 0);
}

static void init_zone1_adc(void)
{
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ZONE1_ADC_CHANNEL, ADC_ATTEN_DB_11);
    ESP_LOGI(TAG, "Zone1 ADC on GPIO=%d (channel=%d)", ZONE1_ADC_GPIO, ZONE1_ADC_CHANNEL);
}

static float counts_to_volts(int raw)
{
    return (raw / ADC_MAX_COUNTS) * ADC_VREF_VOLTS;
}

// Average N fast samples (reduces jittering)
static int read_zone1_avg_samples(int n)
{
    int32_t sum = 0;
    for (int i = 0; i < n; ++i) 
    {
        int r = adc1_get_raw(ZONE1_ADC_CHANNEL);
        sum += r;
    }
    return (int)(sum / n);
}

// Calibrate baseline and noise floor (No lasers should be used during this time)
static void calibrate_zone1(void)
{
    ESP_LOGI(TAG, "Zone1 calibration starting...");

    int64_t sum = 0;
    int     count = 0;
    int     baseline_guess = 0;
    int     noise_peak = 0;  // max delta during calibration

    for (int i = 0; i < ZONE1_CALIBRATION_SAMPLES; ++i) 
    {
        int raw = read_zone1_avg_samples(SAMPLES_PER_READING);

        if (i == 0) 
        {
            baseline_guess = raw;
        }

        sum += raw;
        count++;

        // Calibration: delta = baseline_guess - raw (downward swing)
        int delta = baseline_guess - raw;
        int ad    = (delta >= 0) ? delta : -delta;

        if (ad > noise_peak) 
        {
            noise_peak = ad;
        }

        vTaskDelay(pdMS_TO_TICKS(ZONE1_CALIBRATION_DELAY_MS));
    }

    if (count == 0) count = 1;
    zone1_baseline = (int)(sum / count);

    // Computes hit margin from noise_peak
    float margin_f = (float)noise_peak * NOISE_MULTIPLIER;

    if (margin_f < MIN_HIT_MARGIN_COUNTS) 
    {
        margin_f = MIN_HIT_MARGIN_COUNTS;
    }

    zone1_hit_margin     = (int)margin_f;
    zone1_release_margin = (int)(zone1_hit_margin * RELEASE_MARGIN_FRACTION);

    ESP_LOGI(TAG, "Calibration done. baseline=%d, noise_peak=%d, HIT_MARGIN=%d, RELEASE_MARGIN=%d",
        zone1_baseline, noise_peak, zone1_hit_margin, zone1_release_margin);
}

// Main 
void app_main(void)
{
    ESP_LOGI(TAG, "TargetBoard Zone1 (OPA2380+OP950, downward hits) starting...");

    init_status_led();
    init_zone1_adc();

    // Calibration phase 
    calibrate_zone1();

    while (1) {
        // Average multiple samples each loop
        int raw   = read_zone1_avg_samples(SAMPLES_PER_READING);

        // Calculates how far laser dropped below baseline 
        int delta = zone1_baseline - raw;

        float v_raw   = counts_to_volts(raw);
        float v_base  = counts_to_volts(zone1_baseline);
        float v_delta = v_base - v_raw;  // positive for downward swing

        // Photodiode current magnitude, convert current from ampere to microampere for printing
        float i_photo_a  = v_delta / ZONE1_TIA_RF_OHMS;
        float i_photo_ua = fabsf(i_photo_a * 1e6f);

        // Update streaks for hit/release
        if (delta > zone1_hit_margin) 
        {
            zone1_hit_streak++;
        } 
        else 
        {
            zone1_hit_streak = 0;
        }

        if (delta < zone1_release_margin) 
        {
            zone1_release_streak++;
        } 
        else 
        {
            zone1_release_streak = 0;
        }

        bool hit_now = zone1_hit_latched;

        // Enter hit state
        if (!zone1_hit_latched && zone1_hit_streak >= HIT_STREAK_REQUIRED)
        {
            zone1_hit_latched = true;
            hit_now = true;
        }

        // Exit hit state 
        if (zone1_hit_latched && zone1_release_streak >= RELEASE_STREAK_REQUIRED)
        {
            zone1_hit_latched = false;
            hit_now = false;
        }

        // LED turned on during target hits
        gpio_set_level(TARGET_LED_GPIO, hit_now ? 1 : 0);

        // Reading Prints on Monitor  
        ESP_LOGI(TAG, "Target Reading: V = %.3f V | I = %.2f uA | Hit = %c", 
            v_raw, i_photo_ua, hit_now ? 'Y' : 'N');
            
        vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_MS));
    }
}
