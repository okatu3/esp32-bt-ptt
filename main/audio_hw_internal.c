/* Audio backend: ESP32-WROOM with the chip's own ADC and DAC (no codec).
 *   GPIO34 (ADC1_CH6) <- radio speaker output (AC coupled, biased to ~1.3 V)
 *   GPIO25 (DAC1)     -> radio microphone input (through an attenuator)
 *
 * On the ESP32, ADC DMA and DAC DMA both need I2S0, so only the ADC uses DMA
 * (24 kHz, decimated to 8 kHz) and the DAC is written from a timer ISR.
 *
 * The 8-bit DAC sounds gritty when fed 8 kHz samples directly, so the TX path
 * is band-limited to telephone audio (300-3400 Hz), peak-limited, upsampled
 * to 32 kHz and quantised with 2nd-order noise shaping, which moves most of
 * the quantisation noise above the voice band.
 *
 * With CONFIG_BTPTT_TX_MAX98357A the TX audio goes to a MAX98357A on I2S1
 * instead (16-bit, 8 kHz). The ADC still uses I2S0. */
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_continuous.h"
#include "esp_log.h"
#include "sdkconfig.h"
#if CONFIG_BTPTT_TX_MAX98357A
#include "driver/i2s_std.h"
#include "esp_timer.h"
#else
#include "driver/dac_oneshot.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "hal/dac_ll.h"
#endif
#include "audio_hw.h"

#define TAG "audio"

#define OUT_RATE       8000
#define DECIM          3
#define ADC_RATE       (OUT_RATE * DECIM)
#define ADC_CHANNEL    ADC_CHANNEL_6        /* GPIO34 */
#define DAC_CHANNEL    DAC_CHAN_0           /* GPIO25 */
#define FRAME_SAMPLES  64                   /* 8 ms at 8 kHz */
#define FRAME_BYTES    (FRAME_SAMPLES * DECIM * SOC_ADC_DIGI_RESULT_BYTES)
#define FIR_TAPS       15
#define ADC_TO_PCM     16                   /* 12-bit ADC counts -> 16-bit PCM */
#define I2S_WRITE_MS   12                   /* a little over one 8 ms frame */
#define I2S_LIMIT      16384.0f             /* -6 dBFS: below the amp's clipping point */
#define UPS            4                    /* DAC rate = 32 kHz */
#define DAC_RATE       (OUT_RATE * UPS)
#define TIMER_HZ       8000000              /* DAC_RATE divides it exactly */
#define UPS_TAPS       32                   /* interpolation filter, UPS_TAPS / UPS per phase */
#define DAC_RING       2048                 /* power of 2 */
#define DAC_KEEP       (FRAME_SAMPLES * UPS * 4) /* max queued DAC samples (32 ms) */
#define LIMIT_LSB      110.0f               /* peak limit, DAC steps from mid-scale */

static adc_continuous_handle_t s_adc;
static volatile int32_t s_out_q8 = 256;

#if !CONFIG_BTPTT_TX_MAX98357A
static dac_oneshot_handle_t s_dac;

/* single producer (audio task) / single consumer (timer ISR), same core */
static uint8_t s_dac_buf[DAC_RING];
static volatile uint32_t s_dac_wr, s_dac_rd;
static uint8_t s_dac_last = 128;
static float s_ups[UPS_TAPS];     /* DAC interpolation */
static float s_ups_hist[UPS_TAPS / UPS];
static float s_ns_e1, s_ns_e2;
static uint32_t s_dither = 1;
#endif

static float s_fir[FIR_TAPS];     /* ADC decimation */

/* TX path state (audio task only) */
static float s_hp_b[3], s_hp_a[2], s_hp_x[2], s_hp_y[2];
static float s_lim_gain = 1.0f;

/* windowed-sinc low-pass, cut-off fc (Hz) at rate fs, DC gain = gain */
static void lowpass(float *h, int taps, float fc, float fs, float gain)
{
    const float f = fc / fs;
    const int m = taps - 1;
    float sum = 0;
    for (int i = 0; i < taps; i++) {
        float x = i - m / 2.0f;
        float sinc = x == 0 ? 2 * f : sinf(2 * (float)M_PI * f * x) / ((float)M_PI * x);
        float w = 0.54f - 0.46f * cosf(2 * (float)M_PI * i / m);
        h[i] = sinc * w;
        sum += h[i];
    }
    for (int i = 0; i < taps; i++) {
        h[i] *= gain / sum;
    }
}

static void filters_init(void)
{
    lowpass(s_fir, FIR_TAPS, 3400.0f, ADC_RATE, 1.0f);
#if !CONFIG_BTPTT_TX_MAX98357A
    lowpass(s_ups, UPS_TAPS, 3600.0f, DAC_RATE, UPS);
#endif

    /* 2nd-order Butterworth high-pass, 300 Hz at 8 kHz (RBJ cookbook) */
    float w0 = 2 * (float)M_PI * 300.0f / OUT_RATE;
    float alpha = sinf(w0) / (2 * 0.7071f);
    float c = cosf(w0), a0 = 1 + alpha;
    s_hp_b[0] = (1 + c) / 2 / a0;
    s_hp_b[1] = -(1 + c) / a0;
    s_hp_b[2] = (1 + c) / 2 / a0;
    s_hp_a[0] = -2 * c / a0;
    s_hp_a[1] = (1 - alpha) / a0;
}

/* TX conditioning: 300 Hz high-pass, then peak limiter (instant attack, ~0.3 s release) */
static float tx_condition(float x, float limit)
{
    float y = s_hp_b[0] * x + s_hp_b[1] * s_hp_x[0] + s_hp_b[2] * s_hp_x[1]
              - s_hp_a[0] * s_hp_y[0] - s_hp_a[1] * s_hp_y[1];
    s_hp_x[1] = s_hp_x[0];
    s_hp_x[0] = x;
    s_hp_y[1] = s_hp_y[0];
    s_hp_y[0] = y;

    float a = fabsf(y) * s_lim_gain;
    if (a > limit) {
        s_lim_gain *= limit / a;
    } else {
        s_lim_gain += (1.0f - s_lim_gain) * 0.0004f;
    }
    return y * s_lim_gain;
}

#if CONFIG_BTPTT_TX_MAX98357A
static i2s_chan_handle_t s_i2s;
static volatile uint32_t s_i2s_underruns;
static uint32_t s_i2s_dropped;

static bool i2s_underrun_cb(i2s_chan_handle_t h, i2s_event_data_t *ev, void *ctx)
{
    s_i2s_underruns++;
    return false;
}

static void i2s_out_init(void)
{
    i2s_chan_config_t ccfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    ccfg.dma_desc_num = 4;
    ccfg.dma_frame_num = FRAME_SAMPLES;
    ccfg.auto_clear = true;
    ESP_ERROR_CHECK(i2s_new_channel(&ccfg, &s_i2s, NULL));
    i2s_std_config_t scfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(OUT_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = CONFIG_BTPTT_MAX98357A_BCLK_GPIO,
            .ws = CONFIG_BTPTT_MAX98357A_LRC_GPIO,
            .dout = CONFIG_BTPTT_MAX98357A_DIN_GPIO,
            .din = I2S_GPIO_UNUSED,
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_i2s, &scfg));
    i2s_event_callbacks_t cbs = { .on_send_q_ovf = i2s_underrun_cb };
    ESP_ERROR_CHECK(i2s_channel_register_event_callback(s_i2s, &cbs, NULL));
    ESP_ERROR_CHECK(i2s_channel_enable(s_i2s));
}

static void tx_out(const int16_t *pcm, size_t n)
{
    static int16_t st[FRAME_SAMPLES * 2];
    const float scale = s_out_q8 / 256.0f;
    for (size_t i = 0; i < n; i++) {
        /* same sample in both slots: works with any SD_MODE channel setting */
        int16_t v = (int16_t)lrintf(tx_condition(pcm[i] * scale, I2S_LIMIT));
        st[i * 2] = v;
        st[i * 2 + 1] = v;
    }
    size_t done = 0;
    i2s_channel_write(s_i2s, st, n * 2 * sizeof(int16_t), &done, pdMS_TO_TICKS(I2S_WRITE_MS));
    s_i2s_dropped += (n * 2 * sizeof(int16_t) - done) / (2 * sizeof(int16_t));

    /* ADC and I2S clocks are independent: report any slip between them */
    static int64_t next_us, last_us;
    static uint32_t samples;
    samples += n;
    int64_t now = esp_timer_get_time();
    if (now >= next_us) {
        ESP_LOGI(TAG, "i2s underruns %lu, dropped %lu samples, audio rate %.1f Hz",
                 (unsigned long)s_i2s_underruns, (unsigned long)s_i2s_dropped,
                 last_us ? samples * 1e6 / (now - last_us) : 0.0);
        samples = 0;
        last_us = now;
        next_us = now + 10000000;
    }
}
#else
/* runs while flash is busy too (CONFIG_GPTIMER_ISR_CACHE_SAFE): IRAM/DRAM only */
static bool IRAM_ATTR dac_timer_isr(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *ctx)
{
    uint32_t rd = s_dac_rd;
    if (rd != s_dac_wr) {
        s_dac_last = s_dac_buf[rd & (DAC_RING - 1)];
        s_dac_rd = rd + 1;
    }
    dac_ll_update_output_value(DAC_CHANNEL, s_dac_last);
    return false;
}

static float dither(void)
{
    /* triangular, +-1 LSB, xorshift */
    s_dither ^= s_dither << 13;
    s_dither ^= s_dither >> 17;
    s_dither ^= s_dither << 5;
    float a = (s_dither & 0xffff) / 65536.0f;
    float b = (s_dither >> 16) / 65536.0f;
    return a - b;
}

static uint8_t quantise(float x)
{
    /* error feedback, noise transfer (1 - z^-1)^2 */
    float v = x - 2 * s_ns_e1 + s_ns_e2;
    float q = floorf(v + dither() + 0.5f);
    if (q < -128) {
        q = -128;
    } else if (q > 127) {
        q = 127;
    }
    float e = q - v;
    s_ns_e2 = s_ns_e1;
    s_ns_e1 = e > 4 ? 4 : (e < -4 ? -4 : e); /* stay stable after clipping */
    return (uint8_t)(q + 128);
}

static void tx_out(const int16_t *pcm, size_t n)
{
    const float scale = s_out_q8 / 65536.0f; /* PCM -> DAC steps */
    const int hist = UPS_TAPS / UPS;
    uint32_t wr = s_dac_wr;
    for (size_t i = 0; i < n; i++) {
        /* telephone band: 300 Hz here, the 3.4 kHz edge is the interpolator */
        float y = tx_condition(pcm[i] * scale, LIMIT_LSB);

        memmove(&s_ups_hist[1], &s_ups_hist[0], (hist - 1) * sizeof(float));
        s_ups_hist[0] = y;
        if (wr - s_dac_rd > DAC_KEEP) {
            continue; /* ADC clock slightly fast: drop instead of piling up */
        }
        for (int p = 0; p < UPS; p++) {
            float acc = 0;
            for (int k = 0; k < hist; k++) {
                acc += s_ups[p + k * UPS] * s_ups_hist[k];
            }
            s_dac_buf[wr & (DAC_RING - 1)] = quantise(acc);
            wr++;
        }
    }
    s_dac_wr = wr;
}
#endif /* CONFIG_BTPTT_TX_MAX98357A */

static void audio_task(void *arg)
{
#if !CONFIG_BTPTT_TX_MAX98357A
    /* the DAC timer ISR lives on this task's core, next to the producer */
    gptimer_handle_t timer;
    gptimer_config_t tcfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&tcfg, &timer));
    gptimer_alarm_config_t acfg = {
        .alarm_count = TIMER_HZ / DAC_RATE,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &acfg));
    gptimer_event_callbacks_t cbs = { .on_alarm = dac_timer_isr };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
#endif

    static uint8_t raw[FRAME_BYTES];
    float hist[FIR_TAPS] = { 0 };
    int hpos = 0, phase = 0;
    float dc_x = 0, dc_y = 0;
    int16_t in[FRAME_SAMPLES], out[FRAME_SAMPLES];
    int nin = 0;

    ESP_ERROR_CHECK(adc_continuous_start(s_adc));
    for (;;) {
        uint32_t len = 0;
        if (adc_continuous_read(s_adc, raw, sizeof(raw), &len, ADC_MAX_DELAY) != ESP_OK) {
            continue;
        }
        for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= len; i += SOC_ADC_DIGI_RESULT_BYTES) {
            const adc_digi_output_data_t *d = (const adc_digi_output_data_t *)&raw[i];
            hist[hpos] = (float)d->type1.data;
            hpos = (hpos + 1) % FIR_TAPS;
            if (++phase < DECIM) {
                continue;
            }
            phase = 0;
            float acc = 0;
            for (int k = 0; k < FIR_TAPS; k++) {
                acc += s_fir[k] * hist[(hpos + k) % FIR_TAPS];
            }
            /* remove the bias / DC (one-pole high-pass, ~20 Hz) */
            float y = acc - dc_x + 0.985f * dc_y;
            dc_x = acc;
            dc_y = y;
            float v = y * ADC_TO_PCM;
            in[nin++] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
            if (nin == FRAME_SAMPLES) {
                nin = 0;
                audio_io_radio_in(in, FRAME_SAMPLES);
                audio_io_radio_out(out, FRAME_SAMPLES);
                tx_out(out, FRAME_SAMPLES);
            }
        }
    }
}

esp_err_t audio_hw_init(void)
{
    filters_init();

#if !CONFIG_BTPTT_TX_MAX98357A
    dac_oneshot_config_t dcfg = { .chan_id = DAC_CHANNEL };
    ESP_ERROR_CHECK(dac_oneshot_new_channel(&dcfg, &s_dac));
    dac_oneshot_output_voltage(s_dac, 128);
#endif

    adc_continuous_handle_cfg_t hcfg = {
        .max_store_buf_size = FRAME_BYTES * 4,
        .conv_frame_size = FRAME_BYTES,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&hcfg, &s_adc));
    adc_digi_pattern_config_t pattern = {
        .atten = ADC_ATTEN_DB_12,
        .channel = ADC_CHANNEL,
        .unit = ADC_UNIT_1,
        .bit_width = SOC_ADC_DIGI_MAX_BITWIDTH,
    };
    adc_continuous_config_t acfg = {
        .pattern_num = 1,
        .adc_pattern = &pattern,
        /* measured: the ESP32 ADC runs at 9/11 of the requested rate */
        .sample_freq_hz = ADC_RATE * 11 / 9,
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = ADC_DIGI_OUTPUT_FORMAT_TYPE1,
    };
    ESP_ERROR_CHECK(adc_continuous_config(s_adc, &acfg));

#if CONFIG_BTPTT_TX_MAX98357A
    i2s_out_init();
#endif

    ESP_LOGI(TAG, "board: %s", audio_hw_name());
    xTaskCreatePinnedToCore(audio_task, "audio", 4096, NULL, configMAX_PRIORITIES - 4, NULL, 1);
    return ESP_OK;
}

void audio_hw_set_out_vol(int vol)
{
    s_out_q8 = vol * 256 / 100;
}

const char *audio_hw_name(void)
{
#if CONFIG_BTPTT_TX_MAX98357A
    return "ESP32-WROOM internal ADC (GPIO34) / MAX98357A (I2S)";
#else
    return "ESP32-WROOM internal ADC (GPIO34) / DAC (GPIO25)";
#endif
}
