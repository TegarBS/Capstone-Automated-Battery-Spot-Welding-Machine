/*
 * Latensi.cpp
 *
 *  Created on: Dec 22, 2026
 *      Author: Tegar
 */

#include "Latensi.h"
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

#define WARMUP_SAMPLES   5
#define MEASURE_SAMPLES  100
#define TOTAL_SAMPLES    (WARMUP_SAMPLES + MEASURE_SAMPLES)
#define EXTI_TEST_PIN_IDX  0  // Ganti sesuai nomor pin limit switch (0..15)

// Variabel global agar mudah dibaca di jendela Expressions STM32CubeIDE
LatencyStats_t stats;

volatile uint32_t t_start = 0;
volatile uint32_t t_end = 0;
volatile uint32_t raw_idx = 0;
volatile uint8_t  is_testing = 0;

volatile uint16_t Backup = 99;

uint32_t samples[MEASURE_SAMPLES];

// Fungsi pembanding untuk mengurutkan array uint32_t (ascending)
int compare_u32(const void *a, const void *b) {
    uint32_t ua = *(const uint32_t *)a;
    uint32_t ub = *(const uint32_t *)b;
    return (ua > ub) - (ua < ub);
}

// Fungsi bantu hitung persentil (metode linear interpolation seperti PERCENTILE.INC Excel)
float calc_percentile(const uint32_t *sorted, uint16_t n, float p) {
    float idx = (p / 100.0f) * (float)(n - 1);
    uint16_t low = (uint16_t)idx;
    uint16_t high = (low + 1 < n) ? (low + 1) : low;
    float frac = idx - (float)low;
    return (float)sorted[low] + frac * (float)(sorted[high] - sorted[low]);
}

void Compute_Latency_Stats(uint32_t *samples, uint16_t n, LatencyStats_t *out) {
    if (n == 0) return;

    // 1. Urutkan array dari terkecil ke terbesar
    qsort(samples, n, sizeof(uint32_t), compare_u32);

    out->min = samples[0];
    out->max = samples[n - 1];

    // 2. Hitung Mean (gunakan uint64_t agar tidak overflow)
    uint64_t sum = 0;
    for (uint16_t i = 0; i < n; i++) {
        sum += samples[i];
    }
    out->mean = (float)sum / (float)n;

    // 3. Hitung Standar Deviasi sampel (SD / STDEV.S)
    float var_sum = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        float diff = (float)samples[i] - out->mean;
        var_sum += diff * diff;
    }
    out->sd = (n > 1) ? sqrtf(var_sum / (float)(n - 1)) : 0.0f;

    // 4. Hitung Median, P90, dan P95
    out->median = calc_percentile(samples, n, 50.0f);
    out->p90    = calc_percentile(samples, n, 90.0f);
    out->p95    = calc_percentile(samples, n, 95.0f);
}
//Latensi=======================================================================

void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void Run_EXTI_Latency_Test(void) {
    raw_idx = 0;
    is_testing = 1;

    for (uint16_t i = 0; i < TOTAL_SAMPLES; i++) {
        t_start = DWT->CYCCNT;

        //EXTI->SWIER = (1U << EXTI_TEST_PIN_IDX);

        //heartbeat_Sequencer = true;

        //vTaskDelay(pdMS_TO_TICKS(10));
    }

    is_testing = 0;
}

