/*
 * Latensi.h
 *
 *  Created on: Dec 22, 2026
 *      Author: Tegar
 */

#ifndef SRC_LATENSI_H_
#define SRC_LATENSI_H_

#include "main.h"

#define MEASURE_SAMPLES  100

typedef struct {
    uint32_t min;
    uint32_t max;
    float    mean;
    float    median;
    float    sd;
    float    p90;
    float    p95;
} LatencyStats_t;

extern LatencyStats_t stats;

extern volatile uint32_t t_start;
extern volatile uint32_t t_end;
extern volatile uint32_t raw_idx;
extern volatile uint8_t  is_testing;

extern uint32_t samples[MEASURE_SAMPLES];

extern volatile uint16_t Backup;

int compare_u32(const void *a, const void *b);
float calc_percentile(const uint32_t *sorted, uint16_t n, float p);
void Compute_Latency_Stats(uint32_t *samples, uint16_t n, LatencyStats_t *out);
void DWT_Init(void);
void Run_EXTI_Latency_Test(void);


#endif /* SRC_LATENSI_H_ */
