/*
 * Monitor.cpp
 *
 *  Created on: Aug 4, 2026
 *      Author: Tegar
 */

#include "Monitor.h"
#include "GlobalData.h"

#include "Latensi.h"

/**
 * Task monitoring lokasi real-time
 * Blinking LED untuk monitor kondisi STM32
 *
 */

uint32_t lastTick = 0;

bool heartbeat_Sequencer_before = false;
bool heartbeat_Komunikasi_before = false;

#define BKP_STATE_OK       0xFFFF0000U  // Sehat / pulih
#define BKP_STATE_WAITING  0x5555AAAAU  // Normal (standby, bukan error)
#define BKP_STATE_TIMEOUT  0x0000FFFFU  // Benar-benar hang (lewat batas waktu)

// Sesuaikan dengan waktu kerja terlama task Anda (misal task paling lambat 150 ms -> isi 500 ms).
// Pastikan juga IWDG hardware timeout lebih besar dari periode loop Task_Monitor (50 ms) + margin.
#define SOFT_TIMEOUT_MS    500U

void Task_Monitor(void *pvParameters) {
	for (uint32_t t = 0; t < 200; t += 10) {
		vTaskDelay(pdMS_TO_TICKS(10));
		HAL_IWDG_Refresh(&hiwdg);
	}

	uint32_t counter_led = 0;
	uint32_t lastTick_Seq = HAL_GetTick();
	uint32_t lastTick_Kom = HAL_GetTick();
	bool err_Seq_logged = false;
	bool err_Kom_logged = false;

	while (1) {
		uint32_t now = HAL_GetTick();

		// --- 1. Pantau Sequencer (DR0) ---
		if (heartbeat_Sequencer) {
			heartbeat_Sequencer = false;
			lastTick_Seq = now;

			if (err_Seq_logged) { // Pulih sebelum IWDG sempat reset
				err_Seq_logged = false;
				HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, BKP_STATE_OK);
			}
		} else if (!err_Seq_logged && (now - lastTick_Seq) >= SOFT_TIMEOUT_MS) {
			err_Seq_logged = true;
			HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, BKP_STATE_TIMEOUT);
		}

		// --- 2. Pantau Komunikasi (DR1) ---
		if (heartbeat_Komunikasi) {
			heartbeat_Komunikasi = false;
			lastTick_Kom = now;

			if (err_Kom_logged) { // Pulih sebelum IWDG sempat reset
				err_Kom_logged = false;
				HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, BKP_STATE_OK);
			}
		} else if (!err_Kom_logged && (now - lastTick_Kom) >= SOFT_TIMEOUT_MS) {
			err_Kom_logged = true;
			HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, BKP_STATE_TIMEOUT);
		}

		// --- 3. Refresh Watchdog hanya jika KEDUA task masih dalam batas sehat ---
		if ((now - lastTick_Seq) < SOFT_TIMEOUT_MS &&
			(now - lastTick_Kom) < SOFT_TIMEOUT_MS) {

			HAL_IWDG_Refresh(&hiwdg);

			counter_led++;
			if (counter_led >= 10) {
				HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
				counter_led = 0;
			}
		}

    	// TAMBAHAN 3: blok di atas belum dieksekusi selama 100 ms
//    	if ((HAL_GetTick() - lastTick) >= 100) {
//    		isErrorSave = true;
//    	}

        // --- 1. UPDATE REGISTER MODBUS (MONITORING POSISI) ---
		int32_t currentX_pulse = motorX.getCurrentPositionPulse();
		int32_t currentY_pulse = motorY.getCurrentPositionPulse();
		int32_t currentZ_pulse = motorZ.getCurrentPositionPulse();

		int32_t currentX_mm = (eepromSettings.stepsPerMmX == 0) ? 0 : ((currentX_pulse * 100) / eepromSettings.stepsPerMmX);
		int32_t currentY_mm = (eepromSettings.stepsPerMmY == 0) ? 0 : ((currentY_pulse * 100) / eepromSettings.stepsPerMmY);
		int32_t currentZ_mm = (eepromSettings.stepsPerMmZ == 0) ? 0 : ((currentZ_pulse * 100) / eepromSettings.stepsPerMmZ);

		// Pecah 32-bit (int32_t) menjadi 2 bagian 16-bit untuk Input Register Modbus
		Input_Registers[0] = currentX_mm & 0xFFFF;
		Input_Registers[1] = (currentX_mm >> 16) & 0xFFFF;
		Input_Registers[2] = currentY_mm & 0xFFFF;
		Input_Registers[3] = (currentY_mm >> 16) & 0xFFFF;
		Input_Registers[4] = currentZ_mm & 0xFFFF;
		Input_Registers[5] = (currentZ_mm >> 16) & 0xFFFF;

		Input_Registers[7] = indexKolomAktual + 1;
		Input_Registers[8] = indexBarisAktual + 1;

		Input_Registers[9] = Backup;

		// Alert ke HMI
		Holding_Registers[12] = kode_alarm_sistem;

		Holding_Registers[70] = mesinOdo.totalTitikLas & 0xFFFF;
		Holding_Registers[71] = (mesinOdo.totalTitikLas >> 16) & 0xFFFF;
		Holding_Registers[72] = mesinOdo.totalJarakXmm & 0xFFFF;
		Holding_Registers[73] = (mesinOdo.totalJarakXmm >> 16) & 0xFFFF;
		Holding_Registers[74] = mesinOdo.totalJarakYmm & 0xFFFF;
		Holding_Registers[75] = (mesinOdo.totalJarakYmm >> 16) & 0xFFFF;

        // Tidurkan task selama 50 milidetik
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}


