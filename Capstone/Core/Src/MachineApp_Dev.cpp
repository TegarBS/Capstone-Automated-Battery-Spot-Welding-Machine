/*
 * MachineApp_Dev.cpp
 *
 *  Created on: Jul 25, 2026
 *      Author: Tegar
 */

#include "MachineApp.h"
#include "StepperMotor.h"
#include "main.h"
#include "Communication.h"
#include "GlobalData.h"
#include "UtilitasDanPerhitungan.h"
#include "Latensi.h"

#include "FungsiEEPROM.h"
#include "Monitor.h"

#define BKP_STATE_OK       0xFFFF0000U  // Sehat / pulih
#define BKP_STATE_WAITING  0x5555AAAAU  // Normal (standby, bukan error)
#define BKP_STATE_TIMEOUT  0x0000FFFFU  // Benar-benar hang (lewat batas waktu)

#define SETTLING_TIME_MS 200

void Task_Sequencer(void *pvParameters);

bool Wait_Motors_Reach_Target(bool includeZ);
void Handle_Emergency_Abort(void);
void Perform_Homing_Sequence(void);
void Perform_Auto_Weld_Cycle(void);
void Perform_Manual_Jog(void);
bool Eksekusi_Las(void);

uint32_t status_heartbeat_Sequencer;
uint32_t status_heartbeat_Komunikasi;
uint32_t status_HardFault;
uint32_t status_LinkLoss;
uint32_t status_ResetHMI;

uint32_t waktu_us;

StepperMotor motorX(STEP_X_GPIO_Port, STEP_X_Pin, DIR_X_GPIO_Port, DIR_X_Pin, &htim2);
StepperMotor motorY(STEP_Y_GPIO_Port, STEP_Y_Pin, DIR_Y_GPIO_Port, DIR_Y_Pin, &htim3);
StepperMotor motorZ(STEP_Z_GPIO_Port, STEP_Z_Pin, DIR_Z_GPIO_Port, DIR_Z_Pin, &htim4);

int32_t Find_BKP_Register_Index(RTC_HandleTypeDef *hrtc, uint32_t target_val)
{
    const uint32_t bkp_regs[5] = {
        RTC_BKP_DR0,
        RTC_BKP_DR1,
        RTC_BKP_DR2,
        RTC_BKP_DR3,
		RTC_BKP_DR4
    };

    for (uint32_t i = 0; i < 5; i++)
    {
        if (HAL_RTCEx_BKUPRead(hrtc, bkp_regs[i]) == target_val)
        {
            return (int32_t)i; // Mengembalikan 0, 1, 2, atau 3
        }
    }

    return 99; // Tidak ditemukan
}


void MachineApp_Init(void) {

	if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) {
		Backup = Find_BKP_Register_Index(&hrtc, 0x0000FFFF);
	}

	// DIAGNOSTIK PENYEBAB RESET (PRE-FLIGHT CHECK)
	// 1. Cek apakah mesin baru saja di-reset oleh Watchdog
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
	    kode_alarm_sistem = 1; // Set alarm IWDG!
	}
	// 2. Cek apakah mesin baru saja dicolok listrik (Power On Reset)
	//    (Harus dicek SEBELUM PINRST karena POR otomatis ikut men-set PINRST)
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) {
	    kode_alarm_sistem = 3;
	}
	// 3. Cek apakah terjadi Brown-Out Reset (tegangan turun di bawah ambang BOR)
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) {
	    kode_alarm_sistem = 4;
	}
	// 4. Jika bukan IWDG/POR/BOR, berarti reset murni dari tombol fisik (Pin Reset)
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
	    kode_alarm_sistem = 2;
	}
	//Hapus bendera reset di memori hardware,
	__HAL_RCC_CLEAR_RESET_FLAGS();

	// Aktifkan clock untuk PWR dan Backup Domain
	__HAL_RCC_PWR_CLK_ENABLE();
	HAL_PWR_EnableBkUpAccess();

	status_heartbeat_Sequencer = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0);
	status_heartbeat_Komunikasi = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1);
	status_HardFault = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR2);
	status_LinkLoss = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR3);
	status_ResetHMI = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR4);
	waktu_us = HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR5);

	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, BKP_STATE_WAITING);
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, BKP_STATE_WAITING);
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR2, BKP_STATE_OK);
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR3, BKP_STATE_OK);
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR4, BKP_STATE_OK);
	HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR5, 0xFFFFFFFF);


	DWT_Init();

    // Buat Semaphore & Queue
    SinyalPosisiTercapai = xSemaphoreCreateBinary();
    Sem_DataDiterima = xSemaphoreCreateBinary();
    Sem_MintaSave = xSemaphoreCreateBinary();
    Sem_WeldDone = xSemaphoreCreateBinary();
    Sem_I2C_Rx = xSemaphoreCreateBinary();

    // Buat Task RTOS
    xTaskCreate(Task_Sequencer, "Task_Seq", 512, NULL, 2, NULL);
    xTaskCreate(Task_Komunikasi, "Task_Komunikasi", 512, NULL, 2, NULL);
    xTaskCreate(Task_Monitor, "Task_Mon", 256, NULL, 1, NULL);
    xTaskCreate(Task_Storage, "Task_Storage", 256, NULL, 1, NULL);
}

void MachineApp_Loop(void) {}

void Task_Sequencer(void *pvParameters) {

	Delay_With_Watchdog(1000, heartbeat_Sequencer); // Jeda inisialisasi hardware


	//Menunggu data konfigurasi dari Task Storage
    while(!isConfigLoaded){
        vTaskDelay(pdMS_TO_TICKS(10));
        heartbeat_Sequencer = true;
    }

	HAL_GPIO_WritePin(STEP_X_GPIO_Port, STEP_X_Pin , GPIO_PIN_SET);
	HAL_GPIO_WritePin(STEP_Y_GPIO_Port, STEP_Y_Pin , GPIO_PIN_SET);
	HAL_GPIO_WritePin(STEP_Z_GPIO_Port, STEP_Z_Pin , GPIO_PIN_SET);

	// Menunggu ACK HMI, jika pop up dibuat
//	while (kode_alarm_sistem == 1){
//
//	}


    while(1) {

    	if(is_testing){
    		while(1){
    			vTaskDelay(pdMS_TO_TICKS(1));
    		}
    	}

        if (isAborted) {
            Handle_Emergency_Abort();
        }
        else if (isPerformHoming) {
            Perform_Homing_Sequence();
        }
        else if (isAutoWeldActive) {
            Perform_Auto_Weld_Cycle();
        }
        else if (isPerformManualJog) {
            Perform_Manual_Jog();
        }
        else if (isPerformWeld && !isAutoWeldActive && !isNavigating) {
    		if (!Eksekusi_Las()) {
    			isAborted = true;
    			continue;
    		}
    		isPerformWeld = false;
    		isBusy = false;
        }
		else if (isPerformPneuUp) {
			// 1. RISING EDGE
			isBusy = true;
			Silinder_Up();

			while (isPerformPneuUp) {
				vTaskDelay(pdMS_TO_TICKS(10)); // WAJIB ADA DELAY![cite: 6]
				heartbeat_Sequencer = true;
				if (isAborted) break;
			}

			// 3. FALLING EDGE
			if (!isAborted) {
				Silinder_Hold();
				isBusy = false;
			}
		}
        else if (isPerformPneuDown) {
			// 1. RISING EDGE (Eksekusi saat HMI mulai menekan)
        	isBusy = true;
			Silinder_Down();

			// 2. MENUNGGU (Tahan posisi selama flag masih TRUE)
			while (isPerformPneuDown) {
				// WAJIB pakai delay agar CPU bisa mengeksekusi Task_Komunikasi
				vTaskDelay(pdMS_TO_TICKS(10));
				heartbeat_Sequencer = true;    // Absen Watchdog IWDG

				if (isAborted) break;          // Sabuk pengaman E-Stop
			}

			// 3. FALLING EDGE (Eksekusi seketika saat HMI melepas tekanan)
			if (!isAborted) {
				Silinder_Hold();
				isBusy = false;
			}
		}

        else if (isCMDWelderON){
        	HAL_GPIO_WritePin(WELD_PIN_GPIO_Port, WELD_PIN_Pin, GPIO_PIN_SET);
        	Delay_With_Watchdog(500, heartbeat_Sequencer);
        	HAL_GPIO_WritePin(ENABLE_PIN_GPIO_Port, ENABLE_PIN_Pin, GPIO_PIN_SET);
        	Delay_With_Watchdog(2000, heartbeat_Sequencer);
        	HAL_GPIO_WritePin(WELD_PIN_GPIO_Port, WELD_PIN_Pin, GPIO_PIN_RESET);
        	isCMDWelderON = false;
        	isWelderON = true;

//            //        	Testing TS  ===================
//            if (is_testing) {
//            	isPerformWeld = true;
//            }
//
//            //        	Testing TS  ===================

        }


        else {
            // =========================================================
            // E. MODE STANDBY PURE (Menunggu Perintah)
            // =========================================================
            vTaskDelay(pdMS_TO_TICKS(50));
            heartbeat_Sequencer = true; // ABSENSI WAJIB
        }
    }
}


// ---------------------------------------------------------
// HELPER 1: Menunggu Motor Selesai Bergerak (Aman dari Watchdog & E-Stop)
// Return TRUE jika sukses sampai tujuan, FALSE jika dibatalkan (E-Stop)
// ---------------------------------------------------------
bool Wait_Motors_Reach_Target(bool includeZ = false) {
    while (motorX.isMoving() || motorY.isMoving() || (includeZ && motorZ.isMoving())) {
        xSemaphoreTake(SinyalPosisiTercapai, pdMS_TO_TICKS(20));

//    	//Testing TS  ===================
//
//			if (is_testing) {
//				t_end = DWT->CYCCNT;
//
//	//				uint32_t latency = t_end - t_start;
//	//
//	//				if (latency <= TS_MAX_VALID) {
//	//				    if (raw_idx >= WARMUP_SAMPLES && raw_idx < TOTAL_SAMPLES) {
//	//				        samples[raw_idx - WARMUP_SAMPLES] = latency;
//	//				    }
//	//				    raw_idx++;
//	//
//	//				    if (raw_idx >= TOTAL_SAMPLES) {
//	//				        is_testing = 0;
//	//				        Compute_Latency_Stats(samples, MEASURE_SAMPLES, &stats);
//	//				    }
//	//				} else {
//	//				    // Opsional: catat berapa kali lonjakan terbuang
//	//				    ts_dropped_count++;
//	//				}
//
//				if (raw_idx >= WARMUP_SAMPLES && raw_idx < TOTAL_SAMPLES) {
//					samples[raw_idx - WARMUP_SAMPLES] = t_end - t_start;
//				}
//				raw_idx++;
//
//				if (raw_idx >= TOTAL_SAMPLES) {
//					is_testing = 0;
//					Compute_Latency_Stats(samples, MEASURE_SAMPLES, &stats);
//				}
//			}
//
//    	//Testing TS  ===================
//        }

        heartbeat_Sequencer = true; // LAPOR MANDOR IWDG!
        //HAL_RTCEx_BKUPWrite(&hrtc, 0, 0xDEADBEEF);

        if (isAborted) return false; // Tembus seketika jika E-Stop ditekan
    }
    return true;
}





void Handle_Emergency_Abort(void) {
	uint32_t startTime;

	Set_Mesin_Error(403);

	isNavigating = false;

    isAutoWeldActive = false;
	isPerformHoming = false;
	isPerformManualJog = false;
	isPerformWeld = false;
	isPerformPneuUp = false;
	isPerformPneuDown = false;

	isBusy = false;
    isAborted = false;
    isMachineHomed = false;

    //WELD OFF ALL PIN
    HAL_GPIO_WritePin(WELD_PIN_GPIO_Port, WELD_PIN_Pin, GPIO_PIN_RESET);

    motorX.stop();
    motorY.stop();
    motorZ.stop();

    startTime = HAL_GetTick();

    Silinder_Up();

    while (HAL_GPIO_ReadPin(REED_TOP_GPIO_Port, REED_TOP_Pin) != REED_TOP_ON) {

	   vTaskDelay(pdMS_TO_TICKS(1));

	   if ((HAL_GetTick() - startTime) > eepromSettings.time_out_pneumatic_ms) {
		   Set_Mesin_Error(301);
		   break;
	   }

	   heartbeat_Sequencer = true;
    }
    Silinder_Hold();

//    //        	Testing TS  ===================
//    if (is_testing) {
//    	isBusy = true;
//    	isCMDWelderON = true;
//    }
//
//    //        	Testing TS  ===================


}

bool Homing_Silinder_Z(void) {
    uint32_t startTime = 0;

    Silinder_Up();
    startTime = HAL_GetTick();

    while (HAL_GPIO_ReadPin(REED_TOP_GPIO_Port, REED_TOP_Pin) != REED_TOP_ON) {

        vTaskDelay(pdMS_TO_TICKS(1));

        if ((HAL_GetTick() - startTime) > eepromSettings.time_out_pneumatic_ms) {
            return false;
        }
        heartbeat_Sequencer = true;
    }
    Silinder_Hold();

    return true;
}



void Perform_Homing_Sequence(void) {
    Update_Motor_Param_Homing_From_Settings();

   if (!Homing_Silinder_Z()) {
	   isAborted = true;
	   Set_Mesin_Error(301);
	   return;
   }

    // --- TAHAP 1: SEEK ---
    isNavigating = true;
    motorX.isHomed = false;
    motorY.isHomed = false;
    motorZ.isHomed = false;

    if (HAL_GPIO_ReadPin(LIMIT_X_GPIO_Port, LIMIT_X_Pin) == LIMIT_X_Pressed) motorX.stop();
    else motorX.setTargetPulse(-999999);

    if (HAL_GPIO_ReadPin(LIMIT_Y_GPIO_Port, LIMIT_Y_Pin) == LIMIT_Y_Pressed) motorY.stop();
    else motorY.setTargetPulse(-999999);

    if (HAL_GPIO_ReadPin(LIMIT_Z_GPIO_Port, LIMIT_Z_Pin) == LIMIT_Z_Pressed) motorZ.stop();
    else motorZ.setTargetPulse(-999999);

//	Run_EXTI_Latency_Test();
//	Compute_Latency_Stats(exti_samples, 100, &exti_stats);

    if (!Wait_Motors_Reach_Target(true)) return;

    motorX.resetPosition();
    motorY.resetPosition();
    motorZ.resetPosition();

    // --- TAHAP 2: PULL-OFF ---
    ignoreLimitSwitch = true;
    motorX.setTargetPulse(Convert_mm_to_PulseX(eepromSettings.homingTravelAfterLimitX));
    motorY.setTargetPulse(Convert_mm_to_PulseY(eepromSettings.homingTravelAfterLimitY));
    motorZ.setTargetPulse(Convert_mm_to_PulseZ(eepromSettings.homingTravelAfterLimitZ));

    if (!Wait_Motors_Reach_Target(true)) return;

    ignoreLimitSwitch = false;

    // --- TAHAP 3: ZERO ABSOLUT ---
    motorX.resetPosition();
    motorY.resetPosition();
    motorZ.resetPosition();
    Update_Motor_Param_From_Settings();

    isMachineHomed = true;

    isPerformHoming = false;
    isBusy = false;
}

void Perform_Auto_Weld_Cycle(void) {

	isErrorSave = true;
	errorCode = 100;

    if (!isMachineHomed) {
        isPerformHoming = true; return;
    }

    errorCode = 101;

	if (isFirstWeldCycle) {

		isBusy = true;

		if(HAL_GPIO_ReadPin(REED_TOP_GPIO_Port, REED_TOP_Pin) != REED_TOP_ON){
		   if (!Homing_Silinder_Z()) {
			   isAborted = true;
			   Set_Mesin_Error(301);
			   return;
		   }
		}

		if (configLas.startKolom > configLas.totalKolom || configLas.startBaris > configLas.totalBaris) {
			indexKolomAktual = 0;
			indexBarisAktual = 0;
			Set_Mesin_Error(501);
		} else {
			indexKolomAktual = configLas.startKolom;
			indexBarisAktual = configLas.startBaris;
		}

		if((configLas.totalKolom * configLas.pitchX) > eepromSettings.maxTravelX || (configLas.totalBaris * configLas.pitchY) > eepromSettings.maxTravelY){
			Set_Mesin_Error(502);
			isAutoWeldActive = false;   // 2. Batalkan mode Auto
			isAborted = true;
		}

		isFirstWeldCycle = false;
		errorCode = 102;
	}

    if (indexBarisAktual >= configLas.totalBaris) {
        isAutoWeldActive = false;
        isBusy = false;
        isSaveOdo = true;
        errorCode = 109;
        return;
    }

    while (isPaused && !isAborted) {
        heartbeat_Sequencer = true;
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (isAborted) return;

    Koordinat_t center = Calculate_Battery_Center_mm();

    errorCode = 103;

    // MINI-LOOP
    for (uint16_t i = 0; i < eepromSettings.weldCount; i++) {
        float offsetY_mm = 0.0f;
        if (eepromSettings.weldCount > 1) {
            float spacing = (float)eepromSettings.spotSpacing_x10 / 10.0f;
            offsetY_mm = -(spacing * (eepromSettings.weldCount - 1) / 2.0f) + (i * spacing);
        }

        isNavigating = true;
        motorX.setTargetPulse(Convert_mm_to_PulseX(center.x));
        motorY.setTargetPulse(Convert_mm_to_PulseY(center.y + offsetY_mm));

        if (!Wait_Motors_Reach_Target()) return; // Gagal / Batal
        errorCode = 104;

        isNavigating = false;

        Delay_With_Watchdog(200, heartbeat_Sequencer);

        mesinOdo.totalJarakXmm+=center.x;
        mesinOdo.totalJarakYmm+=center.y + offsetY_mm;

        isPerformWeld = true;

		if (!Eksekusi_Las()) {
			// TERJADI ERROR PNEUMATIK!
			isAborted = true;
			return;
		}

        mesinOdo.totalTitikLas++;

        //Delay_With_Watchdog(500, heartbeat_Sequencer);

        isPerformWeld = false;
    }

	// 5. UPDATE INDEX BATERAI SELANJUTNYA (ZIG-ZAG FISIK)
	if (indexBarisAktual % 2 == 0) {
		// ---------------------------------------------------
		// BARIS GENAP (0, 2, 4...): Mesin bergerak Kiri -> Kanan
		// ---------------------------------------------------
		if (indexKolomAktual < configLas.totalKolom - 1) {
			indexKolomAktual++; // Lanjut bergeser ke kanan
		} else {
			// Sudah mentok di ujung KANAN
			indexBarisAktual++; // Pindah baris (turun ke sumbu Y)
			// PENTING: indexKolomAktual TIDAK di-nol-kan. Ia tetap di ujung kanan!
		}

	} else {
		// ---------------------------------------------------
		// BARIS GANJIL (1, 3, 5...): Mesin bergerak Kanan -> Kiri
		// ---------------------------------------------------
		if (indexKolomAktual > 0) {
			indexKolomAktual--; // Lanjut bergeser ke kiri (Mundur)
		} else {
			// Sudah mentok di ujung KIRI
			indexBarisAktual++; // Pindah baris (turun ke sumbu Y)
			// PENTING: indexKolomAktual sudah bernilai 0 (ujung kiri). Biarkan saja!
		}

	}

	isPerformWeld = false;
}

void Perform_Manual_Jog(void) {
	int16_t jogManX_mm = (int16_t)Holding_Registers[6];
	int16_t jogManY_mm = (int16_t)Holding_Registers[8];
	int16_t jogManZ_mm = (int16_t)Holding_Registers[10];

	float jogManX_mm_float = jogManX_mm / 10.0f;
	float jogManY_mm_float = jogManY_mm / 10.0f;
	float jogManZ_mm_float = jogManZ_mm / 10.0f;

	int32_t targetAbsX = motorX.getCurrentPositionPulse() + Convert_mm_to_PulseX(jogManX_mm_float);
	int32_t targetAbsY = motorY.getCurrentPositionPulse() + Convert_mm_to_PulseY(jogManY_mm_float);
	int32_t targetAbsZ = motorZ.getCurrentPositionPulse() + Convert_mm_to_PulseZ(jogManZ_mm_float);

	if(targetAbsX > Convert_mm_to_PulseX(eepromSettings.maxTravelX)) Set_Mesin_Error(206);
	if(targetAbsY > Convert_mm_to_PulseY(eepromSettings.maxTravelY)) Set_Mesin_Error(207);
	if(targetAbsZ > Convert_mm_to_PulseZ(eepromSettings.maxTravelZ)) Set_Mesin_Error(208);

    isNavigating = true;
    motorX.setTargetPulse(targetAbsX);
    motorY.setTargetPulse(targetAbsY);
    motorZ.setTargetPulse(targetAbsZ);

    if (!Wait_Motors_Reach_Target(true)) return;

    isNavigating = false;
    isPerformManualJog = false;
    isBusy = false;

    // Reset Register
    Holding_Registers[6] = 0;
	Holding_Registers[8] = 0;
	Holding_Registers[10] = 0;
}

bool Eksekusi_Las(void) {
	if (!isWelderON){
		Set_Mesin_Error(304);
		return false;
	}

	errorCode = 300;
//	uint32_t startTime;

//    Silinder_Down();
//
//    startTime = HAL_GetTick();
//
//    if (isAborted) return false;
//
//
//    // MENUNGGU REED SWITCH BAWAH TERSENTUH
//
//    while (HAL_GPIO_ReadPin(REED_BOTTOM_GPIO_Port, REED_BOTTOM_Pin) != REED_BOTTOM_ON) {
//
//        vTaskDelay(pdMS_TO_TICKS(1));
//
//        // Pengecekan Timeout (Jika macet lebih dari 2 detik)
//        if ((HAL_GetTick() - startTime) > eepromSettings.time_out_pneumatic_ms) {
//
//            //Silinder_Up();// Paksa naikkan silinder
//            Set_Mesin_Error(302);
//            return false;
//        }
//
//
//        heartbeat_Sequencer = true;
//        errorCode = 301;
//    }

    if (isAborted) return false;

    Delay_With_Watchdog(SETTLING_TIME_MS,heartbeat_Sequencer);

    // PERFORM LAS (PENGGANTI PEDAL)
    if (isAborted) return false;

    uint32_t main_weld_us = (uint32_t)eepromSettings.main_pulse_weld_time * 1000;

    if (main_weld_us > 0) {
		// Kuras isi Semaphore lagi
		xSemaphoreTake(Sem_WeldDone, 0);

		__HAL_TIM_SET_AUTORELOAD(&htim5, main_weld_us);
		__HAL_TIM_SET_COUNTER(&htim5, 0);
		HAL_GPIO_WritePin(WELD_PIN_GPIO_Port, WELD_PIN_Pin, GPIO_PIN_SET);
		HAL_TIM_Base_Start_IT(&htim5);

		heartbeat_Sequencer = true;

		if (xSemaphoreTake(Sem_WeldDone, pdMS_TO_TICKS((main_weld_us / 1000) + 100)) == pdTRUE) {
			// Normal
			heartbeat_Sequencer = true;
		} else {
			// FATAL ERROR

//	        // Testing ========================================================
//
//	    	if (is_testing) {
//	    		t_start = DWT->CYCCNT;
//	    	}
//
//	    	// Testing =========================================================





			heartbeat_Sequencer = true;
			HAL_GPIO_WritePin(WELD_PIN_GPIO_Port, WELD_PIN_Pin, GPIO_PIN_RESET);
			HAL_GPIO_WritePin(ENABLE_PIN_GPIO_Port, ENABLE_PIN_Pin, GPIO_PIN_RESET);
			HAL_TIM_Base_Stop_IT(&htim5);


//			//Testing TS  ===================
//
//						    	if (is_testing) {
//						    		t_end = DWT->CYCCNT;
//
//						    //				uint32_t latency = t_end - t_start;
//						    //
//						    //				if (latency <= TS_MAX_VALID) {
//						    //				    if (raw_idx >= WARMUP_SAMPLES && raw_idx < TOTAL_SAMPLES) {
//						    //				        samples[raw_idx - WARMUP_SAMPLES] = latency;
//						    //				    }
//						    //				    raw_idx++;
//						    //
//						    //				    if (raw_idx >= TOTAL_SAMPLES) {
//						    //				        is_testing = 0;
//						    //				        Compute_Latency_Stats(samples, MEASURE_SAMPLES, &stats);
//						    //				    }
//						    //				} else {
//						    //				    // Opsional: catat berapa kali lonjakan terbuang
//						    //				    ts_dropped_count++;
//						    //				}
//
//						    		if (raw_idx < SAMPLE_R2) {
//						    			samples_R2[raw_idx] = t_end - t_start;
//						    			sample_decimal[raw_idx] = (t_end - t_start)/84000.0f;
//						    			Input_Registers[10+raw_idx] = ((sample_decimal[raw_idx]))* 1000;
//						    			status_WELD[raw_idx] = (GPIOB->ODR >> 6) & 1;
//						    			status_ENABLE[raw_idx] = (GPIOB->ODR >> 5) & 1;
//						    		}
//						    		raw_idx++;
//
//						    		if (raw_idx >= SAMPLE_R2) {
//						    			is_testing = 0;
//						    			Compute_Latency_Stats(samples_R2, SAMPLE_R2, &stats);
//						    		}
//						    	}
//
//						    //        	vTaskDelay(pdMS_TO_TICKS(1));
//
//						    //        	Testing TS  ===================


			Set_Mesin_Error(303);
			isWelderON = false;
			return false;
		}
    }

    Delay_With_Watchdog(SETTLING_TIME_MS/2,heartbeat_Sequencer);

    errorCode = 302;

//    // SILINDER NAIK
//    Silinder_Up();
//    startTime = HAL_GetTick();
//
//    // MENUNGGU REED SWITCH ATAS TERSENTUH (POSISI AMAN)
//
//    while (HAL_GPIO_ReadPin(REED_TOP_GPIO_Port, REED_TOP_Pin) != REED_TOP_ON) {
//
//        vTaskDelay(pdMS_TO_TICKS(1));
//
//        if ((HAL_GetTick() - startTime) > eepromSettings.time_out_pneumatic_ms) {
//        	Set_Mesin_Error(301);
//            return false; // Berhenti dan lapor error
//        }
//
//        heartbeat_Sequencer = true;
//    }

    Silinder_Hold();

    errorCode = 303;

    // Jika sampai di sini, siklus selesai dengan sempurna!
    return true;
}
