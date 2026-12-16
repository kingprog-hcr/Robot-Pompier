//-- Include -------------------------------------------------
#include "app_fsm.h"
#include "tft_ili9341/stm32g4_ili9341.h"
#include "flame_sensor.h"
#include "stdint.h"
#include "config.h"
#include "stm32g4_hcsr04.h"
#include "stm32g4_uart.h"
#include "stm32g4_utils.h"
#include "stm32g4_gpio.h"
#include "stm32g4_mpu6050.h"
#include <stdio.h>
#include "motor.h"

//-- Define --------------------------------------------------
#define BUFFER_RX_SIZE		10
#define TICK_PERIOD_MS		1
#define OBSTACLE_DISTANCE	200
#define ULTRASONIC_PERIOD_MS	60

//-- Enum ----------------------------------------------------
typedef enum
{
	ST_INIT = 0,
	ST_MANUAL,
	ST_AUTO_PATROL,
	ST_NB
} e_State;

//-- Variables globales privées ------------------------------
static e_State e_current_state        = ST_INIT;
static e_State e_previous_state 	  = ST_INIT;
static uint32_t u32_timer_ms          = 0;
static uint32_t last_ultrasonic_tick  = 0;
static uint8_t id_ultrason            = 0;
static uint16_t distance_mm           = 0;
static uint16_t flame_value = FLAME_THRESHOLD_ADC + 1;


static MPU6050_t config_mpu;                    // Structure de configuration et de stockage des données de l'IMU MPU6050
static MPU6050_Result_t status;            // Variable de retour pour stocker le code d'erreur de l'initialisation IMU

//-- Prototypes locaux ---------------------------------------
static void Robot_Init(void);

//------------------------------------------------------------
//
// Robot_Init : Initialisation des capteurs et actionneurs
//
//------------------------------------------------------------
static void Robot_Init(void)
{
	printf(" INIT \n");
	FLameSensor_Init();
	Motors_Init();

	// Pin du buzzer
	BSP_GPIO_pin_config(BUZZER_PORT, BUZZER_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH, GPIO_NO_AF);

	// Pin de la pompe a eau
	BSP_GPIO_pin_config(PUMP_GPIO_PORT, PUMP_GPIO_PIN, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH, GPIO_NO_AF);

	/*
	 * Ajout du capteur ultrason avec les broches :
	 * - Trigger : PA0  (GPIOA, GPIO_PIN_0)
	 * - Echo    : PA11 (GPIOA, GPIO_PIN_11)
	 */
	if (BSP_HCSR04_add(&id_ultrason, GPIOA, GPIO_PIN_0, GPIOA, GPIO_PIN_11) == HAL_OK)
	{
		printf("[SUCCESS] Capteur ultrason ajoute (Trig:PA0, Echo:PA11) - ID : %d\n", id_ultrason);
	}
	else
	{
		printf("[ERROR] Impossible d'ajouter le capteur ultrason.\n");
	}

	// Initialisation de l'IMU (MPU6050) en I2C
	    status = MPU6050_Init(&config_mpu, NULL, 0, MPU6050_Device_0, MPU6050_Accelerometer_8G, MPU6050_Gyroscope_2000s);
	    if (status == MPU6050_Result_Ok) {
	        printf("[DRONE] IMU Initialisée.\n");
	    }
}

//------------------------------------------------------------

// APP_FSM : Main Finite State Machine

//------------------------------------------------------------
void App_FSM(void)
{
	uint8_t command = 0;
	uint16_t current_distance_mm = 0;
	static bool pump_active = false;
	bool entrance = (e_current_state != e_previous_state);


	// Increment time by 1 ms because the function App_FSM is called every 1 ms
	u32_timer_ms += (uint32_t)TICK_PERIOD_MS;

	// Tâches asynchrones de gestion du capteur ultrason
	BSP_HCSR04_process_main();
	if (BSP_HCSR04_get_value(id_ultrason, &current_distance_mm) == HAL_OK)
	{
		distance_mm = current_distance_mm;
	}

	flame_value = FlameSensor_Read();

	if (BSP_UART_data_ready(UART1_ID))
	{
		command = BSP_UART_getc(UART1_ID);

	}
	// State machine
	switch (e_current_state)
	{
		//-- Init ----------------------------------
		case ST_INIT :
			Robot_Init();
			u32_timer_ms = 0;
			e_current_state = ST_MANUAL;
			break;

		//-- Manual control via Bluetooth ----------
		case ST_MANUAL :

				switch (command)
				{
					case 'A':
						// Avancer
						Motors_SetSpeed(0, 300);
						Motors_SetSpeed(1, 300);
						printf("Avancer \n");
						break;

					case 'R':
						// Reculer
						Motors_SetSpeed(0, -300);
						Motors_SetSpeed(1, -300);
						printf("Reculer \n");
						break;

					case 'S':
						// Arrêt
						Motors_SetSpeed(0, 0);
						Motors_SetSpeed(1, 0);
						printf("Arret \n");
						break;

					case 'D':
						// Droite
						Motors_SetSpeed(0, 300);
						Motors_SetSpeed(1, -300);
						printf("Droite \n");
						break;

					case 'G':
						// Gauche
						Motors_SetSpeed(0, -300);
						Motors_SetSpeed(1, 300);
						printf("Gauche \n");
						break;

					case 'P':
						if (!pump_active){
						// activation manuelle de la pompe a eau:
						HAL_GPIO_WritePin(PUMP_GPIO_PORT, PUMP_GPIO_PIN, SET);
						HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, SET);
						pump_active = 1;

						}
						else{

							HAL_GPIO_WritePin(PUMP_GPIO_PORT, PUMP_GPIO_PIN, RESET);
							HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, RESET);
							pump_active = 0;

						}
						break;

					case 'U':
						e_current_state = ST_AUTO_PATROL;
						break;
					default:
						break;
				}

			break;

		case ST_AUTO_PATROL:
			break;

		//-- Default state : normally never reached ---------
		default :
			Motors_SetSpeed(0, 0);
			Motors_SetSpeed(1, 0);
			e_current_state = ST_INIT;
			break;
	}

	if (HAL_GetTick() - last_ultrasonic_tick >= ULTRASONIC_PERIOD_MS)
	{
		BSP_HCSR04_run_measure(id_ultrason);
		last_ultrasonic_tick = HAL_GetTick();
	}
	e_previous_state = e_current_state;

}
