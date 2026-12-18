//-- Include -------------------------------------------------
#include "app_fsm.h"
#include "flame_sensor.h"
#include <stdint.h>
#include "config.h"
#include "stm32g4_hcsr04.h"
#include "stm32g4_uart.h"
#include "stm32g4_utils.h"
#include "stm32g4_gpio.h"
#include "stm32g4_mpu6050.h"
#include <stdio.h>
#include <math.h>
#include "motor.h"

//-- Define --------------------------------------------------
#define BUFFER_RX_SIZE          10
#define TICK_PERIOD_MS          1
#define OBSTACLE_DISTANCE       200
#define ULTRASONIC_PERIOD_MS    60
#define REVERSE_DURATION_MS     1000
#define GYRO_CALIB_SAMPLES      100
#define GYRO_CALIB_DELAY_MS     5
#define GYRO_DEADBAND_RAW       15.0f   // Seuil anti-bruit en LSB à l'arrêt (~0,9 °/s en plage 2000 °/s)
#define MANUAL_TURN_SPEED       300
#define AUTO_PATROL_SPEED       250
#define AUTO_REVERSE_SPEED      -300
#define TARGET_TURN_90_DEG      90.0f
#define MANUAL_ALARM_BUZZER_MS  500

//-- Enum ----------------------------------------------------
typedef enum
{
	ST_INIT = 0,
	ST_MANUAL,
	ST_AUTO_PATROL,
	ST_AUTO_REVERSE,
	ST_AUTO_TURN,
	ST_NB
} e_State;

//-- Variables globales privées ------------------------------
static e_State e_current_state        = ST_INIT;
static e_State e_previous_state       = ST_INIT;
static uint32_t u32_timer_ms          = 0;

static uint32_t last_ultrasonic_tick  = 0;
static uint8_t id_ultrason            = 0;
static uint16_t distance_mm           = 0;

static bool obstacle_detected         = false;
static uint32_t last_obstacle_tick    = 0;

static bool manual_moving_forward = false;
static uint16_t buzzer_timer_ms   = 0;

static uint16_t flame_value           = FLAME_THRESHOLD_ADC + 1;

static MPU6050_t config_mpu;          // Structure de configuration et de mesures de l'IMU MPU6050
static MPU6050_Result_t status;       // Code retour de l'initialisation MPU6050
static float gyro_z_offset_raw        = 0.0f; // Biais moyen mesuré à l'arrêt sur l'axe Z (en LSB)

static bool pump_active               = false;
static bool rotation_active           = false;
static float integrated_angle_deg     = 0.0f;
static uint32_t last_gyro_tick        = 0;

//-- Prototypes locaux ---------------------------------------
static void Robot_Init(void);
static void Calibrate_Gyro_Z(void);
static float Filter_Gyro_Z_Dps(int16_t raw_gyro_z);
static void Update_Gyro_Rotation(float gyro_z_dps, float target_angle_deg);
static void Stop_Actuators(void);
static void Start_Auto_Turn_90(void);

//------------------------------------------------------------
//
// Stop_Actuators : Coupe moteurs, buzzer, pompe et rotation IMU
//
//------------------------------------------------------------
static void Stop_Actuators(void)
{
	manual_moving_forward = false;
	Motors_SetSpeed(0, 0);
	Motors_SetSpeed(1, 0);
	HAL_GPIO_WritePin(PUMP_GPIO_PORT, PUMP_GPIO_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
	pump_active = false;
	obstacle_detected = false;
	rotation_active = false;
	integrated_angle_deg = 0.0f;
	buzzer_timer_ms = 0;
}

//------------------------------------------------------------
//
// Start_Auto_Turn_90 : Démarre un quart de tour IMU en mode auto
//
//------------------------------------------------------------
static void Start_Auto_Turn_90(void)
{
	integrated_angle_deg = 0.0f;
	last_gyro_tick = HAL_GetTick();
	rotation_active = true;
	Motors_SetSpeed(0, -MANUAL_TURN_SPEED);
	Motors_SetSpeed(1, MANUAL_TURN_SPEED);
}

//------------------------------------------------------------
//
// Calibrate_Gyro_Z : Mesure l'offset statique du gyroscope Z à l'arrêt
//
//------------------------------------------------------------
static void Calibrate_Gyro_Z(void)
{
	int32_t sum_z = 0;

	// Le robot doit rester parfaitement immobile pendant cette calibration
	for (uint16_t i = 0; i < GYRO_CALIB_SAMPLES; i++)
	{
		MPU6050_ReadGyroscope(&config_mpu);
		sum_z += (int32_t)config_mpu.Gyroscope_Z;
		HAL_Delay(GYRO_CALIB_DELAY_MS);
	}

	gyro_z_offset_raw = (float)sum_z / (float)GYRO_CALIB_SAMPLES;
	printf("[MPU6050] Offset Gyro Z calibré : %.2f LSB\n", gyro_z_offset_raw);
}

//------------------------------------------------------------
//
// Filter_Gyro_Z_Dps : Retire l'offset, applique la zone morte et convertit en °/s
//
//------------------------------------------------------------
static float Filter_Gyro_Z_Dps(int16_t raw_gyro_z)
{
	// 1. Retrait du biais statique mesuré à l'arrêt
	float corrected_raw = (float)raw_gyro_z - gyro_z_offset_raw;

	// 2. Zone morte pour éviter d'intégrer le bruit résiduel à l'arrêt
	if (fabsf(corrected_raw) < GYRO_DEADBAND_RAW)
	{
		corrected_raw = 0.0f;
	}

	// 3. Conversion des LSB en degrés par seconde (°/s)
	return corrected_raw * config_mpu.Gyro_Mult;
}

//------------------------------------------------------------
//
// Update_Gyro_Rotation : Intègre l'angle et arrête la rotation à la cible
//
//------------------------------------------------------------
static void Update_Gyro_Rotation(float gyro_z_dps, float target_angle_deg)
{
	if (!rotation_active)
	{
		return;
	}

	uint32_t now_tick = HAL_GetTick();
	float dt_sec = (float)(now_tick - last_gyro_tick) / 1000.0f;
	last_gyro_tick = now_tick;

	// Intégration numérique : angle (deg) += vitesse angulaire (deg/s) * dt (s)
	integrated_angle_deg += gyro_z_dps * dt_sec;

	// Arrêt dès que l'amplitude parcourue atteint l'angle cible
	if (fabsf(integrated_angle_deg) >= target_angle_deg)
	{
		Motors_SetSpeed(0, 0);
		Motors_SetSpeed(1, 0);
		rotation_active = false;
		integrated_angle_deg = 0.0f;
		printf("Rotation %.0f deg terminee\n", target_angle_deg);
	}
}


static void Stop_Forwarding(void){
	Motors_SetSpeed(0, 0);
	Motors_SetSpeed(1, 0);
	manual_moving_forward = false;
	buzzer_timer_ms = MANUAL_ALARM_BUZZER_MS;
	printf("Obstacle devant (%u mm) : avance bloquee\n", distance_mm);
}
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
	if (status == MPU6050_Result_Ok)
	{
		printf("[MPU6050] IMU Initialisée.\n");
		Calibrate_Gyro_Z();
	}
	else
	{
		printf("[MPU6050] Erreur init IMU (%d).\n", status);
	}
}

//------------------------------------------------------------
//
// APP_FSM : Main Finite State Machine
//
//------------------------------------------------------------
void App_FSM(void)
{
	uint8_t command = 0;
	uint16_t current_distance_mm = 0;

	bool entrance = (e_current_state != e_previous_state);

	// Incrément du timer logiciel (appel attendu toutes les 1 ms)
	u32_timer_ms += (uint32_t)TICK_PERIOD_MS;

	// Décrémente le timer du bip d'alerte toutes les 1 ms
	if (buzzer_timer_ms > 0)
	{
	    buzzer_timer_ms--;
	}

	// Le buzzer sonne si la pompe manuelle est active OU si un bip d'alerte est en cours
	if (pump_active || (buzzer_timer_ms > 0))
	{
	    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);
	}
	else if (e_current_state != ST_AUTO_REVERSE)
	{
	    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
	}

	// Tâches asynchrones de gestion du capteur ultrason
	BSP_HCSR04_process_main();
	if (BSP_HCSR04_get_value(id_ultrason, &current_distance_mm) == HAL_OK)
	{
		distance_mm = current_distance_mm;
	}

	// Lecture continue du capteur de flamme
	flame_value = FlameSensor_Read();

	// Lecture non bloquante d'une nouvelle commande Bluetooth sur UART1
	if (BSP_UART_data_ready(UART1_ID))
	{
		command = BSP_UART_getc(UART1_ID);
	}

	// Lecture continue du gyroscope MPU6050 et conversion en °/s
	MPU6050_ReadGyroscope(&config_mpu);
	float gyro_z_dps = Filter_Gyro_Z_Dps(config_mpu.Gyroscope_Z);

	// Machine à états principale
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
			if (entrance)
			{
				Stop_Actuators();
			}

			switch (command)
			{
				case 'A':
					if (distance_mm > 0 && distance_mm < OBSTACLE_DISTANCE)
					{
					Stop_Forwarding();
					}
					else
					 {
						rotation_active = false;
						integrated_angle_deg = 0.0f;
					    manual_moving_forward = true;
					    Motors_SetSpeed(0, 300);
					    Motors_SetSpeed(1, 300);
					    printf("Avancer \n");
					}
					break;

				case 'R':
					manual_moving_forward = false;
					rotation_active = false;
					integrated_angle_deg = 0.0f;
					Motors_SetSpeed(0, -300);
					Motors_SetSpeed(1, -300);
					printf("Reculer \n");
					break;

				case 'S':

					Stop_Actuators();
					printf("Arret \n");
					break;

				case 'D':
					manual_moving_forward = false;
					integrated_angle_deg = 0.0f;
					last_gyro_tick = HAL_GetTick();
					rotation_active = true;
					Motors_SetSpeed(0, MANUAL_TURN_SPEED);
					Motors_SetSpeed(1, -MANUAL_TURN_SPEED);
					printf("Droite (90 deg)\n");
					break;

				case 'G':
					manual_moving_forward = false;
					integrated_angle_deg = 0.0f;
					last_gyro_tick = HAL_GetTick();
					rotation_active = true;
					Motors_SetSpeed(0, -MANUAL_TURN_SPEED);
					Motors_SetSpeed(1, MANUAL_TURN_SPEED);
					printf("Gauche (90 deg)\n");
					break;

				case 'P':
					pump_active = !pump_active;
					HAL_GPIO_WritePin(PUMP_GPIO_PORT, PUMP_GPIO_PIN, pump_active ? GPIO_PIN_SET : GPIO_PIN_RESET);
					break;

				case 'U':
					Stop_Actuators();
					e_current_state = ST_AUTO_PATROL;
					break;

				default:
					break;
			}
			if (manual_moving_forward && distance_mm > 0 && distance_mm < OBSTACLE_DISTANCE)
			    {
					Stop_Forwarding();
			    }
			Update_Gyro_Rotation(gyro_z_dps, TARGET_TURN_90_DEG);
			break;

		//-- Auto patrol ---------------------------
		case ST_AUTO_PATROL :
			if (entrance)
			{
				obstacle_detected = false;
				rotation_active = false;
				integrated_angle_deg = 0.0f;
			}

			if (command == 'S' || command == 'M')
			{
				Stop_Actuators();
				e_current_state = ST_MANUAL;
				break;
			}

			if (distance_mm > 0 && distance_mm < OBSTACLE_DISTANCE)
			{
				obstacle_detected = true;
				e_current_state = ST_AUTO_REVERSE;
			}
			else
			{
				Motors_SetSpeed(0, AUTO_PATROL_SPEED);
				Motors_SetSpeed(1, AUTO_PATROL_SPEED);
			}
			break;

		//-- Auto reverse before turning -----------
		case ST_AUTO_REVERSE :
			if (entrance)
			{
				last_obstacle_tick = HAL_GetTick();
				obstacle_detected = true;
			}

			if (command == 'S' || command == 'M')
			{
				Stop_Actuators();
				e_current_state = ST_MANUAL;
				break;
			}

			Motors_SetSpeed(0, AUTO_REVERSE_SPEED);
			Motors_SetSpeed(1, AUTO_REVERSE_SPEED);
			HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_SET);

			if (HAL_GetTick() - last_obstacle_tick >= REVERSE_DURATION_MS)
			{
				HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
				obstacle_detected = false;
				Start_Auto_Turn_90();
				e_current_state = ST_AUTO_TURN;
			}
			break;

		//-- Auto turn via IMU ---------------------
		case ST_AUTO_TURN :
			if (entrance && !rotation_active)
			{
				Start_Auto_Turn_90();
			}

			if (command == 'S' || command == 'M')
			{
				Stop_Actuators();
				e_current_state = ST_MANUAL;
				break;
			}

			Update_Gyro_Rotation(gyro_z_dps, TARGET_TURN_90_DEG);
			if (!rotation_active)
			{
				e_current_state = ST_AUTO_PATROL;
			}
			break;

		//-- Default state : normally never reached ---------
		default :
			Stop_Actuators();
			e_current_state = ST_INIT;
			break;
	}

	// Déclenchement périodique de la mesure ultrason
	if (HAL_GetTick() - last_ultrasonic_tick >= ULTRASONIC_PERIOD_MS)
	{
		BSP_HCSR04_run_measure(id_ultrason);
		last_ultrasonic_tick = HAL_GetTick();
	}

	e_previous_state = e_current_state;
}
