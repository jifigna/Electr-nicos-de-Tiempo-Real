/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MIV-RT - Hito 1, Parte E (vibracion, integracion y entrega)
  *
  * Base: MIVRT_D (funcionando) + Reto 1.13 + Paso E.2.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { Verde, Naranja, Rojo, Fallo } estado_t;

//reto 2.4 y 2.5
typedef struct {
    int16_t  ax, ay, az;
    uint32_t seq;
    uint32_t t_captura;
} muestra_t;

typedef struct {
    float    pitch;
    float    roll;
    float    vib;
    uint32_t t_captura;
} attitude_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// ---- LIS3DSH ----
#define LIS_READ    0x80
#define WHOAMI_REG  0x0F
#define WHOAMI_VAL  0x3F
#define CTRL_REG4   0x20
#define CTRL_REG5   0x24
#define CTRL_REG6   0x25
#define OUT_X_L     0x28

// Reto 1.13: indice de vibracion
#define W           10
#define VON         30.0f
#define VOFF        20.0f


#define EJEMPLO_SOBRECARGA  0   // Reto 1.9: Proceso con C = 12 ms
#define EJEMPLO_CARRERA     0   // Reto 1.12: tarea Carrera + incrementa()
#define EJEMPLO_FPU         0   // Reto 1.10: comparacion float/double

// ---- Prueba de RF-4 ----

#define PRUEBA_FALLO        0

//Hito 2 2.2
#define EXPERIMENTO_INVERSION 0
#define USAR_MUTEX            1  // 0 = semáforo binario (sin herencia); 1 = mutex (con herencia)

//reto 2.4
#define N_ATT                 6U
#define N_MUESTRAS            4U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

I2S_HandleTypeDef hi2s3;

SPI_HandleTypeDef hspi1;

/* Definitions for Sensor */
osThreadId_t SensorHandle;
const osThreadAttr_t Sensor_attributes = {
  .name = "Sensor",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Proceso */
osThreadId_t ProcesoHandle;
const osThreadAttr_t Proceso_attributes = {
  .name = "Proceso",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Seguridad */
osThreadId_t SeguridadHandle;
const osThreadAttr_t Seguridad_attributes = {
  .name = "Seguridad",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for comms */
osThreadId_t commsHandle;
const osThreadAttr_t comms_attributes = {
  .name = "comms",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for Carrera */
osThreadId_t CarreraHandle;
const osThreadAttr_t Carrera_attributes = {
  .name = "Carrera",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow1,
};
/* Definitions for Diagnostico */
osThreadId_t DiagnosticoHandle;
const osThreadAttr_t Diagnostico_attributes = {
  .name = "Diagnostico",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Ruidosa */
osThreadId_t RuidosaHandle;
const osThreadAttr_t Ruidosa_attributes = {
  .name = "Ruidosa",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow1,
};
/* USER CODE BEGIN PV */
// Sensor / arranque
volatile uint8_t error=0;
volatile uint8_t who = 0;
volatile uint8_t r4 = 0, r5 = 0, r6 = 0;
volatile uint8_t init_err = 1;
volatile uint8_t raw[6];
volatile int16_t ax, ay, az;          // ultima muestra publicada por Sensor
volatile uint32_t seq_sensor = 0;     // numero de secuencia de esa muestra (1.13.3)

osMutexId_t spi_mtx;    //llave del mutex
const osMutexAttr_t spi_mtx_attr = {
"spiMutex",				//nombre en el depurador
osMutexPrioInherit,		//activa herencia de prioridad
NULL, 0U
};

volatile float ax_mg, ay_mg, az_mg;
volatile uint32_t seq_proceso = 0;    // secuencia de la muestra que esta usando Proceso

// Tiempos de computo-
volatile uint32_t c_sensor_max_us = 0;
volatile uint32_t c_proceso_max_us = 0;
volatile uint32_t c_seguridad_max_us = 0;
volatile uint32_t c_comms_max_us = 0;

//Reto 1.8: periodo y jitter de Sensor
volatile uint32_t sensor_periodo_us = 0;
volatile uint32_t sensor_per_max_us = 0;
volatile uint32_t sensor_per_min_us = 999999;
volatile uint32_t sensor_jitter_us = 0;

// Reto 1.9: tiempo de respuesta
volatile uint32_t sensor_R_ms = 0;
volatile uint32_t sensor_R_max_ms = 0;
volatile uint32_t sensor_perdidos = 0;

// Retos 1.10 / 1.11
volatile float pitch_grados, roll_grados;
volatile float inclinacion = 0.0f;
volatile estado_t estado = Verde;
#if EJEMPLO_FPU
volatile uint32_t t_float, t_double;
#endif

// Reto 1.12
volatile uint32_t contador = 0;
volatile uint32_t privado_sensor = 0, privado_carrera = 0;

//Reto 1.13: vibracion
volatile float a_mod = 0.0f;          // |a| de la ultima muestra usada (mg)
volatile float V = 0.0f;              // indice de vibracion de la ultima ventana cerrada (mg)

volatile float V_max = 0.0f;          // V maximo desde el ultimo reinicio (mg)
volatile float V_min = 1e9f;          // V minimo desde el ultimo reinicio (mg)
volatile float V_media = 0.0f;        // V medio desde el ultimo reinicio (mg)
static float V_suma = 0.0f;
volatile uint32_t ventanas_medidas = 0;     // ventanas cerradas desde el ultimo reinicio
volatile uint32_t ventanas_con_vibracion = 0; // de ellas, con LED azul encendido
volatile uint32_t medida_n = 0;             // cuantas veces se ha pulsado el boton (identifica la captura)
volatile uint8_t vibracion = 0;       // estado del LED azul
static float ventana[W];              // |a| de las muestras de la ventana actual que llegan a Proceso
static uint32_t n_ventana = 0;        // cuantas muestras van en la ventana actual
static uint32_t id_ventana = 0;       // numero de ventana actual (= (seq-1)/W)
volatile uint32_t ventanas_cerradas = 0;
volatile uint32_t usadas_ultima_ventana = 0;    // de cada W muestras de Sensor, cuantas usa Proceso
volatile uint32_t perdidas_ultima_ventana = 0;  // W - usadas
volatile uint32_t muestras_usadas = 0;          // totales
volatile uint32_t muestras_perdidas = 0;        // totales (saltos de secuencia)
volatile uint32_t muestras_repetidas = 0;       // Proceso vio la misma secuencia dos veces

//reto 2.1
volatile uint8_t diag_who = 0;                 // última firma leída por Diagnóstico
volatile uint8_t firma_esperada = WHOAMI_VAL;
volatile uint8_t fallo_sensor = 0;             // 1 = Diagnóstico ha detectado un fallo
volatile uint32_t diag_lecturas = 0;           // cuántas comprobaciones lleva (para ver que no se cuelga)

//reto 2.2
osSemaphoreId_t spi_sem;                 // semaforo sin herencia
volatile uint32_t bloqueo_us = 0;        // cuánto esperó Sensor el bus la última vez
volatile uint32_t bloqueo_max_us = 0;    // la espera más larga medida

//reto 2.4
osMessageQueueId_t q_att;                 // Proceso -> Comms
osMessageQueueId_t q_muestras;            // Sensor -> Proceso
volatile attitude_t att_tx;               // última actitud recibida por Comms
volatile uint32_t att_recibidas = 0;
volatile uint32_t descartes_att = 0;
volatile uint32_t desbordes_muestras = 0;

//reto 2.5
volatile uint32_t edad_us = 0;
volatile uint32_t edad_min_us = 0xFFFFFFFFU;
volatile uint32_t edad_max_us = 0;
volatile uint32_t edad_media_us = 0;
static uint64_t edad_suma = 0;
static uint32_t edad_n = 0;
//reto 2.6
volatile uint32_t pila_libre_sensor, pila_libre_proceso, pila_libre_seguridad, pila_libre_comms, pila_libre_diag, pila_libre_ruido;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
void Task_sensor(void *argument);
void Task_proceso(void *argument);
void Task_seguridad(void *argument);
void Task_comms(void *argument);
void Task_carrera(void *argument);
void Task_diagnostico(void *argument);
void Task_ruido(void *argument);

/* USER CODE BEGIN PFP */
static void bus_acquire(void);
static void bus_release(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void cs_low(void)  { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_RESET); }
static void cs_high(void) { HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET); }

// Lee 'n' (<= 6) registros consecutivos a partir de 'reg'.

void lis_read(uint8_t reg, uint8_t *buf, uint16_t n)
{
    uint8_t tx[7] = {0}, rx[7] = {0};
    tx[0] = LIS_READ | reg;

    cs_low();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, n + 1, HAL_MAX_DELAY);
    cs_high();

    for (uint16_t i = 0; i < n; i++)
        buf[i] = rx[i + 1];                     // rx[0] se descarta
}



void lis_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2];
    tx[0] = reg & 0x7F;                         // bit 7 = 0  escritura
    tx[1] = val;

    cs_low();
    HAL_SPI_Transmit(&hspi1, tx, 2, HAL_MAX_DELAY);
    cs_high();
}

void lis_read_safe(uint8_t reg, uint8_t *buf, uint16_t n)
{
	 //osMutexAcquire(spi_mtx, osWaitForever); // Cojo el mutex
	bus_acquire();
	lis_read(reg, buf, n);
	bus_release();
	// osMutexRelease(spi_mtx);				//suelto el mutex

}

void lis_write_safe(uint8_t reg, uint8_t val)
{
	 //osMutexAcquire(spi_mtx, osWaitForever); // Cojo el mutex
	 bus_acquire();
     lis_write( reg,  val);
     bus_release();
     //osMutexRelease(spi_mtx);				//suelto el mutex

}

// Devuelve 0 si el sensor responde y queda configurado; 1 si no (RF-4).
uint8_t lis_init(void)
{
    uint8_t id = 0;
    lis_read(WHOAMI_REG, &id, 1);               // prueba de vida
    if (id != WHOAMI_VAL) return 1;

    lis_write(CTRL_REG4, 0x6F);
    lis_write(CTRL_REG5, 0xC0);
    lis_write(CTRL_REG6, 0x10);
    return 0;
}

// Sensor: lee y publica la muestra + su numero de secuencia de forma atomica
static void leer_sensor(void)
{
    uint8_t b[6];

    //reto2.2
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);     //  Sensor pide el bus
    uint32_t t0 = DWT->CYCCNT;
    bus_acquire();                                          // aquí puede quedarse esperando
    bloqueo_us = (DWT->CYCCNT - t0) / 168;                  // cuánto ha esperado
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);   //  ya tiene el bus
    if (bloqueo_us > bloqueo_max_us) bloqueo_max_us = bloqueo_us;

    lis_read(OUT_X_L, b, 6);
    bus_release();

    //reto 2.4 y 2.5
    muestra_t m;
    m.t_captura = DWT->CYCCNT;
    m.ax = (int16_t)((b[1] << 8) | b[0]);
    m.ay = (int16_t)((b[3] << 8) | b[2]);
    m.az = (int16_t)((b[5] << 8) | b[4]);
    m.seq = ++seq_sensor;

    for (int i = 0; i < 6; i++) raw[i] = b[i];
    ax = m.ax; ay = m.ay; az = m.az;

    if (osMessageQueuePut(q_muestras, &m, 0U, 0U) != osOK)
        desbordes_muestras++;
}

//  Reto 1.12.3
static void convertir_mg(const muestra_t *m)
{
    ax_mg = m->ax * 0.06f;
    ay_mg = m->ay * 0.06f;
    az_mg = m->az * 0.06f;
    seq_proceso = m->seq;
}

static void calcular_angulos(void)
{
    pitch_grados = atan2f(ax_mg, sqrtf(ay_mg*ay_mg + az_mg*az_mg)) * 57.29578f;
    roll_grados  = atan2f(ay_mg, az_mg) * 57.29578f;
}

#if EJEMPLO_FPU
static void comparar_fpu(void)
{
    uint32_t t0 = DWT->CYCCNT;
    volatile float pf = atan2f(ax_mg, sqrtf(ay_mg*ay_mg + az_mg*az_mg)) * 57.29578f;
    t_float = DWT->CYCCNT - t0;

    t0 = DWT->CYCCNT;
    volatile double pd = atan2((double)ax_mg, sqrt((double)ay_mg*ay_mg + (double)az_mg*az_mg)) * 57.29578;
    t_double = DWT->CYCCNT - t0;
    (void)pf; (void)pd;
}
#endif

// Desviacion tipica de las n muestras de la ventana
static float desviacion(const float *v, uint32_t n)
{
    float media = 0.0f;
    for (uint32_t i = 0; i < n; i++) media += v[i];
    media /= (float)n;

    float suma = 0.0f;
    for (uint32_t i = 0; i < n; i++) {
        float e = v[i] - media;
        suma += e * e;
    }
    return sqrtf(suma / (float)n);
}

// Reto 1.13: V = desviacion tipica de |a| en ventanas de W muestras de Sensor.
static void calcular_vibracion(void)
{
    static uint32_t seq_ant = 0;
    uint32_t s = seq_proceso;

    if (s == 0) return;                         // Sensor aun no ha publicado nada

    if (s == seq_ant) {                         // misma muestra que la vez anterior
        muestras_repetidas++;
        return;
    }
    if (seq_ant != 0 && (s - seq_ant) > 1)
        muestras_perdidas += (s - seq_ant - 1);
    seq_ant = s;
    muestras_usadas++;

    // A que ventana pertenece esta muestra
    uint32_t id = (s - 1) / W;

    if (id != id_ventana) {                     // se cierra la ventana anterior
        if (n_ventana >= 2) {
            V = desviacion(ventana, n_ventana);
            if (V > V_max) V_max = V;
            if (V < V_min) V_min = V;
            V_suma += V;
            ventanas_medidas++;
            V_media = V_suma / (float)ventanas_medidas;

            // Histeresis (LED azul)
            if (!vibracion && V >= VON)       vibracion = 1;
            else if (vibracion && V <= VOFF)  vibracion = 0;
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, vibracion ? GPIO_PIN_SET : GPIO_PIN_RESET);

            usadas_ultima_ventana   = n_ventana;
            perdidas_ultima_ventana = W - n_ventana;
            ventanas_cerradas++;
            if (vibracion) ventanas_con_vibracion++;
        }
        id_ventana = id;
        n_ventana = 0;
    }

    a_mod = sqrtf(ax_mg*ax_mg + ay_mg*ay_mg + az_mg*az_mg);
    if (n_ventana < W) ventana[n_ventana++] = a_mod;
}

// Boton azul (B1) reinicia todas las estadisticas para empezar una medida nueva.
static void reiniciar_medidas(void)
{
    taskENTER_CRITICAL();
    V_max = 0.0f; V_min = 1e9f; V_media = 0.0f; V_suma = 0.0f;
    ventanas_medidas = 0; ventanas_con_vibracion = 0;
    muestras_usadas = 0; muestras_perdidas = 0; muestras_repetidas = 0;
    c_sensor_max_us = 0; c_proceso_max_us = 0; c_seguridad_max_us = 0; c_comms_max_us = 0;
    sensor_per_max_us = 0; sensor_per_min_us = 999999; sensor_jitter_us = 0;
    sensor_R_max_ms = 0; sensor_perdidos = 0;
    medida_n++;
    descartes_att = 0; desbordes_muestras = 0; att_recibidas = 0;
    edad_min_us = 0xFFFFFFFFU; edad_max_us = 0; edad_media_us = 0; edad_suma = 0; edad_n = 0;
    taskEXIT_CRITICAL();
    bloqueo_max_us = 0;
}

static void leer_boton(void)
{
    static uint8_t antes = 0;
    uint8_t ahora = (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET);
    if (ahora && !antes) reiniciar_medidas();   // flanco de subida = pulsacion
    antes = ahora;
}

static void maquina_estados(void)
{

	if (fallo_sensor) estado = Fallo;

    inclinacion = fmaxf(fabsf(pitch_grados), fabsf(roll_grados));

    switch (estado) {
        case Verde:
            if (inclinacion >= 30.0f)      estado = Rojo;
            else if (inclinacion >= 15.0f) estado = Naranja;
            break;
        case Naranja:
            if (inclinacion >= 30.0f)      estado = Rojo;
            else if (inclinacion < 13.0f)  estado = Verde;
            break;
        case Rojo:
            if (inclinacion < 13.0f)       estado = Verde;
            else if (inclinacion < 28.0f)  estado = Naranja;
            break;
        case Fallo:
            break;                          // RF-4: de FALLO no se sale
    }

    switch (estado) {
        case Verde:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
            break;
        case Naranja:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_SET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
            break;
        case Rojo:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
            break;
        case Fallo:
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(GPIOD, GPIO_PIN_13, GPIO_PIN_RESET);
            HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_14);   // rojo parpadeando
            break;
    }
}

//reto2.2
static void bus_acquire(void)
{
#if USAR_MUTEX
    osMutexAcquire(spi_mtx, osWaitForever);      // con herencia
#else
    osSemaphoreAcquire(spi_sem, osWaitForever);  // sin herencia
#endif
}

static void bus_release(void)
{
#if USAR_MUTEX
    osMutexRelease(spi_mtx);
#else
    osSemaphoreRelease(spi_sem);
#endif
}

#if EJEMPLO_SOBRECARGA || EJEMPLO_CARRERA || EXPERIMENTO_INVERSION
void quemar_cpu_us(uint32_t us)
{
    uint32_t acc = 0, prev = DWT->CYCCNT;
    while (acc < us * 168u) {
        uint32_t now = DWT->CYCCNT, d = now - prev; prev = now;
        if (d < 1680u) acc += d;
    }
}
#endif

#if EJEMPLO_CARRERA
void incrementa(void)
{
    taskENTER_CRITICAL();
    uint32_t tmp = contador;
    quemar_cpu_us(200);
    contador = tmp + 1;
    taskEXIT_CRITICAL();
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  // Contador de ciclos DWT (medidas de C, periodo y jitter)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;


  __HAL_SPI_ENABLE(&hspi1);
  HAL_Delay(10);
  cs_high();

  init_err = lis_init();
#if PRUEBA_FALLO
  init_err = 1;
#endif
  if (init_err != 0) estado = Fallo;            // RF-4

  lis_read(WHOAMI_REG, (uint8_t*)&who, 1);      // debe dar 0x3F
  lis_read(CTRL_REG4,  (uint8_t*)&r4, 1);       // debe dar 0x6F
  lis_read(CTRL_REG5,  (uint8_t*)&r5, 1);       // debe dar 0xC0
  lis_read(CTRL_REG6,  (uint8_t*)&r6, 1);       // debe dar 0x10
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  spi_mtx = osMutexNew(&spi_mtx_attr);
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  spi_sem = osSemaphoreNew(1, 1, NULL);    // máximo 1, empieza en 1 (bus libre)
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  q_att      = osMessageQueueNew(N_ATT,      sizeof(attitude_t), NULL);
  q_muestras = osMessageQueueNew(N_MUESTRAS, sizeof(muestra_t),  NULL);
  if (q_att == NULL || q_muestras == NULL) Error_Handler();
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Sensor */
  SensorHandle = osThreadNew(Task_sensor, NULL, &Sensor_attributes);

  /* creation of Proceso */
  ProcesoHandle = osThreadNew(Task_proceso, NULL, &Proceso_attributes);

  /* creation of Seguridad */
  SeguridadHandle = osThreadNew(Task_seguridad, NULL, &Seguridad_attributes);

  /* creation of comms */
  commsHandle = osThreadNew(Task_comms, NULL, &comms_attributes);

  /* creation of Carrera */
  CarreraHandle = osThreadNew(Task_carrera, NULL, &Carrera_attributes);

  /* creation of Diagnostico */
  DiagnosticoHandle = osThreadNew(Task_diagnostico, NULL, &Diagnostico_attributes);

  /* creation of Ruidosa */
  RuidosaHandle = osThreadNew(Task_ruido, NULL, &Ruidosa_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  //osThreadSetPriority(ProcesoHandle, osPriorityRealtime);   // Reto 1.9 caso (b) descomentar para poner Proceso por encima de Sensor
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2S3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S3_Init(void)
{

  /* USER CODE BEGIN I2S3_Init 0 */

  /* USER CODE END I2S3_Init 0 */

  /* USER CODE BEGIN I2S3_Init 1 */

  /* USER CODE END I2S3_Init 1 */
  hi2s3.Instance = SPI3;
  hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
  hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_96K;
  hi2s3.Init.CPOL = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S3_Init 2 */

  /* USER CODE END I2S3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |Audio_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : CS_I2C_SPI_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_I2C_SPI_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PDM_OUT_Pin */
  GPIO_InitStruct.Pin = PDM_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BOOT1_Pin */
  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CLK_IN_Pin */
  GPIO_InitStruct.Pin = CLK_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(CLK_IN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD4_Pin LD3_Pin LD5_Pin LD6_Pin
                           Audio_RST_Pin */
  GPIO_InitStruct.Pin = LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : VBUS_FS_Pin */
  GPIO_InitStruct.Pin = VBUS_FS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VBUS_FS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : OTG_FS_ID_Pin OTG_FS_DM_Pin OTG_FS_DP_Pin */
  GPIO_InitStruct.Pin = OTG_FS_ID_Pin|OTG_FS_DM_Pin|OTG_FS_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  // Traza PA8
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_Task_sensor */
/**
  * @brief  Sensor: T = 10 ms, prioridad High (RM).
  */
/* USER CODE END Header_Task_sensor */
void Task_sensor(void *argument)
{
  /* USER CODE BEGIN 5 */
  uint32_t t_ant = 0;
  uint32_t n = 0;
  uint32_t t_sig = osKernelGetTickCount();

  for(;;)
  {
    uint32_t t_act = t_sig;

    // Reto 1.8: periodo y jitter
    uint32_t ahora = DWT->CYCCNT;
    if (n >= 2) {
        sensor_periodo_us = (ahora - t_ant) / 168;
        if (sensor_periodo_us > sensor_per_max_us) sensor_per_max_us = sensor_periodo_us;
        if (sensor_periodo_us < sensor_per_min_us) sensor_per_min_us = sensor_periodo_us;
        sensor_jitter_us = sensor_per_max_us - sensor_per_min_us;
    }
    t_ant = ahora;
    n++;

    uint32_t t0 = DWT->CYCCNT;
    leer_sensor();
#if EJEMPLO_CARRERA
    incrementa();
    privado_sensor++;
#endif
    uint32_t c = (DWT->CYCCNT - t0) / 168;
    if (c > c_sensor_max_us) c_sensor_max_us = c;

    // Reto 1.9: tiempo de respuesta
    sensor_R_ms = osKernelGetTickCount() - t_act;
    if (sensor_R_ms > sensor_R_max_ms) sensor_R_max_ms = sensor_R_ms;
    if (sensor_R_ms > 10) sensor_perdidos++;

    pila_libre_sensor = osThreadGetStackSpace(osThreadGetId());
    t_sig += 10;
    osDelayUntil(t_sig);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_Task_proceso */
/**
* @brief Proceso: T = 20 ms, prioridad AboveNormal.
*/
/* USER CODE END Header_Task_proceso */
void Task_proceso(void *argument)
{
  /* USER CODE BEGIN Task_proceso */
  uint32_t t_sig = osKernelGetTickCount();
  for(;;)
  {
    uint32_t t0 = DWT->CYCCNT;

    //reto 2.4
    muestra_t m;
    uint32_t n_muestras = 0;
    while (osMessageQueueGet(q_muestras, &m, NULL, 0U) == osOK) {
        convertir_mg(&m);
        calcular_vibracion();
        n_muestras++;
    }
    if (n_muestras > 0) {
        calcular_angulos();
        attitude_t a = { pitch_grados, roll_grados, V, m.t_captura };
        if (osMessageQueuePut(q_att, &a, 0U, 0U) != osOK) {
            attitude_t vieja;
            osMessageQueueGet(q_att, &vieja, NULL, 0U);   // descarta la más antigua
            osMessageQueuePut(q_att, &a, 0U, 0U);
            descartes_att++;
        }
    }
#if EJEMPLO_FPU
    comparar_fpu();
#endif
#if EJEMPLO_SOBRECARGA
    quemar_cpu_us(12000);             // Reto 1.9
#endif

    uint32_t c = (DWT->CYCCNT - t0) / 168;
    if (c > c_proceso_max_us) c_proceso_max_us = c;

    pila_libre_proceso = osThreadGetStackSpace(osThreadGetId());
    t_sig += 20;
    osDelayUntil(t_sig);
  }
  /* USER CODE END Task_proceso */
}

/* USER CODE BEGIN Header_Task_seguridad */
/**
* @brief Seguridad: T = 50 ms, prioridad Normal.
*/
/* USER CODE END Header_Task_seguridad */
void Task_seguridad(void *argument)
{
  /* USER CODE BEGIN Task_seguridad */
  uint32_t t_sig = osKernelGetTickCount();
  for(;;)
  {
    uint32_t t0 = DWT->CYCCNT;
    maquina_estados();
    uint32_t c = (DWT->CYCCNT - t0) / 168;
    if (c > c_seguridad_max_us) c_seguridad_max_us = c;

    leer_boton();                     // fuera de la medida de C

    pila_libre_seguridad = osThreadGetStackSpace(osThreadGetId());
    t_sig += 50;
    osDelayUntil(t_sig);
  }
  /* USER CODE END Task_seguridad */
}

/* USER CODE BEGIN Header_Task_comms */
/**
* @brief Comms: T = 100 ms, prioridad BelowNormal. Creada pero vacia en el Hito 1.
*/
/* USER CODE END Header_Task_comms */
void Task_comms(void *argument)
{
  /* USER CODE BEGIN Task_comms */
  uint32_t t_sig = osKernelGetTickCount();
  for(;;)
  {
    uint32_t t0 = DWT->CYCCNT;

    //reto 2.4: vacía la cola y se queda con la más reciente
    attitude_t a;
    uint32_t n = 0;
    while (osMessageQueueGet(q_att, &a, NULL, 0U) == osOK) {
        att_tx = a;
        n++;
    }
    att_recibidas += n;

    //reto 2.5: edad de la actitud que usa Comms
    if (n > 0) {
        edad_us = (DWT->CYCCNT - a.t_captura) / 168;
        if (edad_us < edad_min_us) edad_min_us = edad_us;
        if (edad_us > edad_max_us) edad_max_us = edad_us;
        edad_suma += edad_us;
        edad_n++;
        edad_media_us = (uint32_t)(edad_suma / edad_n);
    }

    uint32_t c = (DWT->CYCCNT - t0) / 168;
    if (c > c_comms_max_us) c_comms_max_us = c;

    pila_libre_comms = osThreadGetStackSpace(osThreadGetId());
    t_sig += 100;
    osDelayUntil(t_sig);
  }
  /* USER CODE END Task_comms */
}

/* USER CODE BEGIN Header_Task_carrera */
/**
* @brief Carrera (Reto 1.12). Con EJEMPLO_CARRERA = 0 termina nada mas arrancar.
*/
/* USER CODE END Header_Task_carrera */
void Task_carrera(void *argument)
{
  /* USER CODE BEGIN Task_carrera */
#if EJEMPLO_CARRERA
  for(;;)
  {
    incrementa();
    privado_carrera++;
  }
#else
  osThreadExit();                     // ejemplo desactivado (Paso E.2)
#endif
  /* USER CODE END Task_carrera */
}

/* USER CODE BEGIN Header_Task_diagnostico */
/**
* @brief Function implementing the Diagnostico thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_diagnostico */
void Task_diagnostico(void *argument)
{
  /* USER CODE BEGIN Task_diagnostico */
  /* Infinite loop */
  uint32_t t_sig = osKernelGetTickCount();
  for(;;)
  {

	uint8_t id = 0;
	bus_acquire();
	lis_read(WHOAMI_REG, &id, 1);
#if EXPERIMENTO_INVERSION
	quemar_cpu_us(2000);
#endif
	bus_release();
	diag_who = id;
	diag_lecturas++;

	if (id != firma_esperada){
		fallo_sensor=1;
	}
	pila_libre_diag = osThreadGetStackSpace(osThreadGetId());
	t_sig+=50;
	osDelayUntil(t_sig);
  }



  /* USER CODE END Task_diagnostico */
}

/* USER CODE BEGIN Header_Task_ruido */
/**
* @brief Function implementing the Ruidosa thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_ruido */
void Task_ruido(void *argument)
{
  /* USER CODE BEGIN Task_ruido */
  /* Infinite loop */
  #if EXPERIMENTO_INVERSION
  for(;;)
  {
	quemar_cpu_us(8000);
	pila_libre_ruido = osThreadGetStackSpace(osThreadGetId());
    osDelay(1);
  }
	#else
	  osThreadExit();             // sin experimento: termina nada más arrancar
	#endif
  /* USER CODE END Task_ruido */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
