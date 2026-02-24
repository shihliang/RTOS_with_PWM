/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c (Semaphore Mode Test + TIM3 PWM)
  * @brief          : Test Semaphore Max=1 vs Max=16 + Li-Fi TX PWM
  ******************************************************************************
  * CONFIGURATION:
  * - Change SEMAPHORE_MODE to test different behaviors
  * - Mode 1 (STRICT): Max=1, strict real-time, drop old events
  * - Mode 2 (TOLERANT): Max=16, tolerate brief blocking
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>

/* ============================================================================
   CONFIGURATION - Change this to test different modes
   ============================================================================ */

#define SEMAPHORE_MODE_STRICT     1  // Max=1, drop old events
#define SEMAPHORE_MODE_TOLERANT   2  // Max=16, tolerate delays

// ⭐ CHANGE THIS TO TEST ⭐
#define SEMAPHORE_MODE  SEMAPHORE_MODE_TOLERANT  // or SEMAPHORE_MODE_STRICT

#if SEMAPHORE_MODE == SEMAPHORE_MODE_STRICT
    #define SEM_MAX_COUNT  1
    #define MODE_NAME "STRICT (Max=1)"
#else
    #define SEM_MAX_COUNT  16
    #define MODE_NAME "TOLERANT (Max=16)"
#endif

/* ============================================================================
   Rest of the configuration
   ============================================================================ */
#define ADC_BUF_LEN       512
#define BLOCK_LEN         (ADC_BUF_LEN / 2)
#define BUFFER_POOL_SIZE  4
#define QUEUE_DEPTH       3
#define HP_ALPHA_Q15      32358

/* Data Structures */
typedef enum {
    BUF_STATE_FREE = 0,
    BUF_STATE_FILLING,
    BUF_STATE_READY,
    BUF_STATE_PROCESSING
} BufferState_t;

typedef struct {
    uint32_t sequence;
    uint16_t min_val;
    uint16_t max_val;
    uint32_t mean_val;
    uint16_t p2p_val;
    uint32_t timestamp;
} BlockStats_t;

typedef struct {
    uint16_t raw_data[BLOCK_LEN] __attribute__((aligned(32)));
    int16_t  filtered_data[BLOCK_LEN] __attribute__((aligned(32)));
    uint32_t timestamp;
    uint32_t sequence;
    volatile BufferState_t state;
} WorkBuffer_t;

typedef struct {
    uint8_t buf_index;
    uint32_t timestamp;
} QueueMsg_t;

typedef struct {
    volatile uint32_t total_blocks;
    volatile uint32_t dropped_blocks;
    volatile uint32_t processed_blocks;
    volatile uint32_t queue_full_events;
    volatile uint32_t half_isr_count;
    volatile uint32_t full_isr_count;
    volatile uint32_t sem_release_fail;
} SystemStats_t;

/* Hardware Handles */
COM_InitTypeDef BspCOMInit;
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;  // ← TIM3 PWM for Li-Fi TX

/* RTOS Objects */
osThreadId_t TaskProducerHandle;
osThreadId_t TaskConsumerHandle;
osThreadId_t TaskMonitorHandle;

const osThreadAttr_t TaskProducer_attr = {
    .name = "Producer",
    .stack_size = 1024 * 4,
    .priority = osPriorityHigh
};

const osThreadAttr_t TaskConsumer_attr = {
    .name = "Consumer",
    .stack_size = 1024 * 4,
    .priority = osPriorityAboveNormal
};

const osThreadAttr_t TaskMonitor_attr = {
    .name = "Monitor",
    .stack_size = 512 * 4,
    .priority = osPriorityLow
};

osMessageQueueId_t qWorkHandle;
osSemaphoreId_t semHalfHandle;
osSemaphoreId_t semFullHandle;

/* Global Variables */
__attribute__((aligned(32))) uint16_t adc_buf[ADC_BUF_LEN];
WorkBuffer_t buffer_pool[BUFFER_POOL_SIZE];

SystemStats_t stats = {0};
volatile uint32_t global_sequence = 0;

static int32_t hp_x_prev = 0;
static int32_t hp_y_prev = 0;

#define STATS_BUFFER_SIZE 100
BlockStats_t stats_buffer[STATS_BUFFER_SIZE];
volatile uint32_t stats_write_index = 0;
volatile uint32_t stats_read_index = 0;

/* Function Prototypes */
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_ADC1_Init(void);

void StartTaskProducer(void *argument);
void StartTaskConsumer(void *argument);
void StartTaskMonitor(void *argument);

static WorkBuffer_t* acquire_free_buffer(void);
static void release_buffer(uint8_t buf_idx);
static void apply_highpass_filter(WorkBuffer_t *buf);

/* ============================================================================
   MAIN
   ============================================================================ */
int main(void)
{
    MPU_Config();
    HAL_Init();
    SystemClock_Config();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    BspCOMInit.BaudRate   = 115200;
    BspCOMInit.WordLength = COM_WORDLENGTH_8B;
    BspCOMInit.StopBits   = COM_STOPBITS_1;
    BspCOMInit.Parity     = COM_PARITY_NONE;
    BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;

    if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE) {
        Error_Handler();
    }

    printf("\r\n========================================\r\n");
    printf("  Semaphore Mode Test + Li-Fi TX\r\n");
    printf("========================================\r\n");
    printf("Mode: %s\r\n", MODE_NAME);
    printf("Max Count: %d\r\n", SEM_MAX_COUNT);
    printf("========================================\r\n\r\n");

    BSP_LED_Init(LED_GREEN);
    BSP_LED_Init(LED_YELLOW);
    BSP_LED_Init(LED_RED);

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();                                    // ← 初始化 TIM3
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);          // ← 啟動 PWM 輸出
    MX_ADC1_Init();

    for (int i = 0; i < BUFFER_POOL_SIZE; i++) {
        buffer_pool[i].state = BUF_STATE_FREE;
    }

    osKernelInitialize();

    semHalfHandle = osSemaphoreNew(SEM_MAX_COUNT, 0, NULL);
    semFullHandle = osSemaphoreNew(SEM_MAX_COUNT, 0, NULL);
    qWorkHandle = osMessageQueueNew(QUEUE_DEPTH, sizeof(QueueMsg_t), NULL);

    if (!semHalfHandle || !semFullHandle || !qWorkHandle) {
        printf("ERROR: RTOS init failed\r\n");
        Error_Handler();
    }

    TaskProducerHandle = osThreadNew(StartTaskProducer, NULL, &TaskProducer_attr);
    TaskConsumerHandle = osThreadNew(StartTaskConsumer, NULL, &TaskConsumer_attr);
    TaskMonitorHandle  = osThreadNew(StartTaskMonitor,  NULL, &TaskMonitor_attr);

    printf("Starting kernel...\r\n\r\n");
    osKernelStart();

    while (1) { }
}

/* ============================================================================
   ISR CALLBACKS
   ============================================================================ */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;
    stats.half_isr_count++;

    osStatus_t status = osSemaphoreRelease(semHalfHandle);
    if (status != osOK) {
        stats.sem_release_fail++;
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;
    stats.full_isr_count++;

    osStatus_t status = osSemaphoreRelease(semFullHandle);
    if (status != osOK) {
        stats.sem_release_fail++;
    }
}

/* ============================================================================
   PRODUCER TASK
   ============================================================================ */
void StartTaskProducer(void *argument)
{
    HAL_TIM_Base_Start(&htim2);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, ADC_BUF_LEN);

    BSP_LED_On(LED_GREEN);

    for (;;)
    {
        if (osSemaphoreAcquire(semHalfHandle, 1000) == osOK)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t*)&adc_buf[0],
                                          BLOCK_LEN * sizeof(uint16_t));

            WorkBuffer_t *buf = acquire_free_buffer();
            if (buf != NULL)
            {
                memcpy(buf->raw_data, &adc_buf[0], BLOCK_LEN * sizeof(uint16_t));
                buf->timestamp = osKernelGetTickCount();
                buf->sequence  = global_sequence++;
                buf->state     = BUF_STATE_READY;

                QueueMsg_t msg = {
                    .buf_index = (uint8_t)(buf - buffer_pool),
                    .timestamp = buf->timestamp
                };

                if (osMessageQueuePut(qWorkHandle, &msg, 0, 0) != osOK) {
                    stats.queue_full_events++;
                    buf->state = BUF_STATE_FREE;
                }
                stats.total_blocks++;
            }
            else {
                stats.dropped_blocks++;
            }
        }

        if (osSemaphoreAcquire(semFullHandle, 1000) == osOK)
        {
            SCB_InvalidateDCache_by_Addr((uint32_t*)&adc_buf[BLOCK_LEN],
                                          BLOCK_LEN * sizeof(uint16_t));

            WorkBuffer_t *buf = acquire_free_buffer();
            if (buf != NULL)
            {
                memcpy(buf->raw_data, &adc_buf[BLOCK_LEN], BLOCK_LEN * sizeof(uint16_t));
                buf->timestamp = osKernelGetTickCount();
                buf->sequence  = global_sequence++;
                buf->state     = BUF_STATE_READY;

                QueueMsg_t msg = {
                    .buf_index = (uint8_t)(buf - buffer_pool),
                    .timestamp = buf->timestamp
                };

                if (osMessageQueuePut(qWorkHandle, &msg, 0, 0) != osOK) {
                    stats.queue_full_events++;
                    buf->state = BUF_STATE_FREE;
                }
                stats.total_blocks++;
            }
            else {
                stats.dropped_blocks++;
            }
        }
    }
}

/* ============================================================================
   CONSUMER TASK
   ============================================================================ */
void StartTaskConsumer(void *argument)
{
    QueueMsg_t msg;
    #define OOK_THRESHOLD_HIGH  35000
    #define OOK_THRESHOLD_LOW   25000
    static uint8_t ook_bit      = 0;
    static uint8_t last_ook_bit = 0;

    for (;;)
    {
        if (osMessageQueueGet(qWorkHandle, &msg, NULL, osWaitForever) == osOK)
        {
            WorkBuffer_t *buf = &buffer_pool[msg.buf_index];

            if (buf->state != BUF_STATE_READY) {
                continue;
            }

            buf->state = BUF_STATE_PROCESSING;

            apply_highpass_filter(buf);

            uint32_t sum = 0;
            uint16_t mn = 0xFFFF, mx = 0;
            for (uint32_t i = 0; i < BLOCK_LEN; i++) {
                uint16_t v = buf->raw_data[i];
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                sum += v;
            }
            uint16_t mean = (uint16_t)(sum / BLOCK_LEN);
            uint16_t p2p  = mx - mn;

            if (mean > OOK_THRESHOLD_HIGH) {
                ook_bit = 1;
            } else if (mean < OOK_THRESHOLD_LOW) {
                ook_bit = 0;
            }

            if (ook_bit != last_ook_bit)
            {
                printf("[OOK] %d → %d | mean=%u seq=%lu\r\n",
                       last_ook_bit,
                       ook_bit,
                       mean,
                       (unsigned long)buf->sequence);
                last_ook_bit = ook_bit;
                BSP_LED_Toggle(LED_RED);
            }

            uint32_t idx = stats_write_index % STATS_BUFFER_SIZE;
            stats_buffer[idx].sequence  = buf->sequence;
            stats_buffer[idx].min_val   = mn;
            stats_buffer[idx].max_val   = mx;
            stats_buffer[idx].mean_val  = mean;
            stats_buffer[idx].p2p_val   = p2p;
            stats_buffer[idx].timestamp = buf->timestamp;
            stats_write_index++;

            if ((stats.processed_blocks % 50) == 0) BSP_LED_Toggle(LED_YELLOW);
            stats.processed_blocks++;

            release_buffer(msg.buf_index);
        }
    }
}

/* ============================================================================
   MONITOR TASK
   ============================================================================ */
void StartTaskMonitor(void *argument)
{
    uint32_t last_total     = 0;
    uint32_t last_processed = 0;
    uint32_t last_half      = 0;
    uint32_t last_full      = 0;
    uint32_t last_sem_fail  = 0;
    uint32_t counter        = 0;

    for (;;)
    {
        osDelay(1000);

        uint32_t total     = stats.total_blocks;
        uint32_t processed = stats.processed_blocks;
        uint32_t half      = stats.half_isr_count;
        uint32_t full      = stats.full_isr_count;
        uint32_t sem_fail  = stats.sem_release_fail;

        counter++;

        uint32_t write_idx = stats_write_index;
        if (write_idx > 0) {
            uint32_t idx = (write_idx - 1) % STATS_BUFFER_SIZE;
            BlockStats_t *s = &stats_buffer[idx];

            printf("[%3lu] seq=%lu mean=%5u p2p=%4u | Acq=%2lu Proc=%2lu Drop=%lu Sem=%lu\r\n",
                   (unsigned long)counter,
                   (unsigned long)s->sequence,
                   s->mean_val,
                   s->p2p_val,
                   (unsigned long)(total - last_total),
                   (unsigned long)(processed - last_processed),
                   (unsigned long)stats.dropped_blocks,
                   (unsigned long)(sem_fail - last_sem_fail));
        }

        if ((counter % 10) == 0) {
            printf("\r\n========== Detailed Stats ==========\r\n");
            printf("10s avg: ISR_H=%lu ISR_F=%lu Acq=%lu Proc=%lu\r\n",
                   (unsigned long)(half - last_half) / 10,
                   (unsigned long)(full - last_full) / 10,
                   (unsigned long)(total - last_total) / 10,
                   (unsigned long)(processed - last_processed) / 10);
            printf("Total: Drop=%lu SemFail=%lu\r\n",
                   (unsigned long)stats.dropped_blocks,
                   (unsigned long)(sem_fail - last_sem_fail));

            printf("\r\n--- Last 10 Blocks ---\r\n");
            uint32_t read_idx = stats_read_index;
            uint32_t available = write_idx - read_idx;

            if (available > 10) {
                read_idx  = write_idx - 10;
                available = 10;
            }

            for (uint32_t i = 0; i < available; i++) {
                uint32_t idx = (read_idx + i) % STATS_BUFFER_SIZE;
                BlockStats_t *s = &stats_buffer[idx];
                printf("seq=%5lu mn=%5u mx=%5u mean=%5u p2p=%5u\r\n",
                       (unsigned long)s->sequence,
                       s->min_val, s->max_val, s->mean_val, s->p2p_val);
            }

            printf("====================================\r\n\r\n");

            stats_read_index = write_idx;
            last_total       = total;
            last_processed   = processed;
            last_half        = half;
            last_full        = full;
            last_sem_fail    = sem_fail;
        }

        BSP_LED_Toggle(LED_GREEN);

        if (stats.dropped_blocks > 50) {
            BSP_LED_On(LED_RED);
        }
    }
}

/* ============================================================================
   BUFFER MANAGEMENT & SIGNAL PROCESSING
   ============================================================================ */
static WorkBuffer_t* acquire_free_buffer(void)
{
    for (int i = 0; i < BUFFER_POOL_SIZE; i++) {
        if (buffer_pool[i].state == BUF_STATE_FREE) {
            buffer_pool[i].state = BUF_STATE_FILLING;
            return &buffer_pool[i];
        }
    }
    return NULL;
}

static void release_buffer(uint8_t buf_idx)
{
    if (buf_idx < BUFFER_POOL_SIZE) {
        buffer_pool[buf_idx].state = BUF_STATE_FREE;
    }
}

static void apply_highpass_filter(WorkBuffer_t *buf)
{
    for (uint32_t i = 0; i < BLOCK_LEN; i++) {
        int32_t x = (int32_t)buf->raw_data[i] - 32768;
        int32_t y = (x - hp_x_prev) + ((HP_ALPHA_Q15 * hp_y_prev) >> 15);
        hp_x_prev = x;
        hp_y_prev = y;
        if (y >  32767) y =  32767;
        if (y < -32768) y = -32768;
        buf->filtered_data[i] = (int16_t)y;
    }
}

int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&hcom_uart[COM1], (uint8_t*)ptr, len, 1000);
    return len;
}

/* ============================================================================
   HARDWARE INIT
   ============================================================================ */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_DIV1;
    RCC_OscInitStruct.HSICalibrationValue = 64;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 4;
    RCC_OscInitStruct.PLL.PLLN            = 12;
    RCC_OscInitStruct.PLL.PLLP            = 1;
    RCC_OscInitStruct.PLL.PLLQ            = 4;
    RCC_OscInitStruct.PLL.PLLR            = 2;
    RCC_OscInitStruct.PLL.PLLRGE          = RCC_PLL1VCIRANGE_3;
    RCC_OscInitStruct.PLL.PLLVCOSEL       = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN        = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                                     | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { Error_Handler(); }
}

static void MX_ADC1_Init(void)
{
    ADC_MultiModeTypeDef multimode = {0};
    ADC_ChannelConfTypeDef sConfig = {0};
    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV12;
    hadc1.Init.Resolution            = ADC_RESOLUTION_16B;
    hadc1.Init.ScanConvMode          = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc1.Init.LowPowerAutoWait      = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_EXTERNALTRIG_T2_TRGO;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    hadc1.Init.Overrun               = ADC_OVR_DATA_PRESERVED;
    hadc1.Init.LeftBitShift          = ADC_LEFTBITSHIFT_NONE;
    hadc1.Init.OversamplingMode      = DISABLE;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) { Error_Handler(); }
    multimode.Mode = ADC_MODE_INDEPENDENT;
    if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK) { Error_Handler(); }
    sConfig.Channel      = ADC_CHANNEL_16;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
    sConfig.SingleDiff   = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset       = 0;
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) { Error_Handler(); }
}

static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 95;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 99;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) { Error_Handler(); }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) { Error_Handler(); }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) { Error_Handler(); }
}

static void MX_TIM3_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 119;   // 120MHz / 120 = 1MHz
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 999;   // 1MHz / 1000 = 1kHz
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim3) != HAL_OK) { Error_Handler(); }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK) { Error_Handler(); }
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) { Error_Handler(); }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) { Error_Handler(); }
    sConfigOC.OCMode     = TIM_OCMODE_PWM1;
    sConfigOC.Pulse      = 500;           // 50% duty cycle
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) { Error_Handler(); }
    HAL_TIM_MspPostInit(&htim3);
}

static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
}

static void MX_GPIO_Init(void) { }

void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = {0};
    HAL_MPU_Disable();
    MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
    MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
    MPU_InitStruct.BaseAddress      = 0x0;
    MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
    MPU_InitStruct.SubRegionDisable = 0x87;
    MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_ConfigRegion(&MPU_InitStruct);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        HAL_IncTick();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        BSP_LED_Toggle(LED_RED);
        for (volatile uint32_t i = 0; i < 500000; i++);
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { }
#endif
