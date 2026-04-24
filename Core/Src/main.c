/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mpu9250.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    u32 tick_ms;
    u32 imu_last_us;
    u8  imu_ready;
    s32 imu_init_status;
    u8  imu_addr7;
    u8  imu_probe_addr7;
    u8  imu_whoami;
    u32 imu_probe_error;
    s32 imu_init_step;

    u8  raw_valid;
    u8  raw_idx;
    u32 sample_seq;
    mpu9250_raw_t raw_latest;
    mpu9250_scaled_t scaled_latest;

    u8  i2c_scan_done;
    u8  i2c_found_count;
    u8  i2c_found_addr[16];
    u32 i2c_last_error;
    u8  i2c_last_addr;
    u32 i2c_recover_count;
    u32 i2c_recover_last_error;
    u32 i2c_error_code;
    u32 i2c_state;

    u8  mag_present;
    u8  mag_addr7;
    u8  mag_type;
    u8  mag_whoami;
    u8  mag_whoami_reg;
    u32 mag_probe_error;

    u32 servo_t3_ch2_us;
    u32 esc_t2_ch1_us;
    u32 imu_no_data_count;
} app_debug_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_MIN_US   500U
#define SERVO_MID_US   1500U
#define SERVO_MAX_US   2500U

#define servo1  TIM_CHANNEL_1
#define servo2  TIM_CHANNEL_2
#define servo3  TIM_CHANNEL_3
#define servo4  TIM_CHANNEL_4
#define TIM2_ARR 2000u

#define IMU_POLL_PERIOD_MS      5u
#define MG90_MIN_US             1000u
#define MG90_MID_US             1500u
#define MG90_MAX_US             2000u
#define SERVO_TOGGLE_PERIOD_MS  1200u
#define LED_BLINK_PERIOD_MS     250u
#define IMU_REINIT_PERIOD_MS    1000u
#define IMU_NO_DATA_LIMIT       200u
#define DISC1_LED_PORT          GPIOD
#define DISC1_LED_PIN           GPIO_PIN_12
#define I2C_RECOVERY_SCL_PORT   GPIOB
#define I2C_RECOVERY_SCL_PIN    GPIO_PIN_6
#define I2C_RECOVERY_SDA_PORT   GPIOB
#define I2C_RECOVERY_SDA_PIN    GPIO_PIN_7
#define MPU_REG_INT_PIN_CFG     0x37u
#define MPU_INT_PIN_CFG_BYPASS  0x02u

#define MAG_TYPE_NONE           0u
#define MAG_TYPE_AK8963         1u
#define MAG_TYPE_QMC5883        2u
#define MAG_TYPE_LIS3MDL        3u
#define MAG_TYPE_HMC5883        4u
#define MAG_TYPE_IST8310        5u
#define MAG_TYPE_UNKNOWN        255u
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
static mpu9250_t g_imu;
static mpu9250_raw_t g_raw_buf[2];
static volatile u8   g_raw_idx = 0;      // index of the "published" buffer
static volatile u8   g_raw_valid = 0;
static volatile u32  g_sample_seq = 0;   // increments each new sample (for debugging/control)
static u32 g_ts_cycles[2];
static volatile u32 g_cpu_hz = 168000000; // set to your SystemCoreClock
static volatile s32 g_imu_init_status = 0; // 0 = init OK, negative = mpu9250_status_t error
static volatile u8  g_imu_ready = 0;
static volatile u8  g_imu_addr7 = 0;

static volatile u8  g_i2c_scan_done = 0;
static volatile u8  g_i2c_found_count = 0;
static u8           g_i2c_found_addr[16];
static volatile u32 g_i2c_last_error = 0;
static volatile u8  g_i2c_last_addr = 0;
static volatile u8  g_imu_probe_addr7 = 0;
static volatile u8  g_imu_whoami = 0;
static volatile u32 g_imu_probe_error = 0;
static volatile s32 g_imu_init_step = 0;
static mpu9250_scaled_t g_last_scaled;
static u32 g_last_imu_us = 0;
static volatile u32 g_i2c_recover_count = 0;
static volatile u32 g_i2c_recover_last_error = 0;
static volatile u8  g_mag_present = 0;
static volatile u8  g_mag_addr7 = 0;
static volatile u8  g_mag_type = MAG_TYPE_NONE;
static volatile u8  g_mag_whoami = 0;
static volatile u8  g_mag_whoami_reg = 0;
static volatile u32 g_mag_probe_error = 0;
volatile app_debug_t g_dbg;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static inline uint32_t DWT_Cycles(void);
static inline u32 cycles_to_us(u32 cycles, u32 cpu_hz);
static void I2C1_ScanBus(void);
static void I2C1_BusRecover(void);
static u8 I2C1_ReadReg7(u8 addr7, u8 reg, u8 *out);
static void MAG_Detect(void);
static void IMU_EnableBypass(void);
static void Debug_UpdateSnapshot(u32 imu_no_data_count, u32 servo_pulse_us);

void ESC_Speed(uint16_t ccr);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void stm32_delay_ms(void *user, u32 ms)
{
    (void)user;
    HAL_Delay((uint32_t)ms);
}

/*50Hertz pwm*/
//Pulse us 500 => 0 degree
//Pulse us 1500 => 90 degree
//Pulse us 2500 => 180 degree
static inline uint16_t Servo_AngleToPulseUs(uint16_t angle_deg)
{
    if (angle_deg > 180U) angle_deg = 180U;

    /* Linear map: 0..180 -> 500..2500 */
    return (uint16_t)(SERVO_MIN_US + (uint32_t)(2000U * angle_deg) / 180U);
}

static inline void Servo_SetAngle_TIM1(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t angle_deg)
{
    uint16_t pulse_us = Servo_AngleToPulseUs(angle_deg);

    /* Because PSC=167 => 1 tick = 1 us, CCR value equals pulse width in us */
    __HAL_TIM_SET_COMPARE(htim, channel, pulse_us);
}

/* ====== Glue callbacks (HAL -> universal driver) ====== */
static int stm32_i2c_read(void *user, u8 addr7, u8 reg, u8 *data, u16 len)
{
    I2C_HandleTypeDef *hi2c = (I2C_HandleTypeDef*)user;

    if (HAL_I2C_Mem_Read(hi2c,
                         (uint16_t)(addr7 << 1),
                         reg,
                         I2C_MEMADD_SIZE_8BIT,
                         (uint8_t*)data,
                         (uint16_t)len,
                         50) == HAL_OK)
    {
        return 0;
    }

    if (hi2c->ErrorCode == HAL_I2C_ERROR_TIMEOUT)
    {
        I2C1_BusRecover();
        if (HAL_I2C_Mem_Read(hi2c,
                             (uint16_t)(addr7 << 1),
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             (uint8_t*)data,
                             (uint16_t)len,
                             50) == HAL_OK)
        {
            return 0;
        }
    }

    return -1;
}

static int stm32_i2c_write(void *user, u8 addr7, u8 reg, const u8 *data, u16 len)
{
    I2C_HandleTypeDef *hi2c = (I2C_HandleTypeDef*)user;

    if (HAL_I2C_Mem_Write(hi2c,
                          (uint16_t)(addr7 << 1),
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          (uint8_t*)data,
                          (uint16_t)len,
                          50) == HAL_OK)
    {
        return 0;
    }

    if (hi2c->ErrorCode == HAL_I2C_ERROR_TIMEOUT)
    {
        I2C1_BusRecover();
        if (HAL_I2C_Mem_Write(hi2c,
                              (uint16_t)(addr7 << 1),
                              reg,
                              I2C_MEMADD_SIZE_8BIT,
                              (uint8_t*)data,
                              (uint16_t)len,
                              50) == HAL_OK)
        {
            return 0;
        }
    }

    return -1;
}

static void IMU_Init(void)
{
    mpu9250_io_t io;
    mpu9250_status_t st = MPU9250_E_IO;
    u8 addrs[2] = {0x68u, 0x69u};
    u8 i;
    uint8_t who = 0u;

    io.read     = stm32_i2c_read;
    io.write    = stm32_i2c_write;
    io.delay_ms = stm32_delay_ms;
    io.user     = &hi2c1;

    g_imu_ready = 0u;
    g_imu_addr7 = 0u;
    g_imu_init_status = (s32)MPU9250_E_IO;
    g_imu_probe_addr7 = 0u;
    g_imu_whoami = 0u;
    g_imu_probe_error = 0u;
    g_imu_init_step = 0;

    /* Bring-up path: try MPU only first (mag disabled), on both AD0 addresses. */
    for (i = 0u; i < 2u; i++)
    {
        g_imu_init_step = 1;
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addrs[i] << 1), 2u, 5u) != HAL_OK)
        {
            g_imu_probe_error = hi2c1.ErrorCode;
            continue;
        }

        g_imu_probe_addr7 = addrs[i];
        g_imu_init_step = 2;
        if (HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addrs[i] << 1), 0x75u, I2C_MEMADD_SIZE_8BIT, &who, 1u, 20u) == HAL_OK)
        {
            g_imu_whoami = who;
        }
        else
        {
            g_imu_probe_error = hi2c1.ErrorCode;
            continue;
        }

        g_imu_init_step = 3;
        st = mpu9250_init(&g_imu, &io, addrs[i], MPU_FALSE);
        if (st == MPU9250_OK)
        {
            g_imu_ready = 1u;
            g_imu_addr7 = addrs[i];
            g_imu_init_status = 0;
            g_imu_init_step = 10;
            break;
        }
    }

    if (!g_imu_ready)
    {
        g_imu_init_status = (s32)st;
        return;
    }

    /* Optional: configure ranges + filters (these are safe defaults) */
    (void)mpu9250_config(&g_imu,
                        MPU9250_ACCEL_FS_8G,
                        MPU9250_GYRO_FS_2000DPS,
                        3,   /* dlpf */
                        0);  /* smplrt_div */

}

static void I2C1_ScanBus(void)
{
    u8 addr = 0u;
    u8 i = 0u;

    g_i2c_scan_done = 0u;
    g_i2c_found_count = 0u;
    g_i2c_last_error = 0u;
    g_i2c_last_addr = 0u;

    for (i = 0u; i < 16u; i++)
    {
        g_i2c_found_addr[i] = 0u;
    }

    for (addr = 1u; addr < 0x7Fu; addr++)
    {
        HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 2u, 2u);
        if (st == HAL_OK)
        {
            if (g_i2c_found_count < 16u)
            {
                g_i2c_found_addr[g_i2c_found_count] = addr;
            }
            g_i2c_found_count++;
        }
        else if ((hi2c1.ErrorCode != HAL_I2C_ERROR_AF) && (hi2c1.ErrorCode != HAL_I2C_ERROR_NONE))
        {
            g_i2c_last_error = hi2c1.ErrorCode;
            g_i2c_last_addr = addr;
        }
    }

    g_i2c_scan_done = 1u;
}

static void I2C1_BusRecover(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    uint8_t i;

    g_i2c_recover_last_error = hi2c1.ErrorCode;
    g_i2c_recover_count++;

    (void)HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Pin = I2C_RECOVERY_SCL_PIN | I2C_RECOVERY_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(I2C_RECOVERY_SCL_PORT, &GPIO_InitStruct);

    HAL_GPIO_WritePin(I2C_RECOVERY_SDA_PORT, I2C_RECOVERY_SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(I2C_RECOVERY_SCL_PORT, I2C_RECOVERY_SCL_PIN, GPIO_PIN_SET);
    HAL_Delay(1);

    for (i = 0u; i < 9u; i++)
    {
        HAL_GPIO_WritePin(I2C_RECOVERY_SCL_PORT, I2C_RECOVERY_SCL_PIN, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(I2C_RECOVERY_SCL_PORT, I2C_RECOVERY_SCL_PIN, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    HAL_GPIO_WritePin(I2C_RECOVERY_SDA_PORT, I2C_RECOVERY_SDA_PIN, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(I2C_RECOVERY_SCL_PORT, I2C_RECOVERY_SCL_PIN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(I2C_RECOVERY_SDA_PORT, I2C_RECOVERY_SDA_PIN, GPIO_PIN_SET);
    HAL_Delay(1);

    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(I2C_RECOVERY_SCL_PORT, &GPIO_InitStruct);

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        g_i2c_recover_last_error = hi2c1.ErrorCode;
    }
}

static u8 I2C1_ReadReg7(u8 addr7, u8 reg, u8 *out)
{
    if (HAL_I2C_Mem_Read(&hi2c1,
                         (uint16_t)(addr7 << 1),
                         reg,
                         I2C_MEMADD_SIZE_8BIT,
                         out,
                         1u,
                         20u) == HAL_OK)
    {
        return 1u;
    }

    if (hi2c1.ErrorCode == HAL_I2C_ERROR_TIMEOUT)
    {
        I2C1_BusRecover();
        if (HAL_I2C_Mem_Read(&hi2c1,
                             (uint16_t)(addr7 << 1),
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             out,
                             1u,
                             20u) == HAL_OK)
        {
            return 1u;
        }
    }

    g_mag_probe_error = hi2c1.ErrorCode;
    return 0u;
}

static void MAG_Detect(void)
{
    typedef struct
    {
        u8 addr;
        u8 reg;
        u8 expected;
        u8 type;
    } mag_probe_t;

    typedef struct
    {
        u8 reg;
        u8 expected;
    } mag_seq_t;

    static const mag_probe_t k_mag_probes[] =
    {
        {0x0Cu, 0x00u, 0x48u, MAG_TYPE_AK8963},
        {0x0Du, 0x0Du, 0xFFu, MAG_TYPE_QMC5883},
        {0x0Eu, 0x00u, 0x10u, MAG_TYPE_IST8310},
        {0x1Cu, 0x0Fu, 0x3Du, MAG_TYPE_LIS3MDL},
        {0x1Eu, 0x0Fu, 0x3Du, MAG_TYPE_LIS3MDL}
    };

    static const mag_seq_t k_hmc5883_id[] =
    {
        {0x0Au, 0x48u},
        {0x0Bu, 0x34u},
        {0x0Cu, 0x33u}
    };

    u8 id = 0u;
    u8 tmp = 0u;
    u8 first_ready_addr = 0u;
    u8 i;
    u8 j;

    g_mag_present = 0u;
    g_mag_addr7 = 0u;
    g_mag_type = MAG_TYPE_NONE;
    g_mag_whoami = 0u;
    g_mag_whoami_reg = 0u;
    g_mag_probe_error = 0u;

    for (i = 0u; i < (u8)(sizeof(k_mag_probes) / sizeof(k_mag_probes[0])); i++)
    {
        const mag_probe_t *p = &k_mag_probes[i];
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(p->addr << 1), 2u, 5u) != HAL_OK)
        {
            continue;
        }
        if (first_ready_addr == 0u)
        {
            first_ready_addr = p->addr;
        }
        if (I2C1_ReadReg7(p->addr, p->reg, &id) && (id == p->expected))
        {
            g_mag_present = 1u;
            g_mag_addr7 = p->addr;
            g_mag_type = p->type;
            g_mag_whoami = id;
            g_mag_whoami_reg = p->reg;
            return;
        }
    }

    /* HMC5883L ID sequence on 0x1E: 'H','4','3' */
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x1Eu << 1), 2u, 5u) == HAL_OK)
    {
        u8 match = 1u;
        for (j = 0u; j < (u8)(sizeof(k_hmc5883_id) / sizeof(k_hmc5883_id[0])); j++)
        {
            if (!I2C1_ReadReg7(0x1Eu, k_hmc5883_id[j].reg, &tmp) || (tmp != k_hmc5883_id[j].expected))
            {
                match = 0u;
                break;
            }
        }
        if (match)
        {
            g_mag_present = 1u;
            g_mag_addr7 = 0x1Eu;
            g_mag_type = MAG_TYPE_HMC5883;
            g_mag_whoami_reg = 0x0Au;
            g_mag_whoami = 0x48u;
            return;
        }
    }

    if (first_ready_addr != 0u)
    {
        g_mag_present = 1u;
        g_mag_addr7 = first_ready_addr;
        g_mag_type = MAG_TYPE_UNKNOWN;
    }
}

static void IMU_EnableBypass(void)
{
    u8 v = 0u;

    if (!g_imu_ready)
    {
        return;
    }

    if (HAL_I2C_Mem_Read(&hi2c1,
                         (uint16_t)(g_imu_addr7 << 1),
                         MPU_REG_INT_PIN_CFG,
                         I2C_MEMADD_SIZE_8BIT,
                         &v,
                         1u,
                         20u) != HAL_OK)
    {
        g_mag_probe_error = hi2c1.ErrorCode;
        return;
    }

    v |= MPU_INT_PIN_CFG_BYPASS;

    if (HAL_I2C_Mem_Write(&hi2c1,
                          (uint16_t)(g_imu_addr7 << 1),
                          MPU_REG_INT_PIN_CFG,
                          I2C_MEMADD_SIZE_8BIT,
                          &v,
                          1u,
                          20u) != HAL_OK)
    {
        g_mag_probe_error = hi2c1.ErrorCode;
    }
}

static void IMU_AcquireOne(void)
{
    if (!g_imu_ready) return;

    mpu9250_raw_t tmp;
    u32 t = DWT_Cycles();

    if (mpu9250_read_raw(&g_imu, &tmp) == MPU9250_OK)
    {
        u8 next = (u8)(g_raw_idx ^ 1u);

        g_raw_buf[next] = tmp;
        g_ts_cycles[next] = t;

        __disable_irq();
        g_raw_idx = next;
        g_raw_valid = 1;
        g_sample_seq++;
        __enable_irq();
    }
}


static u8 IMU_GetLatest(mpu9250_raw_t *out, u32 *t_us, u32 *seq_out)
{
    if (!g_raw_valid) return 0;

    __disable_irq();
    u8 idx = g_raw_idx;
    u32 seq = g_sample_seq;
    __enable_irq();

    *out = g_raw_buf[idx];
    if (t_us) *t_us = cycles_to_us(g_ts_cycles[idx], g_cpu_hz);
    if (seq_out) *seq_out = seq;

    return 1;
}


static void DWT_Init(void)
{
    /* Enable Trace (TRC) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    /* Reset cycle counter */
    DWT->CYCCNT = 0;

    /* Enable cycle counter */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t DWT_Cycles(void)
{
    return DWT->CYCCNT;
}

static inline u32 cycles_to_us(u32 cycles, u32 cpu_hz)
{
    // us = cycles * 1e6 / cpu_hz
    return (u32)((((unsigned long long)cycles) * 1000000ULL) / ((unsigned long long)cpu_hz));
}

static void Debug_UpdateSnapshot(u32 imu_no_data_count, u32 servo_pulse_us)
{
    u8 i;

    g_dbg.tick_ms = HAL_GetTick();
    g_dbg.imu_last_us = g_last_imu_us;
    g_dbg.imu_ready = g_imu_ready;
    g_dbg.imu_init_status = g_imu_init_status;
    g_dbg.imu_addr7 = g_imu_addr7;
    g_dbg.imu_probe_addr7 = g_imu_probe_addr7;
    g_dbg.imu_whoami = g_imu_whoami;
    g_dbg.imu_probe_error = g_imu_probe_error;
    g_dbg.imu_init_step = g_imu_init_step;

    g_dbg.raw_valid = g_raw_valid;
    g_dbg.raw_idx = g_raw_idx;
    g_dbg.sample_seq = g_sample_seq;
    if (g_raw_valid)
    {
        g_dbg.raw_latest = g_raw_buf[g_raw_idx];
        g_dbg.scaled_latest = g_last_scaled;
    }

    g_dbg.i2c_scan_done = g_i2c_scan_done;
    g_dbg.i2c_found_count = g_i2c_found_count;
    for (i = 0u; i < 16u; i++)
    {
        g_dbg.i2c_found_addr[i] = g_i2c_found_addr[i];
    }
    g_dbg.i2c_last_error = g_i2c_last_error;
    g_dbg.i2c_last_addr = g_i2c_last_addr;
    g_dbg.i2c_recover_count = g_i2c_recover_count;
    g_dbg.i2c_recover_last_error = g_i2c_recover_last_error;
    g_dbg.i2c_error_code = hi2c1.ErrorCode;
    g_dbg.i2c_state = (u32)hi2c1.State;

    g_dbg.mag_present = g_mag_present;
    g_dbg.mag_addr7 = g_mag_addr7;
    g_dbg.mag_type = g_mag_type;
    g_dbg.mag_whoami = g_mag_whoami;
    g_dbg.mag_whoami_reg = g_mag_whoami_reg;
    g_dbg.mag_probe_error = g_mag_probe_error;

    g_dbg.servo_t3_ch2_us = servo_pulse_us;
    g_dbg.esc_t2_ch1_us = __HAL_TIM_GET_COMPARE(&htim2, TIM_CHANNEL_1);
    g_dbg.imu_no_data_count = imu_no_data_count;
}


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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  DWT_Init();
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  Servo_SetAngle_TIM1(&htim1, servo1, 90);
  Servo_SetAngle_TIM1(&htim1, servo2, 90);
  Servo_SetAngle_TIM1(&htim1, servo3, 90);
  Servo_SetAngle_TIM1(&htim1, servo4, 90);
  ESC_Speed(0);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, MG90_MID_US);

  I2C1_BusRecover();
  I2C1_ScanBus();
  IMU_Init();
  IMU_EnableBypass();
  I2C1_ScanBus();
  MAG_Detect();
  Debug_UpdateSnapshot(0u, MG90_MID_US);
  HAL_Delay(50);
  uint32_t imu_last_ms = HAL_GetTick();
  uint32_t servo_last_ms = imu_last_ms;
  uint32_t led_last_ms = imu_last_ms;
  uint32_t imu_reinit_last_ms = imu_last_ms;
  uint32_t servo_pulse_us = MG90_MIN_US;
  uint32_t imu_no_data_count = 0u;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t now_ms = HAL_GetTick();

      if (g_imu_ready && (g_imu_init_status == 0) && ((now_ms - servo_last_ms) >= SERVO_TOGGLE_PERIOD_MS))
      {
          servo_last_ms = now_ms;
          if (servo_pulse_us == MG90_MIN_US) servo_pulse_us = MG90_MAX_US;
          else servo_pulse_us = MG90_MIN_US;
          __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, servo_pulse_us);
      }

      if ((now_ms - led_last_ms) >= LED_BLINK_PERIOD_MS)
      {
          led_last_ms = now_ms;
          HAL_GPIO_TogglePin(DISC1_LED_PORT, DISC1_LED_PIN);
      }

      if ((now_ms - imu_last_ms) >= IMU_POLL_PERIOD_MS)
      {
          imu_last_ms = now_ms;
          IMU_AcquireOne();

          mpu9250_raw_t raw;
          if (IMU_GetLatest(&raw, &g_last_imu_us, NULL))
          {
              imu_no_data_count = 0u;
              mpu9250_convert_scaled(&g_imu, &raw, &g_last_scaled);
          }
          else if (imu_no_data_count < 0xFFFFFFFFu)
          {
              imu_no_data_count++;
          }
      }

      if ((!g_imu_ready || (imu_no_data_count > IMU_NO_DATA_LIMIT)) &&
          ((now_ms - imu_reinit_last_ms) >= IMU_REINIT_PERIOD_MS))
      {
          imu_reinit_last_ms = now_ms;
          I2C1_BusRecover();
          IMU_Init();
          IMU_EnableBypass();
          I2C1_ScanBus();
          MAG_Detect();
          imu_no_data_count = 0u;
          servo_pulse_us = MG90_MID_US;
          __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, servo_pulse_us);
      }
      Debug_UpdateSnapshot(imu_no_data_count, servo_pulse_us);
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
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  hi2c1.Init.ClockSpeed = 50000;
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
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 168-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 20000-1;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 168-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 2000-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 84-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 20000-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pins : PD12 PD13 PD14 PD15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void ESC_Speed(uint16_t ccr) // accepts values between 0 - ARR
{
    if (ccr > TIM2_ARR) ccr = TIM2_ARR;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, ccr);
}

/* USER CODE END 4 */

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
