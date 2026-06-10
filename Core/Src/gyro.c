#include "gyro.h"
#include "usart.h"

#include <math.h>
#include <stdint.h>

#define I2C_DEV I2C1
#define I2C_TIMEOUT 200000UL

#define I2C1_APB_MHZ 42U
#define I2C1_SPEED_HZ 100000UL

#define I2C_SCL_PIN 8U
#define I2C_SDA_PIN 9U
#define I2C_SCL_MASK (1U << I2C_SCL_PIN)
#define I2C_SDA_MASK (1U << I2C_SDA_PIN)

#define GYRO_Z_SIGN (+1.0f)
#define GZ_FAST_ALPHA 0.70f
#define GZ_SLOW_ALPHA 0.96f
#define BIAS_ADAPT_THR_DPS 1.5f
#define BIAS_ADAPT_GAIN 0.002f
#define MAX_DT_SEC 0.2f

volatile uint8_t g_turn_active = 0;
volatile uint8_t g_mpu_last_ok = 0;

volatile float g_yaw_unwrap_deg = 0.0f;
volatile float g_yaw_deg = 0.0f;
volatile float g_gz_dps = 0.0f;
volatile float g_gz_fast_dps = 0.0f;
volatile float g_gz_slow_dps = 0.0f;

extern volatile uint32_t g_msTicks;

static uint8_t s_gyro_ready = 0;
static float s_bias_z_dps = 0.0f;
static uint32_t s_last_ms = 0;

static void short_delay(volatile uint32_t ticks)
{
    while (ticks--)
    {
        __NOP();
    }
}

static float wrap180(float a)
{
    while (a > 180.0f)
        a -= 360.0f;
    while (a < -180.0f)
        a += 360.0f;
    return a;
}

static void I2C_ClearErrors(void)
{
    uint32_t err = I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF |
                   I2C_SR1_OVR | I2C_SR1_TIMEOUT;
    I2C_DEV->SR1 &= ~err;
}

static void I2C1_PeripheralReset(void)
{
    CLEAR_BIT(I2C1->CR1, I2C_CR1_PE);
    SET_BIT(RCC->APB1RSTR, RCC_APB1RSTR_I2C1RST);
    short_delay(1000U);
    CLEAR_BIT(RCC->APB1RSTR, RCC_APB1RSTR_I2C1RST);
    short_delay(1000U);
}

static void I2C1_GPIOBusClear(void)
{
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN);
    (void)RCC->AHB1ENR;

    MODIFY_REG(GPIOB->MODER,
               GPIO_MODER_MODE8_Msk | GPIO_MODER_MODE9_Msk,
               GPIO_MODER_MODE8_0 | GPIO_MODER_MODE9_0);
    SET_BIT(GPIOB->OTYPER, GPIO_OTYPER_OT8 | GPIO_OTYPER_OT9);
    MODIFY_REG(GPIOB->OSPEEDR,
               GPIO_OSPEEDR_OSPEED8_Msk | GPIO_OSPEEDR_OSPEED9_Msk,
               GPIO_OSPEEDR_OSPEED8_Msk | GPIO_OSPEEDR_OSPEED9_Msk);
    MODIFY_REG(GPIOB->PUPDR,
               GPIO_PUPDR_PUPD8_Msk | GPIO_PUPDR_PUPD9_Msk,
               GPIO_PUPDR_PUPD8_0 | GPIO_PUPDR_PUPD9_0);

    GPIOB->BSRR = I2C_SCL_MASK | I2C_SDA_MASK;
    short_delay(5000U);

    for (uint8_t i = 0; i < 18U; i++)
    {
        GPIOB->BSRR = (I2C_SCL_MASK << 16);
        short_delay(2500U);
        GPIOB->BSRR = I2C_SCL_MASK;
        short_delay(2500U);

        if ((GPIOB->IDR & I2C_SDA_MASK) && (GPIOB->IDR & I2C_SCL_MASK))
            break;
    }

    GPIOB->BSRR = (I2C_SDA_MASK << 16);
    short_delay(2500U);
    GPIOB->BSRR = I2C_SCL_MASK;
    short_delay(2500U);
    GPIOB->BSRR = I2C_SDA_MASK;
    short_delay(2500U);
}

static void I2C1_GPIOAfInit(void)
{
    MODIFY_REG(GPIOB->MODER,
               GPIO_MODER_MODE8_Msk | GPIO_MODER_MODE9_Msk,
               GPIO_MODER_MODE8_1 | GPIO_MODER_MODE9_1);
    SET_BIT(GPIOB->OTYPER, GPIO_OTYPER_OT8 | GPIO_OTYPER_OT9);
    MODIFY_REG(GPIOB->OSPEEDR,
               GPIO_OSPEEDR_OSPEED8_Msk | GPIO_OSPEEDR_OSPEED9_Msk,
               GPIO_OSPEEDR_OSPEED8_Msk | GPIO_OSPEEDR_OSPEED9_Msk);
    MODIFY_REG(GPIOB->PUPDR,
               GPIO_PUPDR_PUPD8_Msk | GPIO_PUPDR_PUPD9_Msk,
               GPIO_PUPDR_PUPD8_0 | GPIO_PUPDR_PUPD9_0);
    MODIFY_REG(GPIOB->AFR[1],
               GPIO_AFRH_AFSEL8_Msk | GPIO_AFRH_AFSEL9_Msk,
               (4U << GPIO_AFRH_AFSEL8_Pos) |
                   (4U << GPIO_AFRH_AFSEL9_Pos));
}

static void I2C1_RegisterInit(void)
{
    I2C1->CR1 = 0;
    I2C1->CR2 = I2C1_APB_MHZ;
    I2C1->OAR1 = 0;
    I2C1->OAR2 = 0;
    I2C1->CCR = (I2C1_APB_MHZ * 1000000UL) / (2UL * I2C1_SPEED_HZ);
    if (I2C1->CCR < 4U)
        I2C1->CCR = 4U;
    I2C1->TRISE = I2C1_APB_MHZ + 1U;
    I2C1->CR1 = I2C_CR1_ACK | I2C_CR1_PE;
}

static void I2C1_RecoverAndInit(void)
{
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN);
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_I2C1EN);
    (void)RCC->APB1ENR;

    I2C1_GPIOBusClear();
    I2C1_PeripheralReset();
    I2C1_GPIOAfInit();
    I2C1_RegisterInit();
    I2C_ClearErrors();
}

void GY521_I2C1_Init(void)
{
    I2C1_RecoverAndInit();

    USART_Print("I2C1 init SR1=");
    USART_PrintHex(I2C1->SR1);
    USART_Print(" SR2=");
    USART_PrintHex(I2C1->SR2);
    USART_Print(" PB8=");
    USART_PrintInt((GPIOB->IDR & I2C_SCL_MASK) ? 1 : 0);
    USART_Print(" PB9=");
    USART_PrintlnInt((GPIOB->IDR & I2C_SDA_MASK) ? 1 : 0);
}

static uint8_t I2C_WaitSR1(uint32_t flag)
{
    uint32_t t = 0;
    while (!(I2C_DEV->SR1 & flag))
    {
        if (I2C_DEV->SR1 & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF |
                            I2C_SR1_OVR | I2C_SR1_TIMEOUT))
            return 0;
        if (t++ > I2C_TIMEOUT)
            return 0;
    }
    return 1;
}

static uint8_t I2C_Start(void)
{
    if (I2C_DEV->SR2 & I2C_SR2_BUSY)
        I2C1_RecoverAndInit();

    I2C_ClearErrors();
    I2C_DEV->CR1 |= I2C_CR1_START;

    if (!I2C_WaitSR1(I2C_SR1_SB))
    {
        USART_Print("I2C timeout SB, SR1=");
        USART_PrintHex(I2C_DEV->SR1);
        USART_Print(" SR2=");
        USART_PrintlnHex(I2C_DEV->SR2);
        return 0;
    }
    return 1;
}

static uint8_t I2C_WriteReg(uint8_t reg, uint8_t data)
{
    if (!I2C_Start())
        goto error;

    I2C_DEV->DR = (MPU6050_ADDR << 1);
    if (!I2C_WaitSR1(I2C_SR1_ADDR))
        goto error;
    (void)I2C_DEV->SR1;
    (void)I2C_DEV->SR2;

    if (!I2C_WaitSR1(I2C_SR1_TXE))
        goto error;
    I2C_DEV->DR = reg;

    if (!I2C_WaitSR1(I2C_SR1_TXE))
        goto error;
    I2C_DEV->DR = data;

    if (!I2C_WaitSR1(I2C_SR1_BTF))
        goto error;

    I2C_DEV->CR1 |= I2C_CR1_STOP;
    g_mpu_last_ok = 1;
    return 1;

error:
    I2C_DEV->CR1 |= I2C_CR1_STOP;
    g_mpu_last_ok = 0;
    USART_Print("I2C_WriteReg ERROR SR1=");
    USART_PrintHex(I2C_DEV->SR1);
    USART_Print(" SR2=");
    USART_PrintlnHex(I2C_DEV->SR2);
    I2C_ClearErrors();
    return 0;
}

static uint8_t I2C_Read1(uint8_t reg, uint8_t *val)
{
    if (!val)
        return 0;

    if (!I2C_Start())
        goto error;

    I2C_DEV->DR = (MPU6050_ADDR << 1);
    if (!I2C_WaitSR1(I2C_SR1_ADDR))
        goto error;
    (void)I2C_DEV->SR1;
    (void)I2C_DEV->SR2;

    if (!I2C_WaitSR1(I2C_SR1_TXE))
        goto error;
    I2C_DEV->DR = reg;

    if (!I2C_WaitSR1(I2C_SR1_BTF))
        goto error;

    I2C_DEV->CR1 |= I2C_CR1_START;
    if (!I2C_WaitSR1(I2C_SR1_SB))
        goto error;

    I2C_DEV->DR = (MPU6050_ADDR << 1) | 1U;
    if (!I2C_WaitSR1(I2C_SR1_ADDR))
        goto error;

    I2C_DEV->CR1 &= ~I2C_CR1_ACK;
    __disable_irq();
    (void)I2C_DEV->SR1;
    (void)I2C_DEV->SR2;
    I2C_DEV->CR1 |= I2C_CR1_STOP;
    __enable_irq();

    if (!I2C_WaitSR1(I2C_SR1_RXNE))
        goto error_after_stop;

    *val = (uint8_t)I2C_DEV->DR;
    I2C_DEV->CR1 |= I2C_CR1_ACK;
    g_mpu_last_ok = 1;
    return 1;

error:
    I2C_DEV->CR1 |= I2C_CR1_STOP;

error_after_stop:
    I2C_DEV->CR1 |= I2C_CR1_ACK;
    g_mpu_last_ok = 0;
    I2C_ClearErrors();
    return 0;
}

void MPU6050_Init(void)
{
    USART_Println("MPU6050_Init: start");

    if (!I2C_WriteReg(MPU6050_REG_PWR_MGMT_1, MPU6050_DEVICE_RESET))
    {
        USART_Println("MPU6050_Init: reset write failed");
        return;
    }

    short_delay(500000U);

    if (!I2C_WriteReg(MPU6050_REG_PWR_MGMT_1, MPU6050_CLOCK_PLL_XGYRO))
        return;
    if (!I2C_WriteReg(MPU6050_REG_CONFIG, 0x03))
        return;
    if (!I2C_WriteReg(MPU6050_REG_SMPLRT_DIV, MPU6050_SMPLRT_7DIV))
        return;
    if (!I2C_WriteReg(MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_CONFIG_2000))
        return;
    if (!I2C_WriteReg(MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_CONFIG_8G))
        return;
    if (!I2C_WriteReg(MPU6050_REG_INT_PIN_CFG, 0x00))
        return;
    (void)I2C_WriteReg(MPU6050_REG_INT_ENABLE, MPU6050_INT_DATA_RDY);
}

uint8_t MPU6050_ReadWhoAmI(void)
{
    uint8_t id = 0;

    if (!I2C_Read1(MPU6050_REG_WHO_AM_I, &id))
    {
        USART_Println("MPU6050_ReadWhoAmI: I2C_Read failed");
        return 0;
    }

    USART_Print("WHO_AM_I = ");
    USART_PrintlnHex(id);
    return id;
}

void MPU6050_ReadRaw(int16_t accel[3], int16_t gyro[3], int16_t *temp)
{
    uint8_t buf[14];
    uint8_t ok = 1;

    for (uint8_t i = 0; i < 14U; i++)
    {
        if (!I2C_Read1((uint8_t)(MPU6050_REG_ACCEL_XOUT_H + i), &buf[i]))
        {
            ok = 0;
            break;
        }
    }

    if (!ok)
    {
        g_mpu_last_ok = 0;
        return;
    }

    if (accel)
    {
        accel[0] = (int16_t)((buf[0] << 8) | buf[1]);
        accel[1] = (int16_t)((buf[2] << 8) | buf[3]);
        accel[2] = (int16_t)((buf[4] << 8) | buf[5]);
    }
    if (temp)
        *temp = (int16_t)((buf[6] << 8) | buf[7]);
    if (gyro)
    {
        gyro[0] = (int16_t)((buf[8] << 8) | buf[9]);
        gyro[1] = (int16_t)((buf[10] << 8) | buf[11]);
        gyro[2] = (int16_t)((buf[12] << 8) | buf[13]);
    }

    g_mpu_last_ok = 1;
}

uint8_t MPU6050_ReadGyroZRaw(int16_t *gz_raw)
{
    uint8_t hi = 0, lo = 0;

    if (!gz_raw)
        return 0;
    if (!I2C_Read1(MPU6050_REG_GYRO_ZOUT_H, &hi))
        return 0;
    if (!I2C_Read1(MPU6050_REG_GYRO_ZOUT_L, &lo))
        return 0;

    *gz_raw = (int16_t)((hi << 8) | lo);
    g_mpu_last_ok = 1;
    return 1;
}

float MPU6050_AccelLSB_to_g(int16_t raw)
{
    return (float)raw / 4096.0f;
}

float MPU6050_GyroLSB_to_dps(int16_t raw)
{
    return (float)raw / 16.4f;
}

float MPU6050_TempLSB_to_C(int16_t raw)
{
    return 36.53f + (float)raw / 340.0f;
}

void MPU6050_CalibrateGyro(float *bias_x, float *bias_y, float *bias_z, uint16_t samples)
{
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    int16_t accel[3], gyro[3], temp;

    uint16_t n = samples;
    if (n < 100U)
        n = 100U;

    for (uint16_t i = 0; i < n; i++)
    {
        MPU6050_ReadRaw(accel, gyro, &temp);
        if (g_mpu_last_ok)
        {
            sum_x += gyro[0];
            sum_y += gyro[1];
            sum_z += gyro[2];
        }
        short_delay(2000U);
    }

    if (bias_x)
        *bias_x = MPU6050_GyroLSB_to_dps((int16_t)(sum_x / (int32_t)n));
    if (bias_y)
        *bias_y = MPU6050_GyroLSB_to_dps((int16_t)(sum_y / (int32_t)n));
    if (bias_z)
        *bias_z = MPU6050_GyroLSB_to_dps((int16_t)(sum_z / (int32_t)n));
}

uint8_t Gyro_IsReady(void)
{
    return s_gyro_ready;
}

float Gyro_GetBiasZ(void)
{
    return s_bias_z_dps;
}

void Gyro_ResetYaw(float yaw_deg)
{
    g_yaw_deg = wrap180(yaw_deg);
    g_yaw_unwrap_deg = yaw_deg;
    g_gz_dps = 0.0f;
    g_gz_fast_dps = 0.0f;
    g_gz_slow_dps = 0.0f;
    s_last_ms = g_msTicks;
}

void Gyro_Init(void)
{
    s_gyro_ready = 0;
    g_mpu_last_ok = 0;
    USART_Println("Gyro init...");

    for (uint8_t attempt = 1U; attempt <= 3U; attempt++)
    {
        USART_Print("Gyro attempt ");
        USART_PrintlnInt(attempt);

        GY521_I2C1_Init();
        MPU6050_Init();

        uint8_t id = MPU6050_ReadWhoAmI();
        if (id == 0x68U)
        {
            s_gyro_ready = 1;
            break;
        }

        USART_Print("WHO_AM_I error: ");
        USART_PrintlnHex(id);
        short_delay(500000U);
    }

    if (!s_gyro_ready)
    {
        USART_Println("Gyro unavailable, continue without yaw");
        Gyro_ResetYaw(0.0f);
        return;
    }

    USART_Println("Gyro calibration (keep still)...");

    float sum = 0.0f;
    int count = 0;
    uint32_t t0 = g_msTicks;
    uint32_t last = t0;

    while ((uint32_t)(g_msTicks - t0) < 2500U)
    {
        if ((uint32_t)(g_msTicks - last) < 5U)
            continue;
        last += 5U;

        int16_t gz_raw = 0;
        if (MPU6050_ReadGyroZRaw(&gz_raw))
        {
            sum += MPU6050_GyroLSB_to_dps(gz_raw) * GYRO_Z_SIGN;
            count++;
        }
    }

    if (count < 20)
    {
        USART_Println("Gyro calibration failed, continue without yaw");
        s_gyro_ready = 0;
        Gyro_ResetYaw(0.0f);
        return;
    }

    s_bias_z_dps = sum / (float)count;

    USART_Print("Gyro Z bias = ");
    USART_PrintFloat(s_bias_z_dps, 4);
    USART_Println(" dps");

    Gyro_ResetYaw(0.0f);
}

void Gyro_Update(void)
{
    uint32_t now = g_msTicks;
    uint32_t dt_ms = now - s_last_ms;
    if (dt_ms == 0U)
        return;

    s_last_ms = now;

    if (!s_gyro_ready)
    {
        g_mpu_last_ok = 0;
        return;
    }

    float dt = (float)dt_ms * 0.001f;
    if (dt > MAX_DT_SEC)
        dt = MAX_DT_SEC;

    int16_t gz_raw = 0;
    if (!MPU6050_ReadGyroZRaw(&gz_raw))
    {
        g_mpu_last_ok = 0;
        return;
    }

    float raw_dps = MPU6050_GyroLSB_to_dps(gz_raw) * GYRO_Z_SIGN;
    float gz = raw_dps - s_bias_z_dps;
    g_gz_dps = gz;

    if (!g_turn_active && fabsf(gz) < BIAS_ADAPT_THR_DPS)
        s_bias_z_dps += BIAS_ADAPT_GAIN * gz;

    g_gz_fast_dps =
        GZ_FAST_ALPHA * g_gz_fast_dps +
        (1.0f - GZ_FAST_ALPHA) * gz;

    g_gz_slow_dps =
        GZ_SLOW_ALPHA * g_gz_slow_dps +
        (1.0f - GZ_SLOW_ALPHA) * gz;

    g_yaw_unwrap_deg += g_gz_slow_dps * dt;
    g_yaw_deg = wrap180(g_yaw_unwrap_deg);
}
