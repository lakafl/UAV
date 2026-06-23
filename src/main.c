#include "stm32f4xx_hal.h"
#include "nrf24l01.h"
#include "motor.h"
#include <string.h>

#define LED_GPIO_PORT       GPIOA
#define LED_GPIO_PIN        GPIO_PIN_1
#define LED_ACTIVE_LOW      1

#define FAILSAFE_TIMEOUT_MS 500u
#define STICK_DEADBAND      20
#define ARM_THR_MIN          1050
#define ARM_YAW_LEFT         1100
#define ARM_YAW_RIGHT        1900
#define MOTOR_IDLE_US        1070u

/* ---- X-quad layout (top view) ----
 *       Forward ↑
 *   M3(CCW)     M1(CW)
 *       \       /
 *        ×───×
 *       /     \
 *   M2(CW)      M4(CCW)
 *
 * Mode 2 / 美国手:
 *   Left  stick V: THR   Right stick V: PIT
 *   Left  stick H: YAW   Right stick H: ROL
 *
 * Mixing:
 *   M1 = THR + YAW - PITCH + ROLL
 *   M2 = THR + YAW + PITCH - ROLL
 *   M3 = THR - YAW - PITCH - ROLL
 *   M4 = THR - YAW + PITCH + ROLL
 *
 * Arm:   throttle min + yaw full left  (内八字)
 * Disarm: throttle min + yaw full right (外八字)
 * ---------------------------------------------------------------- */

static volatile uint32_t g_ms_ticks   = 0u;
static volatile uint32_t g_last_rx_ms = 0u;

typedef struct {
    int16_t thr, yaw, rol, pit;
    int16_t aux1, aux2, aux3, aux4, aux5, aux6;
} rc_channels_t;

static rc_channels_t g_rc        = {0};
static uint8_t       g_armed     = 0u;
static uint32_t      g_frame_cnt = 0u;

void SysTick_Handler(void)
{
    g_ms_ticks++;
    HAL_IncTick();
}

static void Delay_ms(uint32_t ms)
{
    uint32_t start = g_ms_ticks;
    while ((g_ms_ticks - start) < ms) { }
}

/* ---- System clock: HSI 16 MHz → PLL → 168 MHz ---- */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState       = RCC_HSI_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM       = 16u;
    osc.PLL.PLLN       = 336u;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 7u;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                          RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5);
}

/* ---- LED ---- */
static void LED_Init(void)
{
    GPIO_InitTypeDef io = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    io.Pin   = LED_GPIO_PIN;
    io.Mode  = GPIO_MODE_OUTPUT_PP;
    io.Pull  = GPIO_PULLUP;
    io.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_PORT, &io);
}
static void LED_On(void)
{
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_SET);
#endif
}
static void LED_Off(void)
{
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED_GPIO_PIN, GPIO_PIN_RESET);
#endif
}
static void LED_Toggle(void) { HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_GPIO_PIN); }
static void Error_Blink_Forever(void)
    { while (1) { LED_Toggle(); Delay_ms(100u); } }
static void LED_Flash(uint8_t n, uint32_t ms)
    { for (uint8_t i = 0u; i < n; i++) { LED_On(); Delay_ms(ms); LED_Off(); Delay_ms(ms); } }

/* ---- RC parser ---- */
static int16_t BE16(const uint8_t *p)
    { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }

static uint8_t Parse_RC_Frame(const uint8_t *buf, uint8_t len)
{
    uint8_t i, sum = 0u;
    if (len < 25u) return 0u;
    for (i = 0u; i < 24u; i++) sum += buf[i];
    if (sum != buf[24u]) return 0u;
    if (buf[0] != 0xAAu || buf[1] != 0xAFu || buf[2] != 0x03u) return 0u;
    if (buf[3] < 20u) return 0u;

    g_rc.thr  = BE16(&buf[4]);
    g_rc.yaw  = BE16(&buf[6]);
    g_rc.rol  = BE16(&buf[8]);
    g_rc.pit  = BE16(&buf[10]);
    g_rc.aux1 = BE16(&buf[12]);
    g_rc.aux2 = BE16(&buf[14]);
    g_rc.aux3 = BE16(&buf[16]);
    g_rc.aux4 = BE16(&buf[18]);
    g_rc.aux5 = BE16(&buf[20]);
    g_rc.aux6 = BE16(&buf[22]);
    return 1u;
}

/* ---- Deadband ---- */
static int16_t deadband(int16_t val)
{
    if (val > (1500 + STICK_DEADBAND)) return val - 1500;
    if (val < (1500 - STICK_DEADBAND)) return val - 1500;
    return 0;
}

/* ---- Arm / Disarm ---- */
static void Update_ARM_State(void)
{
    if (g_armed)
    {
        if (g_rc.thr < ARM_THR_MIN && g_rc.yaw > ARM_YAW_RIGHT)
            { g_armed = 0u; Motor_StopAll(); }
    }
    else
    {
        if (g_rc.thr < ARM_THR_MIN && g_rc.yaw < ARM_YAW_LEFT)
        {
            g_armed = 1u;
            Motor_SetAllPulses(MOTOR_IDLE_US, MOTOR_IDLE_US,
                               MOTOR_IDLE_US, MOTOR_IDLE_US);
        }
    }
}

/* ---- X-quad mixer ---- */
static void Mix_And_Output(void)
{
    int32_t m1, m2, m3, m4;
    int32_t t = g_rc.thr;
    int32_t y = deadband(g_rc.yaw);
    int32_t p = deadband(g_rc.pit);
    int32_t r = deadband(g_rc.rol);

    m1 = t + y - p + r;
    m2 = t + y + p - r;
    m3 = t - y - p - r;
    m4 = t - y + p + r;

    if (m1 < MOTOR_IDLE_US) m1 = MOTOR_IDLE_US;
    if (m2 < MOTOR_IDLE_US) m2 = MOTOR_IDLE_US;
    if (m3 < MOTOR_IDLE_US) m3 = MOTOR_IDLE_US;
    if (m4 < MOTOR_IDLE_US) m4 = MOTOR_IDLE_US;
    if (m1 > 2000) m1 = 2000;
    if (m2 > 2000) m2 = 2000;
    if (m3 > 2000) m3 = 2000;
    if (m4 > 2000) m4 = 2000;

    Motor_SetAllPulses((uint16_t)m1, (uint16_t)m2,
                       (uint16_t)m3, (uint16_t)m4);
}

/* ================================================================== */
int main(void)
{
    uint8_t rx_buf[NRF24_PAYLOAD_WIDTH];
    uint8_t ack_buf[NRF24_PAYLOAD_WIDTH];
    uint32_t last_blink_ms;

    HAL_Init();
    SystemClock_Config();
    SystemCoreClockUpdate();
    SysTick_Config(SystemCoreClock / 1000u);

    LED_Init();
    LED_Off();

    NRF24_Init();
    if (NRF24_Check() != 0u) Error_Blink_Forever();
    NRF24_RX_Mode();

    Motor_Init();
    Motor_StopAll();

    ANO_BuildStatusFrame(ack_buf, 0u, 1u, 0u, 0u, 0u);
    NRF24_LoadAckPayload(ack_buf, NRF24_PAYLOAD_WIDTH);

    if (nrf_diag_feature_ok)
        LED_Flash(1u, 150u);
    else
        LED_Flash(2u, 150u);

    last_blink_ms = g_ms_ticks;

    while (1)
    {
        if (NRF24_DataReady() != 0u)
        {
            NRF24_ReadPayload(rx_buf, NRF24_PAYLOAD_WIDTH);
            g_last_rx_ms = g_ms_ticks;

            if (Parse_RC_Frame(rx_buf, NRF24_PAYLOAD_WIDTH))
            {
                g_frame_cnt++;
                Update_ARM_State();
                if (g_armed) Mix_And_Output();
                else         Motor_StopAll();
            }

            ANO_BuildStatusFrame(ack_buf, 0u, 1u,
                                 (uint8_t)(g_frame_cnt & 0xFFu), 0u, 0u);
            NRF24_LoadAckPayload(ack_buf, NRF24_PAYLOAD_WIDTH);
        }

        if ((g_ms_ticks - g_last_rx_ms) > FAILSAFE_TIMEOUT_MS)
            { Motor_StopAll(); g_armed = 0u; LED_Off(); }
        else if (g_armed)
            LED_On();
        else if ((g_ms_ticks - last_blink_ms) > 250u)
            { LED_Toggle(); last_blink_ms = g_ms_ticks; }
    }
}
