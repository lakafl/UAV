#include "nrf24l01.h"

/* Must match the ANO remote controller TX address */
static const uint8_t nrf24_rx_addr[NRF24_ADDRESS_WIDTH] =
{
    0xAAu, 0xBBu, 0xCCu, 0x00u, 0x01u
};

static SPI_HandleTypeDef hspi2;

/* ---- global diagnostics ---- */
volatile uint8_t nrf_diag_feature_ok = 0u;   /* FEATURE reg reads back correctly */
volatile uint8_t nrf_diag_activated   = 0u;   /* ACTIVATE command accepted      */

static void NRF24_Delay(volatile uint32_t count)
{
    while (count--) { __NOP(); }
}

static void NRF24_CE_Low(void)
{
    HAL_GPIO_WritePin(NRF24_CE_GPIO_PORT, NRF24_CE_PIN, GPIO_PIN_RESET);
}

static void NRF24_CE_High(void)
{
    HAL_GPIO_WritePin(NRF24_CE_GPIO_PORT, NRF24_CE_PIN, GPIO_PIN_SET);
}

static void NRF24_CSN_Low(void)
{
    HAL_GPIO_WritePin(NRF24_CSN_GPIO_PORT, NRF24_CSN_PIN, GPIO_PIN_RESET);
}

static void NRF24_CSN_High(void)
{
    HAL_GPIO_WritePin(NRF24_CSN_GPIO_PORT, NRF24_CSN_PIN, GPIO_PIN_SET);
}

static uint8_t NRF24_SPI_RW(uint8_t data)
{
    uint32_t timeout;

    timeout = 0xFFFFu;
    while ((hspi2.Instance->SR & SPI_FLAG_TXE) == 0u)
    {
        if (timeout-- == 0u) return 0xFFu;
    }

    *(volatile uint8_t *)&hspi2.Instance->DR = data;

    timeout = 0xFFFFu;
    while ((hspi2.Instance->SR & SPI_FLAG_RXNE) == 0u)
    {
        if (timeout-- == 0u) return 0xFFu;
    }

    return (uint8_t)(*(volatile uint8_t *)&hspi2.Instance->DR);
}

static uint8_t NRF24_WriteBuf(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t status, i;
    NRF24_CSN_Low();
    status = NRF24_SPI_RW(NRF24_CMD_W_REGISTER | (reg & NRF24_CMD_REGISTER_MASK));
    for (i = 0u; i < len; i++) NRF24_SPI_RW(buf[i]);
    NRF24_CSN_High();
    return status;
}

static uint8_t NRF24_ReadBuf(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t status, i;
    NRF24_CSN_Low();
    status = NRF24_SPI_RW(NRF24_CMD_R_REGISTER | (reg & NRF24_CMD_REGISTER_MASK));
    for (i = 0u; i < len; i++) buf[i] = NRF24_SPI_RW(NRF24_CMD_NOP);
    NRF24_CSN_High();
    return status;
}

static void NRF24_FlushRX(void)
{
    NRF24_CSN_Low(); NRF24_SPI_RW(NRF24_CMD_FLUSH_RX); NRF24_CSN_High();
}

static void NRF24_FlushTX(void)
{
    NRF24_CSN_Low(); NRF24_SPI_RW(NRF24_CMD_FLUSH_TX); NRF24_CSN_High();
}

/*
 * Try to activate NRF24L01+ enhanced features.
 * Returns 1 if FEATURE register is writable (chip supports enhanced mode),
 *         0 if it appears to be a legacy / clone chip.
 */
static uint8_t NRF24_ActivateEnhanced(void)
{
    uint8_t dummy, feat_before, feat_after;

    /* Read FEATURE register before activation (should be 0x00 on legacy) */
    feat_before = NRF24_ReadReg(NRF24_REG_FEATURE);

    /* ACTIVATE command */
    NRF24_CSN_Low();
    NRF24_SPI_RW(NRF24_CMD_ACTIVATE);   /* 0x50 */
    NRF24_SPI_RW(0x73u);                /* activation key */
    NRF24_CSN_High();

    /* Small settling delay */
    NRF24_Delay(5000u);

    /* Try to write FEATURE register */
    NRF24_WriteReg(NRF24_REG_FEATURE, 0x06u);
    feat_after = NRF24_ReadReg(NRF24_REG_FEATURE);

    if (feat_after == 0x06u)
    {
        nrf_diag_feature_ok = 1u;
        nrf_diag_activated   = 1u;
        return 1u;
    }
    else
    {
        /* FEATURE not writable — legacy / clone chip.
         * Fall back: write DYNPD anyway (some clones accept it). */
        NRF24_WriteReg(NRF24_REG_DYNPD, 0x01u);
        dummy = NRF24_ReadReg(NRF24_REG_DYNPD);
        if (dummy == 0x01u)
        {
            /* DYNPD works → maybe FEATURE partially works */
            nrf_diag_feature_ok = 1u;
        }
        else
        {
            nrf_diag_feature_ok = 0u;
        }
        nrf_diag_activated = 0u;
        return 0u;
    }
}

static void NRF24_GPIO_SPI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();

    /* CE (PB10) and CSN (PB12) as push-pull outputs */
    GPIO_InitStruct.Pin   = NRF24_CE_PIN | NRF24_CSN_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(NRF24_CE_GPIO_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(NRF24_CSN_GPIO_PORT, NRF24_CSN_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(NRF24_CE_GPIO_PORT, NRF24_CE_PIN, GPIO_PIN_RESET);

    /* IRQ (PB11) as input with pull-up */
    GPIO_InitStruct.Pin  = NRF24_IRQ_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(NRF24_IRQ_GPIO_PORT, &GPIO_InitStruct);

    /* SPI2 pins (PB13-SCK, PB14-MISO, PB15-MOSI) */
    GPIO_InitStruct.Pin       = NRF24_SPI_SCK_PIN | NRF24_SPI_MISO_PIN | NRF24_SPI_MOSI_PIN;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(NRF24_SPI_GPIO_PORT, &GPIO_InitStruct);

    /* SPI2 config */
    hspi2.Instance               = NRF24_SPI;
    hspi2.Init.Mode              = SPI_MODE_MASTER;
    hspi2.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi2.Init.NSS               = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial     = 7;
    HAL_SPI_Init(&hspi2);
    __HAL_SPI_ENABLE(&hspi2);
}

void NRF24_Init(void)
{
    NRF24_GPIO_SPI_Init();
    NRF24_CE_Low();
    NRF24_CSN_High();
    NRF24_Delay(100000u);
}

uint8_t NRF24_ReadReg(uint8_t reg)
{
    uint8_t value;
    NRF24_CSN_Low();
    NRF24_SPI_RW(NRF24_CMD_R_REGISTER | (reg & NRF24_CMD_REGISTER_MASK));
    value = NRF24_SPI_RW(NRF24_CMD_NOP);
    NRF24_CSN_High();
    return value;
}

void NRF24_WriteReg(uint8_t reg, uint8_t value)
{
    NRF24_CSN_Low();
    NRF24_SPI_RW(NRF24_CMD_W_REGISTER | (reg & NRF24_CMD_REGISTER_MASK));
    NRF24_SPI_RW(value);
    NRF24_CSN_High();
}

uint8_t NRF24_GetStatus(void)
{
    uint8_t status;
    NRF24_CSN_Low();
    status = NRF24_SPI_RW(NRF24_CMD_NOP);
    NRF24_CSN_High();
    return status;
}

uint8_t NRF24_Check(void)
{
    uint8_t test_addr[NRF24_ADDRESS_WIDTH] = {0xA5u,0xA5u,0xA5u,0xA5u,0xA5u};
    uint8_t read_addr[NRF24_ADDRESS_WIDTH] = {0u};
    uint8_t i;

    NRF24_WriteBuf(NRF24_REG_TX_ADDR, test_addr, NRF24_ADDRESS_WIDTH);
    NRF24_ReadBuf(NRF24_REG_TX_ADDR, read_addr, NRF24_ADDRESS_WIDTH);
    for (i = 0u; i < NRF24_ADDRESS_WIDTH; i++)
        if (read_addr[i] != test_addr[i]) return 1u;
    return 0u;
}

void NRF24_RX_Mode(void)
{
    uint8_t enhanced;

    NRF24_CE_Low();

    /* === Common setup (matches ANO_NRF_Init common part) === */
    NRF24_WriteBuf(NRF24_REG_RX_ADDR_P0, nrf24_rx_addr, NRF24_ADDRESS_WIDTH);
    NRF24_WriteBuf(NRF24_REG_TX_ADDR,   nrf24_rx_addr, NRF24_ADDRESS_WIDTH);
    NRF24_WriteReg(NRF24_REG_EN_AA,         0x01u);
    NRF24_WriteReg(NRF24_REG_EN_RXADDR,     0x01u);
    NRF24_WriteReg(NRF24_REG_SETUP_AW,      0x03u);   /* 5-byte address */
    NRF24_WriteReg(NRF24_REG_SETUP_RETR,    0x1Au);
    NRF24_WriteReg(NRF24_REG_RF_CH,         NRF24_CHANNEL);
    NRF24_WriteReg(NRF24_REG_RF_SETUP,      NRF24_RF_SETUP_2MBPS);

    /* === MODEL_RX2 equivalent === */
    NRF24_FlushTX();
    NRF24_FlushRX();
    NRF24_WriteReg(NRF24_REG_CONFIG, 0x0Fu);

    enhanced = NRF24_ActivateEnhanced();

    if (enhanced)
    {
        /* Enhanced ShockBurst active — ACK payload works */
        NRF24_WriteReg(NRF24_REG_DYNPD,   0x01u);
        NRF24_WriteReg(NRF24_REG_FEATURE, 0x06u);
    }
    else
    {
        /* Legacy fallback: still enable dynamic payload if possible.
         * FEATURE reg was already attempted; DYNPD may have been set. */
    }

    /* Clear IRQ flags */
    NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR |
                                     NRF24_STATUS_TX_DS |
                                     NRF24_STATUS_MAX_RT);

    NRF24_Delay(200000u);
    NRF24_CE_High();
    NRF24_Delay(10000u);
}

uint8_t NRF24_DataReady(void)
{
    uint8_t status = NRF24_GetStatus();
    if (status & NRF24_STATUS_RX_DR) return 1u;

    uint8_t fifo = NRF24_ReadReg(NRF24_REG_FIFO_STATUS);
    if (!(fifo & NRF24_FIFO_RX_EMPTY)) return 1u;
    return 0u;
}

uint8_t NRF24_ReadPayload(uint8_t *buf, uint8_t len)
{
    uint8_t status, i;
    if (!buf || !len) return 1u;

    NRF24_CSN_Low();
    status = NRF24_SPI_RW(NRF24_CMD_R_RX_PAYLOAD);
    for (i = 0u; i < len; i++) buf[i] = NRF24_SPI_RW(NRF24_CMD_NOP);
    NRF24_CSN_High();

    NRF24_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR);
    return status;
}

void NRF24_LoadAckPayload(const uint8_t *buf, uint8_t len)
{
    uint8_t i;
    NRF24_CE_Low();

    NRF24_CSN_Low();
    NRF24_SPI_RW(NRF24_CMD_W_ACK_PAYLOAD);
    for (i = 0u; i < len; i++) NRF24_SPI_RW(buf[i]);
    NRF24_CSN_High();

    NRF24_CE_High();
    /* Wait for RX settling (~130 us) */
    NRF24_Delay(20000u);
}

/* ------------------------------------------------------------------ */
/* ANO status frame builder (checksum = last byte of 32-byte payload) */
/* ------------------------------------------------------------------ */
void ANO_BuildStatusFrame(uint8_t *frame, uint16_t battery_mv,
                          uint8_t hw_type, uint8_t rc_channels,
                          uint16_t sensor_status, uint16_t flight_mode)
{
    uint8_t idx = 0u, i;
    uint8_t sum = 0u;

    frame[idx++] = 0xAAu;
    frame[idx++] = 0xAAu;
    frame[idx++] = ANO_FRAME_STATUS;
    frame[idx++] = 0u;                         /* length placeholder */

    frame[idx++] = (uint8_t)(battery_mv >> 8);
    frame[idx++] = (uint8_t)(battery_mv & 0xFFu);
    frame[idx++] = 0u; frame[idx++] = 0u;      /* reserved */
    frame[idx++] = hw_type;
    frame[idx++] = rc_channels;
    frame[idx++] = (uint8_t)(sensor_status >> 8);
    frame[idx++] = (uint8_t)(sensor_status & 0xFFu);
    frame[idx++] = (uint8_t)(flight_mode >> 8);
    frame[idx++] = (uint8_t)(flight_mode & 0xFFu);

    frame[3] = idx - 4u;                       /* data length */

    /* Pad to 31, checksum at byte 31 */
    for (; idx < (NRF24_PAYLOAD_WIDTH - 1u); idx++)
        frame[idx] = 0u;

    for (i = 0u; i < (NRF24_PAYLOAD_WIDTH - 1u); i++)
        sum += frame[i];
    frame[NRF24_PAYLOAD_WIDTH - 1u] = sum;
}
