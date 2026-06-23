#ifndef __NRF24L01_H
#define __NRF24L01_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* Hardware connections:
 * CE   -> PB10
 * IRQ  -> PB11, optional in this polling demo
 * CSN  -> PB12
 * SCK  -> PB13 / SPI2_SCK
 * MISO -> PB14 / SPI2_MISO
 * MOSI -> PB15 / SPI2_MOSI
 */
#define NRF24_CE_GPIO_CLK       RCC_AHB1Periph_GPIOB
#define NRF24_CE_GPIO_PORT      GPIOB
#define NRF24_CE_PIN            GPIO_PIN_10

#define NRF24_IRQ_GPIO_CLK      RCC_AHB1Periph_GPIOB
#define NRF24_IRQ_GPIO_PORT     GPIOB
#define NRF24_IRQ_PIN           GPIO_PIN_11

#define NRF24_CSN_GPIO_CLK      RCC_AHB1Periph_GPIOB
#define NRF24_CSN_GPIO_PORT     GPIOB
#define NRF24_CSN_PIN           GPIO_PIN_12

#define NRF24_SPI               SPI2
#define NRF24_SPI_CLK           RCC_APB1Periph_SPI2
#define NRF24_SPI_GPIO_CLK      RCC_AHB1Periph_GPIOB
#define NRF24_SPI_GPIO_PORT     GPIOB
#define NRF24_SPI_SCK_PIN       GPIO_PIN_13
#define NRF24_SPI_MISO_PIN      GPIO_PIN_14
#define NRF24_SPI_MOSI_PIN      GPIO_PIN_15
/* AF5 is used directly in NRF24_GPIO_SPI_Init() via GPIO_InitStruct.Alternate */

/* RF defaults — must match the ANO remote controller V3.6.
 * Remote TX: {0xAA,0xBB,0xCC,0x00,0x01}, 2 Mbps, 0dB, LNA on.
 * Channel is stored in flash (default 0); remote scans 0→125 during binding.
 */
#define NRF24_CHANNEL           0u
#define NRF24_PAYLOAD_WIDTH     32u
#define NRF24_ADDRESS_WIDTH     5u
#define NRF24_RF_SETUP_2MBPS    0x0Fu  /* 2 Mbps, 0 dBm, LNA enabled */

/* Commands */
#define NRF24_CMD_R_REGISTER     0x00u
#define NRF24_CMD_W_REGISTER     0x20u
#define NRF24_CMD_REGISTER_MASK  0x1Fu
#define NRF24_CMD_R_RX_PAYLOAD   0x61u
#define NRF24_CMD_W_ACK_PAYLOAD  0xA8u  /* pipe 0 */
#define NRF24_CMD_FLUSH_RX       0xE2u
#define NRF24_CMD_FLUSH_TX       0xE1u
#define NRF24_CMD_NOP            0xFFu
#define NRF24_CMD_ACTIVATE       0x50u  /* followed by 0x73 to enable enhanced features */

/* Registers (standard) */
#define NRF24_REG_CONFIG         0x00u
#define NRF24_REG_EN_AA          0x01u
#define NRF24_REG_EN_RXADDR      0x02u
#define NRF24_REG_SETUP_AW       0x03u
#define NRF24_REG_SETUP_RETR     0x04u
#define NRF24_REG_RF_CH          0x05u
#define NRF24_REG_RF_SETUP       0x06u
#define NRF24_REG_STATUS         0x07u
#define NRF24_REG_RX_ADDR_P0     0x0Au
#define NRF24_REG_TX_ADDR        0x10u
#define NRF24_REG_RX_PW_P0       0x11u
#define NRF24_REG_FIFO_STATUS    0x17u

/* Registers (enhanced ShockBurst) */
#define NRF24_REG_DYNPD          0x1Cu  /* dynamic payload enable per pipe */
#define NRF24_REG_FEATURE        0x1Du  /* EN_DPL | EN_ACK_PAY | EN_DYN_ACK */

/* STATUS bits */
#define NRF24_STATUS_RX_DR       0x40u
#define NRF24_STATUS_TX_DS       0x20u
#define NRF24_STATUS_MAX_RT      0x10u

/* FIFO_STATUS bits */
#define NRF24_FIFO_RX_EMPTY      0x01u

/* ANO protocol frame types (sent in ACK payload, parsed by remote) */
#define ANO_FRAME_STATUS         0x05u  /* aircraft status (battery, sensors, etc.) */

void NRF24_Init(void);
void NRF24_RX_Mode(void);
uint8_t NRF24_Check(void);
uint8_t NRF24_DataReady(void);
uint8_t NRF24_ReadPayload(uint8_t *buf, uint8_t len);
void NRF24_LoadAckPayload(const uint8_t *buf, uint8_t len);
uint8_t NRF24_ReadReg(uint8_t reg);
void NRF24_WriteReg(uint8_t reg, uint8_t value);
uint8_t NRF24_GetStatus(void);

/* Application helpers */
void ANO_BuildStatusFrame(uint8_t *frame, uint16_t battery_mv,
                          uint8_t hw_type, uint8_t rc_channels,
                          uint16_t sensor_status, uint16_t flight_mode);

/* Diagnostics */
extern volatile uint8_t nrf_diag_feature_ok;  /* FEATURE reg writable   */
extern volatile uint8_t nrf_diag_activated;    /* ACTIVATE cmd accepted  */

#endif
