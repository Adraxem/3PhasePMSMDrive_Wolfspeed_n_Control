/*
 * SPISetup.h
 *
 *  SPIA configuration for TAD4140-BAAA TMR angle sensor
 *  GPIO58 (MOSI), GPIO59 (MISO), GPIO60 (CLK), GPIO61 (CS)
 *
 *  DMA-driven scheme (V2.2): SPIA in FIFO mode, DMA CH5 drains the RX
 *  FIFO into tmrRxBuf, tmrDmaISR raises CS at end of frame.
 *  Polling macros (SPI_transmitByte / SPI_receiveByte) must NOT be
 *  used on SPIA anymore � they require non-FIFO mode.
 */

#ifndef SPISETUP_H_
#define SPISETUP_H_

#include "driverlib.h"
#include "device.h"

#define TMR_CS_PIN  61U

//
// DMA RX buffer (in ramgs0 � DMA-accessible RAM):
// [0] don't-care, [1] angle[15:8], [2] angle[7:0]
//
extern volatile uint16_t tmrRxBuf[3];

void initSPIGPIO(void);
void initSPIA(void);
void initSPIDMA(void);
__interrupt void tmrDmaISR(void);

#endif /* SPISETUP_H_ */
