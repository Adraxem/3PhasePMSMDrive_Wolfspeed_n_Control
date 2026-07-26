/*
 * SPISetup.c
 *
 *  SPIA configuration for TAD4140-BAAA TMR angle sensor
 *  Pins: GPIO58 (MOSI), GPIO59 (MISO), GPIO60 (CLK), GPIO61 (CS manual)
 *
 *  DMA-driven scheme (V2.2):
 *    - SPIA runs in FIFO mode, RX FIFO level = 3
 *    - TMR_Read() (main file) stuffs 3 TX bytes into the FIFO
 *      (cmd 0x05 + 2 dummies) � non-blocking, CPU returns immediately
 *    - DMA CH5 (trigger SPIARX) moves the 3 RX bytes to tmrRxBuf
 *    - tmrDmaISR raises CS at end of transfer
 *    - Next epwm1ISR parses tmrRxBuf (data is one PWM period old,
 *      compensated by the omega * position_delay term)
 *
 *  DO NOT use SPI_transmitByte / SPI_receiveByte polling macros on
 *  SPIA anymore � they require non-FIFO mode.
 */

#include "SPISetup.h"

//
// initSPIGPIO - Mux GPIO58-60 to SPIA, GPIO61 as manual CS output
//
void initSPIGPIO(void)
{
    //
    // GPIO58 = SPISIMOA (Master Out / Slave In)
    //
    GPIO_setPinConfig(GPIO_58_SPISIMOA);
    GPIO_setPadConfig(58, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(58, GPIO_QUAL_ASYNC);

    //
    // GPIO59 = SPISOMIA (Master In / Slave Out)
    //
    GPIO_setPinConfig(GPIO_59_SPISOMIA);
    GPIO_setPadConfig(59, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(59, GPIO_QUAL_ASYNC);

    //
    // GPIO60 = SPICLKA (Clock)
    //
    GPIO_setPinConfig(GPIO_60_SPICLKA);
    GPIO_setPadConfig(60, GPIO_PIN_TYPE_PULLUP);
    GPIO_setQualificationMode(60, GPIO_QUAL_ASYNC);

    //
    // GPIO61 = CS (manual GPIO output, NOT hardware SPISTE)
    // Idle high � TAD4140 CS is active low
    //
    GPIO_setPinConfig(GPIO_61_GPIO61);
    GPIO_setPadConfig(61, GPIO_PIN_TYPE_STD);
    GPIO_setDirectionMode(61, GPIO_DIR_MODE_OUT);
    GPIO_writePin(61, 1);
}

//
// initSPIA - Configure SPIA peripheral for TAD4140
//   - Controller (master) mode
//   - CPOL=0, CPHA=0 (SPI Mode 0 � per TAD4140 datasheet sec 4.3.2)
//   - 8-bit character length
//   - 5 MHz clock (TAD4140 supports up to 10 MHz)
//   - FIFO ENABLED (required for DMA-driven transactions)
//
void initSPIA(void)
{
    //
    // Must disable module before configuring
    //
    SPI_disableModule(SPIA_BASE);

    //
    // LSPCLK = SYSCLK/4 = 50 MHz on F28379D @ 200 MHz
    //
    SPI_setConfig(SPIA_BASE,
                  DEVICE_LSPCLK_FREQ,
                  SPI_PROT_POL0PHA0,         // CPOL=0, CPHA=0 (Mode 0)
                  SPI_MODE_CONTROLLER,           // Master mode
                  5000000,                   // 5 MHz SPI clock
                  8);                        // 8-bit character

    //
    // Enable FIFO mode � required for DMA-driven transactions.
    // RX FIFO level 3: one DMA request fires when all 3 response
    // bytes of a TMR frame have arrived.
    // NOTE: SPI_transmitByte / SPI_receiveByte polling macros can NO
    // LONGER be used on SPIA (they require non-FIFO mode).
    //
    SPI_enableFIFO(SPIA_BASE);
    SPI_clearInterruptStatus(SPIA_BASE, SPI_INT_RXFF | SPI_INT_TXFF);
    SPI_setFIFOInterruptLevel(SPIA_BASE, SPI_FIFO_TX0, SPI_FIFO_RX3);

    //
    // Free-run so SPI doesn't freeze on debug breakpoint
    //
    SPI_setEmulationMode(SPIA_BASE, SPI_EMULATION_FREE_RUN);

    //
    // Enable the module
    //
    SPI_enableModule(SPIA_BASE);
}

//
// TMR DMA receive buffer.
// MUST live in GSx RAM � the F2837xD DMA cannot access LS RAM where
// .ebss normally lands. "ramgs0" section already exists in the
// linker command file.
// [0] = don't-care byte clocked in during the 0x05 command
// [1] = angle[15:8]
// [2] = angle[7:0]
//
#pragma DATA_SECTION(tmrRxBuf, "ramgs0")
volatile uint16_t tmrRxBuf[3];

//
// initSPIDMA - DMA CH5 moves 3 RX bytes SPIRXBUF -> tmrRxBuf per frame
//   - Triggered by SPIARX (RX FIFO level 3, set in initSPIA)
//   - ONESHOT: whole 3-word burst runs on a single trigger
//   - CONTINUOUS: channel auto-reloads addresses, never needs re-arming
//   - Interrupt at end of transfer raises CS (tmrDmaISR)
// DMA peripheral clock is already enabled by Device_init().
// Caller must register/enable INT_DMA_CH5 -> tmrDmaISR.
//
void initSPIDMA(void)
{
    DMA_initController();

    DMA_configAddresses(DMA_CH5_BASE,
                        (uint16_t *)tmrRxBuf,                     // dest
                        (uint16_t *)(SPIA_BASE + SPI_O_RXBUF));   // src

    DMA_configBurst(DMA_CH5_BASE, 3U, 0, 1);    // 3 words/burst, src fixed, dest +1
    DMA_configTransfer(DMA_CH5_BASE, 1U, 0, 0); // 1 burst per transfer

    DMA_configMode(DMA_CH5_BASE, DMA_TRIGGER_SPIARX,
                   DMA_CFG_ONESHOT_ENABLE | DMA_CFG_CONTINUOUS_ENABLE |
                   DMA_CFG_SIZE_16BIT);

    DMA_setInterruptMode(DMA_CH5_BASE, DMA_INT_AT_END);
    DMA_enableInterrupt(DMA_CH5_BASE);
    DMA_enableTrigger(DMA_CH5_BASE);
    DMA_startChannel(DMA_CH5_BASE);
}

//
// tmrDmaISR - end-of-frame: all 3 bytes are in tmrRxBuf, raise CS.
// Runs ~5 us after TMR_Read() starts the frame, off the control path.
//
__interrupt void tmrDmaISR(void)
{
    GPIO_writePin(TMR_CS_PIN, 1);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP7);
}
