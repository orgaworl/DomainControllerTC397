/**
 * \file ErayDemo.c
 * \brief FlexRay (ERAY0) demo, adapted from the Flex_Ray_typhoon example.
 *
 * Single ERAY0 module, channel A. This board acts as ERAY_NODE0:
 * slot 0 transmits frame ID 1 (startup + sync frame), slot 1 receives frame ID 2.
 * A partner node (another board flashed with ERAY_NODE1) is required for real
 * communication; without a partner the init reports a timeout and run() idles.
 *
 * Adaptations for the merged multi-core application:
 *  - all ERAY interrupts are serviced by CPU3 (vector table 3)
 *  - printf was replaced by the spinlock-protected printUART()
 *  - the startup sequence has timeouts so CPU3 never blocks forever
 *
 * Original copyright (c) 2014 Infineon Technologies AG - Boost Software License 1.0
 */

/******************************************************************************/
/*----------------------------------Includes----------------------------------*/
/******************************************************************************/

#include "Bsp.h"
#include "ErayDemo.h"
#include "UART_Logging.h"

/******************************************************************************/
/*-----------------------------------Macros-----------------------------------*/
/******************************************************************************/
/* Dual-board selection: NODE0 sends ID1 and receives ID2, NODE1 the opposite. Both use channel A */
#define ERAY_NODE0
//#define ERAY_NODE1

/******************************************************************************/
/*------------------------------Global variables------------------------------*/
/******************************************************************************/
App_Eray g_Eray;        /* Single board uses only the ERAY0 module */

/******************************************************************************/
/*-------------------------Function Prototypes--------------------------------*/
/******************************************************************************/
void ERAY_irqInt0Handler(void);
void ERAY_irqInt1Handler(void);
void ERAY_irqNdat1Handler(void);

/******************************************************************************/
/*-------------------------Function Implementations---------------------------*/
/******************************************************************************/
/* ERAY ISRs run on CPU3 (vector table 3) */
IFX_INTERRUPT(ERAY_irqInt0Handler, 3, ISR_PRIORITY_ERAY_INT0);
IFX_INTERRUPT(ERAY_irqInt1Handler, 3, ISR_PRIORITY_ERAY_INT1);
IFX_INTERRUPT(ERAY_irqNdat1Handler, 3, ISR_PRIORITY_ERAY_NDAT1);

/** \brief ERAY0 error and status interrupt */
void ERAY_irqInt0Handler(void)
{
    Ifx_ERAY_EIR ErrIntStat    = IfxEray_Eray_getErrorInterrupts(&g_Eray.eray);
    Ifx_ERAY_SIR StatusIntStat = IfxEray_Eray_getStatusInterrupts(&g_Eray.eray);

    if (StatusIntStat.B.SDS)  IfxEray_Eray_clearStatusFlag(&g_Eray.eray, IfxEray_ClearStatusFlag_sds);
    if (StatusIntStat.B.CYCS) IfxEray_Eray_clearStatusFlag(&g_Eray.eray, IfxEray_ClearStatusFlag_cycs);
    if (StatusIntStat.B.SUCS) IfxEray_Eray_clearStatusFlag(&g_Eray.eray, IfxEray_ClearStatusFlag_sucs);
    if (StatusIntStat.B.TIBC) IfxEray_Eray_clearStatusFlag(&g_Eray.eray, IfxEray_ClearStatusFlag_tibc);

    if (ErrIntStat.B.MHF)
    {
        g_Eray.errors++;
        IfxEray_Eray_clearErrorFlag(&g_Eray.eray, IfxEray_ClearErrorFlag_mhf);
    }
}

/** \brief ERAY0 timeout interrupt */
void ERAY_irqInt1Handler(void)
{
    Ifx_ERAY_SIR StatusIntStat = IfxEray_Eray_getStatusInterrupts(&g_Eray.eray);
    if (StatusIntStat.B.TOBC)
    {
        IfxEray_Eray_clearStatusFlag(&g_Eray.eray, IfxEray_ClearStatusFlag_tobc);
    }
}

/** \brief ERAY0 new data receive interrupt */
void ERAY_irqNdat1Handler(void)
{
    if (g_Eray.ndatCount < NUMBER_ERAY_COMM_CYCLES)
    {
        if (IfxEray_Eray_getNewDataInterruptStatus(&g_Eray.eray, 1) == 1)
        {
            uint32 data[2];
            /* Read the data received in slot 1 */
            {
                IfxEray_Eray_ReceiveControl config;
                config.headerReceived   = FALSE;
                config.dataReceived     = TRUE;
                config.receiveRequested = TRUE;
                config.swapRequested    = TRUE;
                config.bufferIndex      = 1;
                IfxEray_Eray_receiveFrame(&g_Eray.eray, &config);
                IfxEray_Eray_readData(&g_Eray.eray, &g_Eray.receivedData[g_Eray.ndatCount++][0], 2 * 2);
            }
            /* Write the received data back into slot 0 to send it out */
            data[0] = g_Eray.receivedData[g_Eray.ndatCount - 1][0];
            data[1] = g_Eray.receivedData[g_Eray.ndatCount - 1][1];
            {
                IfxEray_Eray_TransmitControl config;
                IfxEray_Eray_writeData(&g_Eray.eray, data, 2 * 2);
                config.headerTransfered  = FALSE;
                config.dataTransfered    = TRUE;
                config.transferRequested = TRUE;
                config.bufferIndex       = 0;
                IfxEray_Eray_transmitFrame(&g_Eray.eray, &config);
            }
        }
    }
}

/** \brief FlexRay initialization. Returns TRUE if the cluster reached a normal POC state. */
IFX_EXTERN boolean IfxErayDemo_init(void)
{
    int     i;
    uint32  timeout;

    printUART("FlexRay: init started (ERAY0, channel A)");

    /* Enable the channel A transceiver (channel B not used) */
    IfxPort_setPinModeOutput(EN_A, IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    IfxPort_setPinState(EN_A, IfxPort_State_high);

    /* Disable interrupts during the configuration */
    boolean interruptState = IfxCpu_disableInterrupts();

    g_Eray.ndatCount        = 0;
    g_Eray.errors           = 0;
    g_Eray.communicationUp  = FALSE;

    /* ========== 1. ERAY0 module base initialization ========== */
    IfxEray_Eray_initModuleConfig(&g_Eray.erayModuleConfig, &MODULE_ERAY0);
    g_Eray.erayModuleConfig.interrupt.int0Priority    = ISR_PRIORITY_ERAY_INT0;
    g_Eray.erayModuleConfig.interrupt.int1Priority    = ISR_PRIORITY_ERAY_INT1;
    g_Eray.erayModuleConfig.interrupt.ndat1Priority   = ISR_PRIORITY_ERAY_NDAT1;
    /* All ERAY interrupts are serviced by CPU3 in this application */
    g_Eray.erayModuleConfig.interrupt.int0IsrProvider  = IfxSrc_Tos_cpu3;
    g_Eray.erayModuleConfig.interrupt.int1IsrProvider  = IfxSrc_Tos_cpu3;
    g_Eray.erayModuleConfig.interrupt.ndat1IsrProvider = IfxSrc_Tos_cpu3;
    IfxEray_Eray_initModule(&g_Eray.eray, &g_Eray.erayModuleConfig);

    /* ========== 2. Node configuration (channel A only, channel B off) ========== */
    IfxEray_Eray_Node_initConfig(&g_Eray.nodeConfig);

    g_Eray.nodeConfig.messageRAMConfig.numberOfMessageBuffers = 2;
    g_Eray.nodeConfig.messageRAMConfig.firstDynamicBuffer     = 0x40;
    g_Eray.nodeConfig.messageRAMConfig.fifoBufferStartIndex   = 0x40;
    g_Eray.nodeConfig.messageRAMConfig.rejectedFrameId        = 0;
    g_Eray.nodeConfig.messageRAMConfig.receiveChannel         = IfxEray_ReceiveChannel_a;

    /* Global controller configuration: only channel A is connected */
    g_Eray.nodeConfig.controllerConfig.succ1Config.channelBConnectedNode     = FALSE;
    g_Eray.nodeConfig.controllerConfig.succ1Config.channelAConnectedNode     = TRUE;
    g_Eray.nodeConfig.controllerConfig.succ1Config.channelASymbolTransmitted = TRUE;
    g_Eray.nodeConfig.controllerConfig.succ1Config.wakeupPatternChannel      = IfxEray_WakeupChannel_a;

    /* ========== 3. Frame configuration (macro selects the node role) ========== */
#ifdef ERAY_NODE0
    /* Node 0: slot 0 sends ID1 (startup + sync frame), slot 1 receives ID2 */
    IfxEray_Header header[NO_OF_SLOTS] = {
        /* fid  cyc  cha    chb     direction                       ppit   mode                              mbi    pl  dp    startup sync */
        {1, 1, TRUE, FALSE, IfxEray_BufferDirection_transmit, TRUE,  IfxEray_TransmissionMode_continuous, TRUE, 4, 0x30, TRUE,  TRUE },
        {2, 1, TRUE, FALSE, IfxEray_BufferDirection_receive,  FALSE, IfxEray_TransmissionMode_continuous, TRUE, 4, 0x40, FALSE, FALSE},
    };
#endif

#ifdef ERAY_NODE1
    /* Node 1: slot 0 sends ID2 (startup + sync frame), slot 1 receives ID1 */
    IfxEray_Header header[NO_OF_SLOTS] = {
        /* fid  cyc  cha    chb     direction                       ppit   mode                              mbi    pl  dp    startup sync */
        {2, 1, TRUE, FALSE, IfxEray_BufferDirection_transmit, TRUE,  IfxEray_TransmissionMode_continuous, TRUE, 4, 0x30, TRUE,  TRUE },
        {1, 1, TRUE, FALSE, IfxEray_BufferDirection_receive,  FALSE, IfxEray_TransmissionMode_continuous, TRUE, 4, 0x40, FALSE, FALSE},
    };
#endif

    IfxEray_SlotConfig slot[NO_OF_SLOTS] = {
        /* header data  stxrh bufferNum */
        {TRUE, TRUE,  TRUE,  0},
        {TRUE, FALSE, FALSE, 1},
    };

    for (i = 0; i < NO_OF_SLOTS; i++)
    {
        g_Eray.nodeConfig.messageRAMConfig.header[i]      = &header[i];
        g_Eray.nodeConfig.messageRAMConfig.slotControl[i] = &slot[i];
        g_Eray.nodeConfig.messageRAMConfig.data[i]        = NULL_PTR;
    }

    /* ========== 4. Channel A pin configuration ========== */
    const IfxEray_Eray_NodeA nodeAPins = {
        IfxPort_InputMode_pullDown,
        IfxPort_OutputMode_pushPull,
        IfxPort_PadDriver_cmosAutomotiveSpeed3,
        IfxPort_OutputMode_pushPull,
        &IfxEray0_RXDA0_P14_8_IN,
        &IfxEray0_TXDA_P14_10_OUT,
        &IfxEray0_TXENA_P14_9_OUT
    };
    const IfxEray_Eray_Pins pins = {(IfxEray_Eray_NodeA *)&nodeAPins};
    g_Eray.nodeConfig.pins = (IfxEray_Eray_Pins *)&pins;

    /* Initialize the node */
    IfxEray_Eray_Node_init(&g_Eray.eray, &g_Eray.nodeConfig);

    /* ========== 5. Interrupt routing ========== */
    IfxEray_Eray_setNewDataInterruptDestination(&g_Eray.eray, 0, 1);
    IfxEray_Eray_setNewDataInterruptDestination(&g_Eray.eray, 1, 1);

    IfxCpu_restoreInterrupts(interruptState);

    /* ========== 6. Startup sequence (with timeouts, no deadlock without a partner) ========== */
    /* Actively trigger the wakeup on channel A instead of passively waiting */
    IfxEray_Eray_wakeUpChannel(&g_Eray.eray, IfxEray_Channel_a);

    timeout = ERAY_STARTUP_TIMEOUT_MS;
    while ((IfxEray_Eray_getWakeupPatternReceivedChannel(&g_Eray.eray) != IfxEray_WakeupChannel_a) && (timeout-- > 0))
    {
        waitTime(IfxStm_getTicksFromMilliseconds(BSP_DEFAULT_TIMER, 1));
    }
    if (timeout == 0)
    {
        printUART("FlexRay: wakeup timeout - no partner node answered");
        return FALSE;
    }

    /* Allow the cold start */
    timeout = ERAY_STARTUP_TIMEOUT_MS;
    while (!IfxEray_Eray_allowColdStart(&g_Eray.eray) && (timeout-- > 0))
    {
        waitTime(IfxStm_getTicksFromMilliseconds(BSP_DEFAULT_TIMER, 1));
    }

    /* Start the communication */
    IfxEray_Eray_startCommunication(&g_Eray.eray);

    /* Wait for the normal communication state */
    IfxEray_PocState pocState;
    timeout = ERAY_STARTUP_TIMEOUT_MS;
    do
    {
        pocState = IfxEray_Eray_getPocState(&g_Eray.eray);
        if (pocState == IfxEray_PocState_halt)
        {
            printUART("FlexRay: POC entered HALT state");
            return FALSE;
        }
        waitTime(IfxStm_getTicksFromMilliseconds(BSP_DEFAULT_TIMER, 20));
    } while (!((pocState == IfxEray_PocState_normalActive) || (pocState == IfxEray_PocState_normalPassive)) && (timeout-- > 0));

    if (!((pocState == IfxEray_PocState_normalActive) || (pocState == IfxEray_PocState_normalPassive)))
    {
        printUART("FlexRay: startup timeout, POC state: %d", pocState);
        return FALSE;
    }

    /* Enter the all-slots mode */
    while (!IfxEray_Eray_setPocAllSlots(&g_Eray.eray))
    {}

    g_Eray.communicationUp = TRUE;
    printUART("FlexRay: init done, POC state: %d (communication up)", pocState);
    return TRUE;
}

/** \brief FlexRay main loop: waits for packets and prints them */
IFX_EXTERN void IfxErayDemo_run(void)
{
    int      i;
    unsigned prevCount = 0;

    if (!g_Eray.communicationUp)
    {
        return;                     /* No cluster running: idle */
    }

    /* Wait until all cycles have been received */
    while (g_Eray.communicationUp)
    {
        if (g_Eray.ndatCount != prevCount)
        {
            prevCount = g_Eray.ndatCount;
            printUART("FlexRay: received %d packets", g_Eray.ndatCount);

            if (g_Eray.ndatCount >= NUMBER_ERAY_COMM_CYCLES)
            {
                g_Eray.ndatCount = 0;
                break;
            }
        }
    }

    /* Print the received data */
    for (i = 0; i < NUMBER_ERAY_COMM_CYCLES; ++i)
    {
        printUART("FlexRay: cycle %d data: %u %u", i, g_Eray.receivedData[i][0], g_Eray.receivedData[i][1]);
    }

    if (g_Eray.errors)
    {
        printUART("FlexRay: ERROR - %u errors occurred", g_Eray.errors);
    }
}

/** \brief Print the FlexRay status on the UART (callable from any core, e.g. the shell) */
IFX_EXTERN void IfxErayDemo_printStatus(void)
{
    printUART("FlexRay (ERAY0 ch.A, CPU3):");
    printUART("  Communication: %s", g_Eray.communicationUp ? "UP" : "DOWN (no cluster)");
    printUART("  POC state:     %d", IfxEray_Eray_getPocState(&g_Eray.eray));
    printUART("  RX packets:    %u", g_Eray.ndatCount);
    printUART("  Errors:        %u", g_Eray.errors);
}