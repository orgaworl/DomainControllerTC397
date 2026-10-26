/**
 * \file ErayDemo.h
 * \brief FlexRay (ERAY0) demo, adapted from the Flex_Ray_typhoon example.
 *        Runs on CPU3 in the merged multi-core application.
 *
 * Original copyright (c) 2014 Infineon Technologies AG - Boost Software License 1.0
 */

#ifndef ERAYDEMO_H
#define ERAYDEMO_H 1

/******************************************************************************/
/*----------------------------------Includes----------------------------------*/
/******************************************************************************/
#include <Ifx_Types.h>
#include <Eray/Eray/IfxEray_Eray.h>
#include "IfxScuCcu.h"

/******************************************************************************/
/*-----------------------------------Macros-----------------------------------*/
/******************************************************************************/

#define NUMBER_ERAY_COMM_CYCLES     8       /* Number of tested communication cycles            */
#define NO_OF_SLOTS                 2       /* Number of configured slots                       */

/* Interrupt priorities (serviced by CPU3, no conflict with other cores) */
#define ISR_PRIORITY_ERAY_INT0      21
#define ISR_PRIORITY_ERAY_INT1      22
#define ISR_PRIORITY_ERAY_NDAT1     23

#define ERAY_STARTUP_TIMEOUT_MS     2000    /* Max wait for a FlexRay partner during startup    */

#define EN_A    &MODULE_P32,3               /* FlexRay transceiver enable, channel A            */

/******************************************************************************/
/*-----------------------------Data Structures--------------------------------*/
/******************************************************************************/

typedef struct
{
    IfxEray_Eray            eray;                                               /* ERAY handle                       */
    IfxEray_Eray_Config     erayModuleConfig;                                   /* ERAY module configuration         */
    IfxEray_Eray_NodeConfig nodeConfig;                                         /* ERAY node configuration           */
    volatile unsigned       ndatCount;                                          /* Received data (new data) counter  */
    volatile unsigned       errors;                                             /* Error interrupt counter           */
    volatile boolean        communicationUp;                                    /* TRUE once POC state is normal     */
    uint32                  receivedData[NUMBER_ERAY_COMM_CYCLES][NO_OF_SLOTS]; /* Received slot data                */
} App_Eray;

/******************************************************************************/
/*------------------------------Global variables------------------------------*/
/******************************************************************************/
IFX_EXTERN App_Eray g_Eray;

/******************************************************************************/
/*-------------------------Function Prototypes--------------------------------*/
/******************************************************************************/
IFX_EXTERN boolean IfxErayDemo_init(void);          /* Returns TRUE if the FlexRay cluster started */
IFX_EXTERN void    IfxErayDemo_run(void);           /* Receive/transmit loop, call periodically    */
IFX_EXTERN void    IfxErayDemo_printStatus(void);   /* Print status on the UART (callable from any core) */

#endif