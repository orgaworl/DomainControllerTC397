/**********************************************************************************************************************
 * \file UART_Command.c
 * \brief UART command line interface: Ethernet/IP configuration plus debug and test
 *        commands for all the communication stacks of the merged demo (CAN / LIN / FlexRay).
 *
 * Supported commands:
 *   help                           - show the command list
 *   info                           - show which core runs which stack
 *   status                         - show link state, IP address, netmask, gateway and DHCP state
 *   dhcp                           - switch to DHCP mode
 *   static                         - switch to the default static IP defined in Configuration.h
 *   static A.B.C.D M.M.M.M G.G.G.G - switch to the given static IP, netmask and gateway
 *   can                            - trigger the 4 CAN / CAN-FD test frames (CPU1, CAN0 node3)
 *   canstatus                      - show CAN RX counter and verification status
 *   lin                            - send the default LIN frame (ID 0x80, "Hello World!")
 *   lin <text>                     - send a LIN frame (ID 0x80) with the given text (max 12 chars)
 *   eray                           - show the FlexRay (ERAY0, channel A) status
 *   led on                         - turn the LED on  (P13.0, low-level active)
 *   led off                        - turn the LED off (P13.0)
 *
 * The interface echoes typed characters and supports backspace. A command is executed
 * when the Enter key (carriage return) is pressed.
 *********************************************************************************************************************/

#include "UART_Command.h"
#include "UART_Logging.h"
#include "Configuration.h"
#include "Ifx_Lwip.h"
#include "MCMCAN_FD.h"
#include "ASCLIN_LIN_Master.h"
#include "ErayDemo.h"
#include "IfxPort.h"
#include <string.h>
#include <stdio.h>

#define CMD_LINE_SIZE   96                                  /* Maximum length of one command line     */

static char    g_cmdLine[CMD_LINE_SIZE];
static uint16  g_cmdLen      = 0;
static boolean g_lastWasCR   = FALSE;                       /* Ignore the \n of a \r\n pair           */

/* Print the command prompt (raw write: Ifx_Lwip_printf always appends \r\n) */
static void printPrompt(void)
{
    char prompt[] = "net> ";
    sendUARTMessage(prompt, 5);
}

static void printHelp(void)
{
    Ifx_Lwip_printf("Available commands:");
    Ifx_Lwip_printf("  help                              - show this list");
    Ifx_Lwip_printf("  info                              - show which core runs which stack");
    Ifx_Lwip_printf("  status                            - show link state and IP configuration");
    Ifx_Lwip_printf("  dhcp                              - switch to DHCP mode");
    Ifx_Lwip_printf("  static                            - use the default static IP from Configuration.h");
    Ifx_Lwip_printf("  static A.B.C.D M.M.M.M G.G.G.G    - use the given static IP, netmask, gateway");
    Ifx_Lwip_printf("  can                               - send the 4 CAN / CAN-FD test frames (CPU1)");
    Ifx_Lwip_printf("  canstatus                         - show CAN RX counter and verification status");
    Ifx_Lwip_printf("  lin                               - send the default LIN frame (\"Hello World!\")");
    Ifx_Lwip_printf("  lin <text>                        - send a LIN frame with the given text (max 12 chars)");
    Ifx_Lwip_printf("  eray                              - show the FlexRay (ERAY0 channel A) status");
    Ifx_Lwip_printf("  led on | led off                  - control the LED on P13.0 (low-level active)");
}

static void printInfo(void)
{
    Ifx_Lwip_printf("Core assignment of this merged application:");
    Ifx_Lwip_printf("  CPU0 - Ethernet (lwIP) + this UART shell (ASCLIN9, P01.5/P01.7, 115200)");
    Ifx_Lwip_printf("  CPU1 - CAN / CAN-FD (CAN0 node3, TX P20.3 / RX P20.0)");
    Ifx_Lwip_printf("  CPU2 - LIN master (ASCLIN2, 19200 baud, TX P10.5 / RX P10.6)");
    Ifx_Lwip_printf("  CPU3 - FlexRay (ERAY0 channel A, RXD P14.8 / TXD P14.10 / TXEN P14.9 / EN P32.3)");
}

/* Execute the "static" command. args points to the text after "static" (may be empty). */
static void cmdStatic(char *args)
{
    uint8 ip[4], nm[4], gw[4];
    int   i;

    if (*args == 0)
    {
        /* No arguments: fall back to the defaults configured in Configuration.h */
        ip[0] = STATIC_IP_O1; ip[1] = STATIC_IP_O2; ip[2] = STATIC_IP_O3; ip[3] = STATIC_IP_O4;
        nm[0] = STATIC_NM_O1; nm[1] = STATIC_NM_O2; nm[2] = STATIC_NM_O3; nm[3] = STATIC_NM_O4;
        gw[0] = STATIC_GW_O1; gw[1] = STATIC_GW_O2; gw[2] = STATIC_GW_O3; gw[3] = STATIC_GW_O4;
        Ifx_Lwip_printf("Using the default static configuration from Configuration.h");
    }
    else
    {
        uint32 o[12];
        int    n = sscanf(args, "%u.%u.%u.%u %u.%u.%u.%u %u.%u.%u.%u",
                          &o[0], &o[1], &o[2], &o[3],
                          &o[4], &o[5], &o[6], &o[7],
                          &o[8], &o[9], &o[10], &o[11]);
        if (n != 12)
        {
            Ifx_Lwip_printf("Invalid syntax. Usage: static A.B.C.D M.M.M.M G.G.G.G");
            return;
        }
        for (i = 0; i < 12; i++)
        {
            if (o[i] > 255)
            {
                Ifx_Lwip_printf("Invalid octet value %u (must be 0..255)", o[i]);
                return;
            }
        }
        for (i = 0; i < 4; i++)
        {
            ip[i] = (uint8)o[i];
            nm[i] = (uint8)o[i + 4];
            gw[i] = (uint8)o[i + 8];
        }
    }

    Ifx_Lwip_useStaticIp(ip, nm, gw);
    Ifx_Lwip_printf("Static IP applied: %u.%u.%u.%u  mask %u.%u.%u.%u  gateway %u.%u.%u.%u",
                    (uint32)ip[0], (uint32)ip[1], (uint32)ip[2], (uint32)ip[3],
                    (uint32)nm[0], (uint32)nm[1], (uint32)nm[2], (uint32)nm[3],
                    (uint32)gw[0], (uint32)gw[1], (uint32)gw[2], (uint32)gw[3]);
}

/* Execute the "can" command: ask CPU1 to transmit the 4 CAN / CAN-FD test frames. */
static void cmdCan(void)
{
    g_canTxRequest = 1;
    Ifx_Lwip_printf("CAN TX requested: CPU1 will send the 4 test frames");
    Ifx_Lwip_printf("  ID 0x444    (standard, classic, 8 bytes)");
    Ifx_Lwip_printf("  ID 0x1234567 (extended, classic, 8 bytes)");
    Ifx_Lwip_printf("  ID 0x777    (standard, CAN-FD, 32 bytes)");
    Ifx_Lwip_printf("  ID 0xAABBCCD (extended, CAN-FD + BRS, 64 bytes)");
}

/* Execute the "lin" command: send a LIN frame on ASCLIN2 (CPU2). */
static void cmdLin(char *args)
{
    uint8 i;
    uint8 len;

    if (*args == 0)
    {
        /* No arguments: use the default demo payload */
        const char *def = "Hello World!";
        len = 12;
        for (i = 0; i < len; i++)
        {
            g_linTxPayload[i] = (uint8)def[i];
        }
    }
    else
    {
        len = 0;
        while ((args[len] != 0) && (len < LIN_PAYLOAD_SIZE))
        {
            g_linTxPayload[len] = (uint8)args[len];
            len++;
        }
        if ((args[len] != 0) && (len == LIN_PAYLOAD_SIZE))
        {
            Ifx_Lwip_printf("Text truncated to %u characters (LIN payload limit)", (uint32)LIN_PAYLOAD_SIZE);
        }
    }

    for (i = len; i < LIN_PAYLOAD_SIZE; i++)                /* Zero-pad the rest of the payload       */
    {
        g_linTxPayload[i] = 0;
    }

    g_linTxRequest = 1;
    {
        char echoBuf[LIN_PAYLOAD_SIZE + 1];
        for (i = 0; i < len; i++)
        {
            echoBuf[i] = (char)g_linTxPayload[i];
        }
        echoBuf[len] = 0;
        Ifx_Lwip_printf("LIN TX requested: ID 0x80, %u bytes: '%s'", (uint32)len, echoBuf);
    }
}

/* Execute the "led" command: led on / led off (P13.0 is low-level active). */
static void cmdLed(char *args)
{
    if (strcmp(args, "on") == 0)
    {
        IfxPort_setPinLow(g_led1.port, g_led1.pinIndex);
        Ifx_Lwip_printf("LED (P13.0) ON");
    }
    else if (strcmp(args, "off") == 0)
    {
        IfxPort_setPinHigh(g_led1.port, g_led1.pinIndex);
        Ifx_Lwip_printf("LED (P13.0) OFF");
    }
    else
    {
        Ifx_Lwip_printf("Invalid syntax. Usage: led on | led off");
    }
}

/* Split the command line into command + arguments and execute it */
static void execCommand(char *line)
{
    char *args = line;

    while ((*args != 0) && (*args != ' '))
    {
        args++;
    }
    if (*args == ' ')
    {
        *args = 0;                                          /* Terminate the command token          */
        args++;
        while (*args == ' ')
        {
            args++;                                         /* Skip extra spaces                    */
        }
    }

    if (strcmp(line, "help") == 0)
    {
        printHelp();
    }
    else if (strcmp(line, "info") == 0)
    {
        printInfo();
    }
    else if (strcmp(line, "status") == 0)
    {
        Ifx_Lwip_printStatus();
    }
    else if (strcmp(line, "dhcp") == 0)
    {
        Ifx_Lwip_useDhcp();
    }
    else if (strcmp(line, "static") == 0)
    {
        cmdStatic(args);
    }
    else if (strcmp(line, "can") == 0)
    {
        cmdCan();
    }
    else if (strcmp(line, "canstatus") == 0)
    {
        printCanStatus();
    }
    else if (strcmp(line, "lin") == 0)
    {
        cmdLin(args);
    }
    else if (strcmp(line, "eray") == 0)
    {
        IfxErayDemo_printStatus();
    }
    else if (strcmp(line, "led") == 0)
    {
        cmdLed(args);
    }
    else if (line[0] != 0)
    {
        Ifx_Lwip_printf("Unknown command '%s' - type 'help'", line);
    }
}

void initUARTCommand(void)
{
    char crlf[] = "\r\n";
    sendUARTMessage(crlf, 2);
    Ifx_Lwip_printf("UART command interface ready. Type 'help' for the list of commands.");
    printPrompt();
}

void pollUARTCommand(void)
{
    sint32 ch;

    while ((ch = readUARTChar()) >= 0)
    {
        if (ch == '\r')
        {
            char crlf[] = "\r\n";
            g_lastWasCR = TRUE;
            sendUARTMessage(crlf, 2);
            g_cmdLine[g_cmdLen] = 0;
            execCommand(g_cmdLine);
            g_cmdLen = 0;
            printPrompt();
        }
        else if (ch == '\n')
        {
            if (!g_lastWasCR)                               /* Handle terminals that only send \n   */
            {
                char crlf[] = "\r\n";
                sendUARTMessage(crlf, 2);
                g_cmdLine[g_cmdLen] = 0;
                execCommand(g_cmdLine);
                g_cmdLen = 0;
                printPrompt();
            }
            g_lastWasCR = FALSE;
        }
        else
        {
            g_lastWasCR = FALSE;
            if ((ch == '\b') || (ch == 0x7F))               /* Backspace / DEL                      */
            {
                if (g_cmdLen > 0)
                {
                    char erase[] = "\b \b";
                    g_cmdLen--;
                    sendUARTMessage(erase, 3);
                }
            }
            else if ((g_cmdLen < (CMD_LINE_SIZE - 1)) && (ch >= 0x20))
            {
                char echo = (char)ch;
                g_cmdLine[g_cmdLen++] = echo;
                sendUARTMessage(&echo, 1);                  /* Echo the character                   */
            }
        }
    }
}