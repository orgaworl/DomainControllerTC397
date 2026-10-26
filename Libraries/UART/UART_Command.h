#ifndef UART_COMMAND_H_
#define UART_COMMAND_H_

void initUARTCommand(void);     /* Print the welcome message and the first prompt       */
void pollUARTCommand(void);     /* Poll the UART for user input; call from the main loop */

#endif /* UART_COMMAND_H_ */