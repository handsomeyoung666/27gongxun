#ifndef BOARD_QR_HMI_CONFIG_H
#define BOARD_QR_HMI_CONFIG_H

/* U10 USART6: PC7 receives scanner data, PC6 sends display commands. */
#define BOARD_QR_UART_HANDLE huart6
#define BOARD_TJC_UART_HANDLE huart6

/* Discard an unfinished scan after this gap between bytes. */
#define BOARD_QR_RX_GAP_MS 100U
#define BOARD_TJC_TX_TIMEOUT_MS 20U

#endif
