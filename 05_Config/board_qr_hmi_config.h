#ifndef BOARD_QR_HMI_CONFIG_H
#define BOARD_QR_HMI_CONFIG_H

/* U12 USART3 receives scanner data and transmits display commands. */
#define BOARD_QR_UART_HANDLE huart3
#define BOARD_TJC_UART_HANDLE huart3

/* Discard an unfinished scan after this gap between bytes. */
#define BOARD_QR_RX_GAP_MS 100U
#define BOARD_TJC_TX_TIMEOUT_MS 20U

#endif
