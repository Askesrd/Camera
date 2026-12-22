#ifndef XY_H
#define XY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void xy_init(void);
void xy_pc_byte(uint8_t byte, uint32_t now);
void xy_asi_byte(uint8_t byte, uint32_t now);
void xy_rx_error(bool asi, uint32_t now);
void xy_poll(uint32_t now);

/* Implemented by the STM32 UART code or by the offline test. */
bool xy_write_pc(const char *text, size_t len);
bool xy_write_asi(const char *text, size_t len);

#endif
