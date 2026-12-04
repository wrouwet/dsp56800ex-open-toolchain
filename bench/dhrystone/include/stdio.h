/* Minimal <stdio.h> for Dhrystone: printf comes from runtime/printf.c. */
#ifndef DHRY_PORT_STDIO_H
#define DHRY_PORT_STDIO_H
int printf(const char *fmt, ...);
#endif
