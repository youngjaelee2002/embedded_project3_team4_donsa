#include "xil_printf.h"

__attribute__((noreturn))
void __assert_func(const char *file, int line, const char *function, const char *expression)
{
    (void)function;
    xil_printf("OCM assertion: %s:%d %s\r\n", file, line, expression);
    for (;;) {}
}
