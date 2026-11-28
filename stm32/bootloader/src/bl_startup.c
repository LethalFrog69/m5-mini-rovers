#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

void bl_main(void);

void bl_default_handler(void) {
    while (1) {
    }
}

void __attribute__((noreturn)) bl_reset_handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0U;
    }
    bl_main();
    while (1) {
    }
}

__attribute__((section(".bl_vector"), used))
const uintptr_t g_bl_vectors[16] = {
    (uintptr_t)&_estack,
    (uintptr_t)bl_reset_handler,
    (uintptr_t)bl_default_handler, // NMI
    (uintptr_t)bl_default_handler, // HardFault
    0U,
    0U,
    0U,
    0U,
    0U,
    0U,
    0U,
    (uintptr_t)bl_default_handler, // SVC
    0U,
    0U,
    (uintptr_t)bl_default_handler, // PendSV
    (uintptr_t)bl_default_handler  // SysTick
};
