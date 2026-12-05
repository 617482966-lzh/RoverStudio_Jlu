/* STM32F407VET6: confirmed by workspace device selection and 512 KB SWD probe. */
ENTRY(Reset_Handler)

MEMORY
{
    FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
    RAM    (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    CCMRAM (rwx) : ORIGIN = 0x10000000, LENGTH = 64K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);
_stack_size = 4K;
_stack_limit = _estack - _stack_size;
_sstack = _stack_limit;
_libc_heap_size = 8K;

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(512);
        KEEP(*(.isr_vector))
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text .text.*)
        *(.rodata .rodata.*)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
        _etext = .;
    } > FLASH

    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH
    .preinit_array :
    {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH
    .init_array :
    {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH
    .fini_array :
    {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH

    _sidata = LOADADDR(.data);
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH
    .bss (NOLOAD) :
    {
        . = ALIGN(8);
        _sbss = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(8);
        _ebss = .;
    } > RAM
    .libc_heap (NOLOAD) :
    {
        . = ALIGN(8);
        _end = .;
        PROVIDE(end = .);
        _heap_start = .;
        . += _libc_heap_size;
        _heap_end = .;
    } > RAM
    /* Account for the minimum MSP space without padding the entire free RAM
     * gap into the ELF. The actual MSP starts at _estack; ASSERT below checks
     * the heap never reaches its bottom (_stack_limit). */
    .stack_reservation (NOLOAD) :
    {
        . = ALIGN(8);
        . += _stack_size;
    } > RAM
    .ccmram (NOLOAD) :
    {
        . = ALIGN(4);
        _sccmram = .;
        *(.ccmram .ccmram.*)
        . = ALIGN(4);
        _eccmram = .;
    } > CCMRAM

    /DISCARD/ : { *(.note.GNU-stack) }
}

ASSERT(_heap_end <= _stack_limit, "RAM overflow: static data/libc heap overlaps MSP stack")
