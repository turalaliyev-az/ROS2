ENTRY(Reset_Handler)

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 252K  /* last two 2K pages = saved settings (left, right) */
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 48K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : {
    *(.text*)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH

  _sidata = LOADADDR(.data);
  .data : {
    _sdata = .;
    . += 4;                    /* left motor dbg at 0x20000004 (SWD tools) */
    KEEP(*(.dbg0))
    . = _sdata + 0x100;        /* right motor dbg at 0x20000100 */
    KEEP(*(.dbg1))
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH

  .bss (NOLOAD) : {
    _sbss = .;
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  .noinit (NOLOAD) : {              /* not cleared at reset: crash record */
    *(.noinit*)
    . = ALIGN(4);
    _end_noinit = .;
  } > RAM

  /* keep at least 1 KB for the stack */
  ASSERT(_end_noinit + 2048 <= _estack, "RAM overflow")
}
