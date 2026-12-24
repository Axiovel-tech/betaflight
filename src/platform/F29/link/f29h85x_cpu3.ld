/*
 * F29H85x, CPU3 image, flash bank mode 2.
 *
 * Flash: SPRSP93E memory map. A part with 2 MB of flash gives CPU3 two blocks of
 * 512 KB with a gap between them. The first 4 KB hold the boot certificate.
 * CPU1 sets the boot address of CPU3 to 0x10401000 and its NMI vector to
 * 0x10401040, so these two addresses are part of the contract in README.md.
 *
 * TI's linker has no KEEP(). The parameter group sections stay in the image
 * because PG_REGISTER marks the records with the "used" attribute.
 */
--entry_point=reset_vector
--retain="reset_vector"
--retain="nmi_vector"
--rom_model
--stack_size=0x2000
--heap_size=0
--unused_section_elimination=on
-llibc.a
-llibclang_rt.builtins.a

MEMORY
{
    CERT   (R)   : o = 0x10400000, l = 0x00001000
    VECT   (RX)  : o = 0x10401000, l = 0x00000100
    FLASH0 (RX)  : o = 0x10401100, l = 0x0007EF00
    FLASH1 (RX)  : o = 0x10500000, l = 0x00080000
    CPA    (RWX) : o = 0x20110000, l = 0x00010000   /* program-optimised RAM */
    CDA    (RW)  : o = 0x20120000, l = 0x0002C000   /* data-optimised RAM */
    STACK  (RW)  : o = 0x2014C000, l = 0x00003000   /* grows upwards into the unused rest */
    LINK   (RW)  : o = 0x2014F000, l = 0x00001000   /* last 4 KB: shared with CPU1 */
}

SECTIONS
{
    resetvector   : {} > 0x10401000, palign(8)
    nmivector     : {} > 0x10401040, palign(8)

    /* palign() on .text would prevent the split over two memories */
    .text         : {} >> FLASH0 | FLASH1
    .TI.ramfunc   : {} LOAD = FLASH1, RUN = CPA, table(BINIT), palign(16)
    .binit        : {} > FLASH1, palign(16)
    .cinit        : {} > FLASH1, palign(16)
    .const        : {} > FLASH1, palign(16)
    .rodata       : {} > FLASH1, palign(16)
    .init_array   : {} > FLASH1, palign(16)

    .pg_registry  :
    {
        __pg_registry_start = .;
        *(.pg_registry)
        __pg_registry_end = .;
    } > FLASH1, palign(16)

    .pg_resetdata :
    {
        __pg_resetdata_start = .;
        *(.pg_resetdata)
        __pg_resetdata_end = .;
    } > FLASH1, palign(16)

    .noinit       : {} > CDA, type = NOINIT
    .data         : {} > CDA
    .bss          : {} > CDA
    .sysmem       : {} > CDA
    .stack        : {} > STACK

    .f29_link     : {} > LINK, type = NOINIT
}

/* names that drivers/stack_check.c expects */
_estack = __TI_STACK_END;
_Min_Stack_Size = __TI_STACK_SIZE;
