/*
 * xband_firmware.h - the box's ROM and the serial driver for it.
 *
 * The player brings a dump of an XBAND cartridge, ROM version 1.0. Its modem
 * driver wants a telephone line, so a driver for a serial line takes its place
 * while the ROM is loaded. That driver is the BPS patch firmware/fredserial.bps
 * (github.com/g0-07/xband_fredserial). No part of the ROM is in this program,
 * and the patched ROM never gets onto the disk.
 */
#ifndef XBAND_FIRMWARE_H_
#define XBAND_FIRMWARE_H_

#include <stdint.h>

#define XBAND_ROM_SIZE (512 * 1024)

/* Does this start with a dump of ROM version 1.0? 0 = no, 1 = yes, 2 = yes, but
 * with the two bytes of every word swapped, the way chip programmers write it. */
int xband_rom_is_original(uint8_t const *rom, uint32_t size);

/* Puts the driver into such a dump (and the bytes in order). Returns NULL, or
 * what is wrong with the patch; the ROM is of no use then. */
char const *xband_rom_add_driver(uint8_t *rom, uint32_t size, uint8_t const *patch, uint32_t patch_size);

#endif /* XBAND_FIRMWARE_H_ */
