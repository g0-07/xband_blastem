/* The box's ROM and the serial driver for it, see xband_firmware.h. */
#include <string.h>
#include "xband_firmware.h"
#include "zlib/zlib.h"

#define ROM_CRC 0x2C779CE9
#define FOOTER 12       /* checksums of ROM, patched ROM and patch */

int xband_rom_is_original(uint8_t const *rom, uint32_t size)
{
	if (size < XBAND_ROM_SIZE) return 0;
	if (crc32(0, rom, XBAND_ROM_SIZE) == ROM_CRC) return 1;
	uint32_t crc = 0;
	for (uint32_t i = 0; i < XBAND_ROM_SIZE; i += 2) {
		uint8_t const word[] = {rom[i + 1], rom[i]};
		crc = crc32(crc, word, 2);
	}
	return crc == ROM_CRC ? 2 : 0;
}

static uint32_t checksum(uint8_t const *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint64_t number(uint8_t const **p, uint8_t const *end)
{
	uint64_t n = 0, unit = 1;
	while (*p < end) {
		uint8_t byte = *(*p)++;
		n += (byte & 0x7F) * unit;
		if (byte & 0x80 || unit >> 49) break;
		unit <<= 7;
		n += unit;
	}
	return n;
}

char const *xband_rom_add_driver(uint8_t *rom, uint32_t size, uint8_t const *patch, uint32_t patch_size)
{
	int kind = xband_rom_is_original(rom, size);
	if (!kind) return "this is not the XBAND ROM version 1.0";
	if (kind == 2) {
		for (uint32_t i = 0; i < XBAND_ROM_SIZE; i += 2) {
			uint8_t first = rom[i];
			rom[i] = rom[i + 1];
			rom[i + 1] = first;
		}
	}
	if (patch_size < 4 + 4 + FOOTER || memcmp(patch, "BPS1", 4)) return "the patch is not a BPS file";
	uint8_t const *p = patch + 4, *end = patch + patch_size - FOOTER;
	if (crc32(0, patch, patch_size - 4) != checksum(end + 8)) return "the patch file is damaged";
	if (number(&p, end) != XBAND_ROM_SIZE || number(&p, end) != XBAND_ROM_SIZE || checksum(end) != ROM_CRC) {
		return "the patch is for another ROM";
	}
	uint64_t note = number(&p, end);
	if (note > (uint64_t)(end - p)) return "the patch is incomplete";
	p += note;
	uint32_t at = 0;
	while (p < end) {
		uint64_t step = number(&p, end), length = (step >> 2) + 1;
		if (length > XBAND_ROM_SIZE - at) return "the patch is too long";
		if ((step & 3) == 1) {                 /* new bytes */
			if (length > (uint64_t)(end - p)) return "the patch is incomplete";
			memcpy(rom + at, p, length);
			p += length;
		} else if (step & 3) {                 /* build.py never moves parts of the ROM */
			return "the patch wants to copy parts of the ROM";
		}
		at += length;
	}
	if (at != XBAND_ROM_SIZE || crc32(0, rom, XBAND_ROM_SIZE) != checksum(end + 4)) {
		return "the patched ROM has the wrong checksum";
	}
	return NULL;
}
