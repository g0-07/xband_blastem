/* Test of xband_firmware.c: make xband_firmware_test, then
 *   ./xband_firmware_test <dump of ROM 1.0> <fredserial.bps> <patched ROM> */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "xband_firmware.h"
#include "zlib/zlib.h"

static uint8_t *load(char const *path, uint32_t *size)
{
	FILE *f = fopen(path, "rb");
	assert(f);
	uint8_t *data = malloc(1 << 20);
	*size = fread(data, 1, 1 << 20, f);
	fclose(f);
	return data;
}

int main(int argc, char **argv)
{
	assert(argc == 4);
	uint32_t size, patch_size, want_size;
	uint8_t *dump = load(argv[1], &size), *patch = load(argv[2], &patch_size), *want = load(argv[3], &want_size);
	uint8_t *rom = malloc(1 << 20);
	assert(size == XBAND_ROM_SIZE && want_size == size);

	/* the dump as it is, also with padding behind it */
	memcpy(rom, dump, size);
	memset(rom + size, 0xFF, size);
	assert(xband_rom_is_original(rom, 2 * size) == 1);
	assert(!xband_rom_add_driver(rom, 2 * size, patch, patch_size) && !memcmp(rom, want, size));
	assert(rom[size] == 0xFF);

	/* the patched ROM is no original and is left alone */
	assert(!xband_rom_is_original(rom, size) && xband_rom_add_driver(rom, size, patch, patch_size));
	assert(!memcmp(rom, want, size));

	/* swapped bytes */
	for (uint32_t i = 0; i < size; i++) rom[i] = dump[i ^ 1];
	assert(xband_rom_is_original(rom, size) == 2);
	assert(!xband_rom_add_driver(rom, size, patch, patch_size) && !memcmp(rom, want, size));

	/* other ROMs */
	memcpy(rom, dump, size);
	assert(!xband_rom_is_original(rom, size - 1));
	rom[1000] ^= 1;
	assert(!xband_rom_is_original(rom, size) && xband_rom_add_driver(rom, size, patch, patch_size));

	/* no single damaged byte and no missing end gets through, nothing is read or written outside */
	for (uint32_t i = 0; i < patch_size; i++) {
		uint8_t *bad = malloc(patch_size);
		memcpy(bad, patch, patch_size);
		bad[i] ^= 1 << i % 8;
		memcpy(rom, dump, size);
		assert(xband_rom_add_driver(rom, size, bad, patch_size));
		uint32_t crc = crc32(0, bad, patch_size - 4);          /* the same with a matching checksum */
		for (int k = 0; k < 4; k++) bad[patch_size - 4 + k] = crc >> 8 * k;
		memcpy(rom, dump, size);
		assert(i >= patch_size - 4 || xband_rom_add_driver(rom, size, bad, patch_size));
		free(bad);
		bad = malloc(i + 1);
		memcpy(bad, patch, i);
		assert(xband_rom_add_driver(memcpy(rom, dump, size), size, bad, i));
		free(bad);
	}
	puts("firmware tests passed");
	return 0;
}
