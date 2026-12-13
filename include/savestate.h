#ifndef SAVESTATE_H
#define SAVESTATE_H
#include <stddef.h>

/* Save-states (PES1 chunked format). savestate_size() returns the
 * exact byte count savestate_save() will produce for current state.
 *
 * PSRAM: when QSPI PSRAM is configured (qdev_psram_configure() /
 * -psram), a PSRM chunk {psram_bytes, flags(WRITABLE_M1),
 * flash_bytes, xip_ctrl, raw backing bytes} is emitted; when PSRAM
 * is disabled no chunk is emitted and sizes are unchanged. On load:
 * no chunk -> configured PSRAM zeroed, gate closed; chunk with no
 * PSRAM configured -> auto-configured to the saved size; chunk
 * larger than configured -> truncated to the configured size with
 * a warning; chunk claiming >16MiB -> load rejected. See the header
 * comment in src/savestate.c for the full compat rules. */
size_t savestate_size(void);
int savestate_save(void *out, size_t cap, size_t *out_len);
int savestate_load(const void *in, size_t len);
int savestate_save_file(const char *path);
int savestate_load_file(const char *path);

#endif
