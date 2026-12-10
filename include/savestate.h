#ifndef SAVESTATE_H
#define SAVESTATE_H
#include <stddef.h>

/* Save-states (PES1 chunked format). savestate_size() returns the
 * exact byte count savestate_save() will produce for current state. */
size_t savestate_size(void);
int savestate_save(void *out, size_t cap, size_t *out_len);
int savestate_load(const void *in, size_t len);
int savestate_save_file(const char *path);
int savestate_load_file(const char *path);

#endif
