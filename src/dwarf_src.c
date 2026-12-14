/*
 * DWARF .debug_line parser (DWARF v2-v5 programs, ELF32-LE input).
 * Host-side source mapping for the TUI; see dwarf_src.h for scope.
 * All reads are bounds-checked against the section buffer; a
 * malformed section fails the load rather than reading wild.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dwarf_src.h"

typedef struct {
    uint32_t addr;
    uint32_t line;
    char *file;             /* owned */
} dwarf_row_t;

static dwarf_row_t *g_rows = NULL;
static size_t g_nrows = 0, g_caprows = 0;

int dwarf_src_loaded(void) { return g_rows != NULL; }
int dwarf_src_entry_count(void) { return (int)g_nrows; }

void dwarf_src_unload(void) {
    for (size_t i = 0; i < g_nrows; i++) free(g_rows[i].file);
    free(g_rows);
    g_rows = NULL; g_nrows = g_caprows = 0;
}

static int rows_push(uint32_t addr, uint32_t line, const char *file) {
    if (g_nrows >= (1u << 20)) return -1;
    if (g_nrows == g_caprows) {
        size_t nc = g_caprows ? g_caprows * 2 : 1024;
        dwarf_row_t *nr = (dwarf_row_t *)realloc(g_rows, nc * sizeof(*nr));
        if (!nr) return -1;
        g_rows = nr; g_caprows = nc;
    }
    g_rows[g_nrows].addr = addr;
    g_rows[g_nrows].line = line;
    g_rows[g_nrows].file = strdup(file ? file : "");
    if (!g_rows[g_nrows].file) return -1;
    g_nrows++;
    return 0;
}

static int row_cmp(const void *a, const void *b) {
    uint32_t x = ((const dwarf_row_t *)a)->addr;
    uint32_t y = ((const dwarf_row_t *)b)->addr;
    return x < y ? -1 : x > y ? 1 : 0;
}

int dwarf_src_lookup(uint32_t addr, char *file_out, int file_sz,
                     uint32_t *line_out) {
    if (!g_rows || g_nrows == 0) return 0;
    size_t lo = 0, hi = g_nrows;
    while (lo < hi) {
        size_t mid = (lo + hi) / 2;
        if (g_rows[mid].addr <= addr) lo = mid + 1;
        else hi = mid;
    }
    if (lo == 0) return 0;
    const dwarf_row_t *r = &g_rows[lo - 1];
    if (line_out) *line_out = r->line;
    if (file_out && file_sz > 0)
        snprintf(file_out, (size_t)file_sz, "%s", r->file);
    return 1;
}

/* ---- bounded cursor readers over a section buffer ---- */
typedef struct {
    const uint8_t *p, *end;
    int err;
} cur_t;

static uint32_t cur_u8(cur_t *c) {
    if (c->p >= c->end) { c->err = 1; return 0; }
    return *c->p++;
}
static uint16_t cur_u16(cur_t *c) {
    if (c->end - c->p < 2) { c->err = 1; return 0; }
    uint16_t v = (uint16_t)c->p[0] | ((uint16_t)c->p[1] << 8);
    c->p += 2;
    return v;
}
static uint32_t cur_u32(cur_t *c) {
    if (c->end - c->p < 4) { c->err = 1; return 0; }
    uint32_t v = (uint32_t)c->p[0] | ((uint32_t)c->p[1] << 8) |
                 ((uint32_t)c->p[2] << 16) | ((uint32_t)c->p[3] << 24);
    c->p += 4;
    return v;
}
static uint64_t cur_u64(cur_t *c) {
    if (c->end - c->p < 8) { c->err = 1; return 0; }
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v |= (uint64_t)c->p[i] << (8 * i);
    c->p += 8;
    return v;
}
static uint64_t cur_uleb(cur_t *c) {
    uint64_t r = 0;
    int shift = 0;
    for (;;) {
        uint32_t b = cur_u8(c);
        if (c->err) return 0;
        if (shift < 64) r |= (uint64_t)(b & 0x7F) << shift;
        shift += 7;
        if (!(b & 0x80)) break;
        if (shift > 70) { c->err = 1; return 0; }
    }
    return r;
}
static int64_t cur_sleb(cur_t *c) {
    uint64_t r = 0;
    int shift = 0;
    uint32_t b = 0;
    for (;;) {
        b = cur_u8(c);
        if (c->err) return 0;
        if (shift < 64) r |= (uint64_t)(b & 0x7F) << shift;
        shift += 7;
        if (!(b & 0x80)) break;
        if (shift > 70) { c->err = 1; return 0; }
    }
    if (shift < 64 && (b & 0x40)) r |= (~0ull << shift);
    return (int64_t)r;
}
static const char *cur_cstr(cur_t *c) {
    const char *s = (const char *)c->p;
    const uint8_t *q = c->p;
    while (q < c->end && *q) q++;
    if (q >= c->end) { c->err = 1; return ""; }
    c->p = q + 1;
    return s;
}
static void cur_skip(cur_t *c, size_t n) {
    if ((size_t)(c->end - c->p) < n) { c->err = 1; return; }
    c->p += n;
}

/* ---- section buffers (set by dwarf_src_load) ---- */
static const uint8_t *sec_str = NULL, *sec_line_str = NULL, *sec_stroff = NULL;
static size_t sec_str_len = 0, sec_line_str_len = 0, sec_stroff_len = 0;

/* Read a DWARF form. When `want_str`/`want_u64` non-NULL and the form
 * carries that class, the value is captured; the cursor always
 * advances past the form. Returns 0 ok, -1 malformed/unsupported. */
static int dwarf_read_form(cur_t *c, uint32_t form, int dwarf64, int addr_size,
                           const char **str_out, uint64_t *u64_out) {
    if (str_out) *str_out = NULL;
    if (u64_out) *u64_out = 0;
    switch (form) {
    case 0x01: { /* addr */
        uint64_t v = 0;
        for (int i = 0; i < addr_size && i < 8; i++)
            v |= (uint64_t)cur_u8(c) << (8 * i);
        if (addr_size > 8) cur_skip(c, (size_t)addr_size - 8);
        if (u64_out) *u64_out = v;
        break;
    }
    case 0x03: { uint32_t n = cur_u16(c); cur_skip(c, n); break; } /* block2 */
    case 0x04: { uint32_t n = cur_u32(c); cur_skip(c, n); break; } /* block4 */
    case 0x05: { uint32_t v = cur_u16(c); if (u64_out) *u64_out = v; break; }
    case 0x06: { uint32_t v = cur_u32(c); if (u64_out) *u64_out = v; break; }
    case 0x07: { uint64_t v = cur_u64(c); if (u64_out) *u64_out = v; break; } /* data8 */
    case 0x08: { const char *s = cur_cstr(c); if (str_out) *str_out = s; break; } /* string */
    case 0x09: { uint64_t n = cur_uleb(c); cur_skip(c, (size_t)n); break; } /* block */
    case 0x0a: { uint32_t n = cur_u8(c); cur_skip(c, n); break; } /* block1 */
    case 0x0b: { uint32_t v = cur_u8(c); if (u64_out) *u64_out = v; break; } /* data1 */
    case 0x0c: { uint32_t v = cur_u8(c); if (u64_out) *u64_out = v; break; } /* flag */
    case 0x0d: { int64_t v = cur_sleb(c); if (u64_out) *u64_out = (uint64_t)v; break; }
    case 0x0e: case 0x17: { /* strp / sec_offset */
        uint64_t off = dwarf64 ? cur_u64(c) : cur_u32(c);
        if (str_out && form == 0x0e && sec_str && off < sec_str_len)
            *str_out = (const char *)sec_str + off;
        break;
    }
    case 0x0f: { uint64_t v = cur_uleb(c); if (u64_out) *u64_out = v; break; } /* udata */
    case 0x10: { /* ref_addr: 4 (dwarf32) / 8 (dwarf64) in DWARF3+ */
        if (dwarf64) (void)cur_u64(c); else (void)cur_u32(c);
        break;
    }
    case 0x11: (void)cur_u8(c); break;    /* ref1 */
    case 0x12: (void)cur_u16(c); break;   /* ref2 */
    case 0x13: (void)cur_u32(c); break;   /* ref4 */
    case 0x14: (void)cur_u64(c); break;   /* ref8 */
    case 0x15: (void)cur_uleb(c); break;  /* ref_udata */
    case 0x16: {                          /* indirect */
        uint32_t f2 = (uint32_t)cur_uleb(c);
        return dwarf_read_form(c, f2, dwarf64, addr_size, str_out, u64_out);
    }
    case 0x18: { uint64_t n = cur_uleb(c); cur_skip(c, (size_t)n); break; } /* exprloc */
    case 0x19: break;                     /* flag_present: zero bytes */
    case 0x1a: case 0x25: case 0x26: case 0x27: case 0x28: { /* strx* */
        uint64_t idx;
        if (form == 0x1a) idx = cur_uleb(c);
        else if (form == 0x25) idx = cur_u8(c);
        else if (form == 0x26) idx = cur_u16(c);
        else if (form == 0x27) idx = cur_u8(c) | ((uint32_t)cur_u8(c) << 8) |
                                     ((uint32_t)cur_u8(c) << 16);
        else idx = cur_u32(c);
        if (u64_out) *u64_out = idx;
        if (str_out && sec_str && sec_stroff) {
            /* First-contribution assumption (see header scope note). */
            size_t base = 8;
            size_t ent = dwarf64 ? 8 : 4;
            size_t offpos = base + (size_t)idx * ent;
            if (offpos + ent <= sec_stroff_len) {
                uint64_t so = 0;
                for (size_t i = 0; i < ent; i++)
                    so |= (uint64_t)sec_stroff[offpos + i] << (8 * i);
                if (so < sec_str_len) *str_out = (const char *)sec_str + so;
            }
        }
        break;
    }
    case 0x1b: case 0x29: case 0x2a: case 0x2b: case 0x2c: { /* addrx* */
        if (form == 0x1b) (void)cur_uleb(c);
        else if (form == 0x29) (void)cur_u8(c);
        else if (form == 0x2a) (void)cur_u16(c);
        else if (form == 0x2b) { (void)cur_u8(c); (void)cur_u8(c); (void)cur_u8(c); }
        else (void)cur_u32(c);
        break;
    }
    case 0x1e: cur_skip(c, 16); break;    /* data16 */
    case 0x1f: {                          /* line_strp */
        uint64_t off = dwarf64 ? cur_u64(c) : cur_u32(c);
        if (str_out && sec_line_str && off < sec_line_str_len)
            *str_out = (const char *)sec_line_str + off;
        break;
    }
    case 0x20: cur_skip(c, 8); break;     /* ref_sig8 */
    case 0x21: break;                     /* implicit_const (in header: 0) */
    case 0x22: case 0x23: (void)cur_uleb(c); break; /* loclistx/rnglistx */
    case 0x24: (void)cur_u64(c); break;   /* ref_sup8 */
    case 0x1c: (void)cur_u32(c); break;   /* ref_sup4 */
    case 0x1d:                            /* strp_sup */
        if (dwarf64) (void)cur_u64(c); else (void)cur_u32(c);
        break;
    default:
        return -1;
    }
    return c->err ? -1 : 0;
}

/* Directory-index resolution. DWARF5: 0-based, entry 0 is the
 * compilation directory. DWARF v2-v4 producers differ: the spec
 * numbers the compilation directory 0 with the table's first entry
 * also being the comp_dir, while gcc emits a 1-based index into its
 * table (single-entry table = comp_dir, files use index 1). The
 * v2-v4 heuristic below satisfies the gcc single-directory case
 * (the common RP firmware shape) and the spec shape; a gcc
 * multi-directory comp-dir file may misresolve to a neighbouring
 * entry, which degrades to "source file not found" in the TUI. */
static const char *resolve_dir(char **dirs, size_t n, uint64_t idx, int is_v5) {
    if (!dirs || n == 0) return "";
    if (is_v5) return idx < n ? dirs[idx] : "";
    if (n == 1) return dirs[0];
    if (idx == 0) return dirs[0];
    if (idx < n) return dirs[idx];
    return dirs[n - 1];
}

static char *join_path(const char *dir, const char *name) {
    if (!name) name = "";
    if (name[0] == '/' || !dir || !dir[0]) return strdup(name);
    size_t dl = strlen(dir), nl = strlen(name);
    int slash = dl > 0 && dir[dl - 1] != '/';
    char *out = (char *)malloc(dl + (size_t)slash + nl + 1);
    if (!out) return NULL;
    memcpy(out, dir, dl);
    if (slash) out[dl++] = '/';
    memcpy(out + dl, name, nl + 1);
    return out;
}

/* Parse one line-program unit. Returns 0 ok (rows appended). */
static int parse_unit(const uint8_t *base, size_t len) {
    cur_t c = { base, base + len, 0 };
    uint32_t first32 = cur_u32(&c);
    int dwarf64 = 0;
    uint64_t unit_len;
    if (first32 == 0xFFFFFFFFu) {
        dwarf64 = 1;
        unit_len = cur_u64(&c);
    } else {
        unit_len = first32;
    }
    if (c.err || unit_len > len) return -1;
    const uint8_t *unit_end = base + (dwarf64 ? 12 : 4) + unit_len;
    if (unit_end > base + len) return -1;
    c.end = unit_end;

    uint16_t version = cur_u16(&c);
    if (version < 2 || version > 5) return -1;

    int addr_size = 4;
    uint64_t header_len;
    const uint8_t *prog;
    char **dirs = NULL, **files = NULL;   /* files: resolved paths */
    size_t ndirs = 0, nfiles = 0;
    int rc = -1;

    if (version == 5) {
        addr_size = (int)cur_u8(&c);
        (void)cur_u8(&c);                 /* segment selector size */
        const uint8_t *hl_pos = c.p;
        header_len = dwarf64 ? cur_u64(&c) : cur_u32(&c);
        prog = hl_pos + (dwarf64 ? 8 : 4) + header_len;
    } else {
        const uint8_t *hl_pos = c.p;
        header_len = dwarf64 ? cur_u64(&c) : cur_u32(&c);
        prog = hl_pos + (dwarf64 ? 8 : 4) + header_len;
    }
    if (c.err || prog > unit_end) goto done;

    uint8_t min_inst = (uint8_t)cur_u8(&c);
    if (version >= 4) (void)cur_u8(&c);   /* max_ops_per_inst */
    uint8_t default_is_stmt = (uint8_t)cur_u8(&c);
    int8_t line_base = (int8_t)cur_u8(&c);
    uint8_t line_range = (uint8_t)cur_u8(&c);
    uint8_t opcode_base = (uint8_t)cur_u8(&c);
    if (c.err || line_range == 0 || opcode_base == 0) goto done;
    for (int i = 1; i < opcode_base; i++) (void)cur_u8(&c);
    if (c.err) goto done;

    if (version == 5) {
        /* directory table */
        uint32_t nfmt = (uint32_t)cur_u8(&c);
        uint32_t dfmt[16][2];
        if (nfmt > 16) goto done;
        for (uint32_t i = 0; i < nfmt; i++) {
            dfmt[i][0] = (uint32_t)cur_uleb(&c);
            dfmt[i][1] = (uint32_t)cur_uleb(&c);
        }
        uint64_t ndir = cur_uleb(&c);
        if (ndir > 4096) goto done;
        dirs = (char **)calloc(ndir ? ndir : 1, sizeof(char *));
        if (!dirs) goto done;
        ndirs = (size_t)ndir;
        for (uint64_t i = 0; i < ndir; i++) {
            const char *path = "";
            const char *sp = NULL; (void)sp;
            for (uint32_t f = 0; f < nfmt; f++) {
                const char *sv = NULL;
                if (dwarf_read_form(&c, dfmt[f][1], dwarf64, addr_size,
                                    &sv, NULL) < 0) goto done;
                if (dfmt[f][0] == 1 && sv) path = sv;  /* DW_LNCT_path */
            }
            dirs[i] = strdup(path);
            if (!dirs[i]) goto done;
        }
        /* file table */
        uint32_t nffmt = (uint32_t)cur_u8(&c);
        uint32_t ffmt[16][2];
        if (nffmt > 16) goto done;
        for (uint32_t i = 0; i < nffmt; i++) {
            ffmt[i][0] = (uint32_t)cur_uleb(&c);
            ffmt[i][1] = (uint32_t)cur_uleb(&c);
        }
        uint64_t nfile = cur_uleb(&c);
        if (nfile > 16384) goto done;
        files = (char **)calloc(nfile ? nfile : 1, sizeof(char *));
        if (!files) goto done;
        nfiles = (size_t)nfile;
        for (uint64_t i = 0; i < nfile; i++) {
            const char *path = "";
            uint64_t diridx = 0;
            for (uint32_t f = 0; f < nffmt; f++) {
                const char *sv = NULL;
                uint64_t uv = 0;
                if (dwarf_read_form(&c, ffmt[f][1], dwarf64, addr_size,
                                    &sv, &uv) < 0) goto done;
                if (ffmt[f][0] == 1 && sv) path = sv;
                else if (ffmt[f][0] == 2) diridx = uv;
            }
            const char *dir = diridx < ndirs ? dirs[diridx] : "";
            files[i] = join_path(dir, path);
            if (!files[i]) goto done;
        }
    } else {
        /* v2-v4: directory strings, then file entries. */
        size_t capd = 16, capf = 16;
        dirs = (char **)calloc(capd, sizeof(char *));
        files = (char **)calloc(capf, sizeof(char *));
        if (!dirs || !files) goto done;
        for (;;) {
            const char *s = cur_cstr(&c);
            if (c.err || !s[0]) break;
            if (ndirs == capd) {
                capd *= 2;
                char **nd = (char **)realloc(dirs, capd * sizeof(char *));
                if (!nd) goto done;
                dirs = nd;
            }
            dirs[ndirs++] = strdup(s);
            if (!dirs[ndirs - 1]) goto done;
        }
        if (c.err) goto done;
        for (;;) {
            const char *s = cur_cstr(&c);
            if (c.err || !s[0]) break;
            uint64_t diridx = cur_uleb(&c);
            (void)cur_uleb(&c);           /* mtime */
            (void)cur_uleb(&c);           /* length */
            if (c.err) goto done;
            if (nfiles == capf) {
                capf *= 2;
                char **nf = (char **)realloc(files, capf * sizeof(char *));
                if (!nf) goto done;
                files = nf;
            }
            const char *dir = resolve_dir(dirs, ndirs, diridx, 0);
            files[nfiles++] = join_path(dir, s);
            if (!files[nfiles - 1]) goto done;
        }
        if (c.err) goto done;
    }
    if (c.p != prog) {
        /* Header parsing consumed a different count than declared:
         * trust the declared program start for standard opcodes,
         * but only if we landed at or before it. */
        if (c.p > prog) goto done;
        c.p = prog;
    }

    /* ---- line program state machine ---- */
    {
        uint32_t addr = 0, line = 1;
        uint32_t file = 1;
        int is_stmt = default_is_stmt;
        (void)is_stmt;
        c.end = unit_end;
        while (c.p < unit_end && !c.err) {
            uint8_t op = (uint8_t)cur_u8(&c);
            if (op == 0) {                          /* extended */
                uint64_t elen = cur_uleb(&c);
                const uint8_t *sub_end = c.p + elen;
                if (sub_end > unit_end) { c.err = 1; break; }
                uint8_t sub = (uint8_t)cur_u8(&c);
                if (sub == 1) {                     /* end_sequence */
                    addr = 0; line = 1; file = 1; is_stmt = default_is_stmt;
                } else if (sub == 2) {              /* set_address */
                    uint32_t a = 0;
                    int nb = addr_size < 8 ? addr_size : 8;
                    for (int i = 0; i < nb; i++)
                        a |= (uint32_t)cur_u8(&c) << (8 * i);
                    if (addr_size > 8) cur_skip(&c, (size_t)addr_size - 8);
                    addr = a;
                } else if (sub == 3) {              /* define_file (v<=4) */
                    const char *nm = cur_cstr(&c);
                    uint64_t di = cur_uleb(&c);
                    (void)cur_uleb(&c); (void)cur_uleb(&c);
                    if (!c.err) {
                        const char *dir = resolve_dir(dirs, ndirs, di, version == 5);
                        char *jp = join_path(dir, nm);
                        if (jp) {
                            /* defined files append at index nfiles+1 */
                            char **nf = (char **)realloc(files, (nfiles + 1) * sizeof(char *));
                            if (nf) { files = nf; files[nfiles++] = jp; }
                            else free(jp);
                        }
                    }
                } else if (sub == 4) {              /* set_discriminator */
                    (void)cur_uleb(&c);
                }
                c.p = sub_end;
            } else if (op < opcode_base) {          /* standard */
                switch (op) {
                case 1:                             /* copy */
                    if (file >= 1 && file <= nfiles) {
                        if (rows_push(addr, line, files[file - 1]) < 0) c.err = 1;
                    }
                    break;
                case 2: addr += (uint32_t)cur_uleb(&c) * min_inst; break;
                case 3: line = (uint32_t)((int32_t)line + (int32_t)cur_sleb(&c)); break;
                case 4: file = (uint32_t)cur_uleb(&c); break;
                case 5: (void)cur_uleb(&c); break;  /* set_column */
                case 6: is_stmt = !is_stmt; break;
                case 7: break;                      /* basic_block */
                case 8: addr += (uint32_t)(((255 - opcode_base) / line_range) * min_inst); break;
                case 9: addr += cur_u16(&c); break; /* fixed_advance_pc */
                case 10: (void)cur_uleb(&c); break; /* set_isa (DWARF>=3) */
                default: c.err = 1; break;
                }
            } else {                                /* special opcode */
                uint32_t adj = op - opcode_base;
                addr += (adj / line_range) * min_inst;
                line = (uint32_t)((int32_t)line + line_base + (int32_t)(adj % line_range));
                if (file >= 1 && file <= nfiles) {
                    if (rows_push(addr, line, files[file - 1]) < 0) c.err = 1;
                }
            }
        }
        if (c.err) goto done;
    }
    rc = 0;

done:
    if (dirs) { for (size_t i = 0; i < ndirs; i++) free(dirs[i]); free(dirs); }
    if (files) { for (size_t i = 0; i < nfiles; i++) free(files[i]); free(files); }
    return rc;
}

/* ---- ELF32-LE section discovery ---- */
static uint16_t rd16le(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t rd32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int dwarf_src_load(const char *elf_path) {
    dwarf_src_unload();
    sec_str = sec_line_str = sec_stroff = NULL;
    sec_str_len = sec_line_str_len = sec_stroff_len = 0;
    if (!elf_path) return -1;

    FILE *fp = fopen(elf_path, "rb");
    if (!fp) {
        fprintf(stderr, "[dwarf] cannot open %s\n", elf_path);
        return -1;
    }
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return -1; }
    long fsz = ftell(fp);
    if (fsz < 52 || fsz > (128L << 20)) { fclose(fp); return -1; }
    rewind(fp);
    uint8_t *img = (uint8_t *)malloc((size_t)fsz);
    if (!img) { fclose(fp); return -1; }
    if (fread(img, 1, (size_t)fsz, fp) != (size_t)fsz) {
        free(img); fclose(fp); return -1;
    }
    fclose(fp);

    if (memcmp(img, "\177ELF", 4) != 0 || img[4] != 1 || img[5] != 1) {
        fprintf(stderr, "[dwarf] %s: not a 32-bit little-endian ELF\n", elf_path);
        free(img);
        return -1;
    }
    uint32_t shoff = rd32le(img + 0x20);
    uint16_t shentsize = rd16le(img + 0x2E);
    uint32_t shnum = rd16le(img + 0x30);
    uint32_t shstrndx = rd16le(img + 0x32);
    if (shoff == 0 || shentsize < 40) { free(img); return -1; }
    if (shnum == 0) {
        if ((size_t)shoff + 40 > (size_t)fsz) { free(img); return -1; }
        shnum = rd32le(img + shoff + 0x14);       /* sh_size of section 0 */
    }
    if (shstrndx == 0xFFFF) {
        if ((size_t)shoff + 40 > (size_t)fsz) { free(img); return -1; }
        shstrndx = rd32le(img + shoff + 0x18);    /* sh_link of section 0 */
    }
    if (shnum < 1 || shnum > 4096 ||
        (size_t)shoff + (size_t)shnum * shentsize > (size_t)fsz ||
        shstrndx >= shnum) {
        free(img);
        return -1;
    }
    /* shstrtab bounds */
    const uint8_t *shstr = img + shoff + (size_t)shstrndx * shentsize;
    uint32_t str_off = rd32le(shstr + 0x10), str_size = rd32le(shstr + 0x14);
    if ((size_t)str_off + str_size > (size_t)fsz) { free(img); return -1; }

    const uint8_t *line_sec = NULL;
    size_t line_len = 0;
    for (uint32_t i = 0; i < shnum; i++) {
        const uint8_t *sh = img + shoff + (size_t)i * shentsize;
        uint32_t name_off = rd32le(sh);
        uint32_t soff = rd32le(sh + 0x10), ssize = rd32le(sh + 0x14);
        if (name_off >= str_size || soff + ssize > (size_t)fsz) continue;
        const char *nm = (const char *)img + str_off + name_off;
        if (strcmp(nm, ".debug_line") == 0 && !line_sec) {
            line_sec = img + soff; line_len = ssize;
        } else if (strcmp(nm, ".debug_str") == 0) {
            sec_str = img + soff; sec_str_len = ssize;
        } else if (strcmp(nm, ".debug_line_str") == 0) {
            sec_line_str = img + soff; sec_line_str_len = ssize;
        } else if (strcmp(nm, ".debug_str_offsets") == 0) {
            sec_stroff = img + soff; sec_stroff_len = ssize;
        }
    }
    if (!line_sec) {
        fprintf(stderr, "[dwarf] %s: no .debug_line section\n", elf_path);
        free(img);
        return -1;
    }

    int rc = 0;
    size_t off = 0;
    while (off < line_len) {
        const uint8_t *unit = line_sec + off;
        size_t remain = line_len - off;
        uint32_t first = remain >= 4 ? rd32le(unit) : 0;
        uint64_t ulen;
        size_t field;
        if (first == 0xFFFFFFFFu) {
            if (remain < 12) { rc = -1; break; }
            ulen = 0;
            for (int i = 0; i < 8; i++)
                ulen |= (uint64_t)unit[4 + i] << (8 * i);
            field = 12;
        } else {
            ulen = first;
            field = 4;
        }
        if (ulen == 0 || field + ulen > remain) { rc = -1; break; }
        if (parse_unit(unit, field + (size_t)ulen) < 0) { rc = -1; break; }
        off += field + (size_t)ulen;
    }
    free(img);
    sec_str = sec_line_str = sec_stroff = NULL;  /* strings copied per row */
    if (rc < 0) {
        dwarf_src_unload();
        fprintf(stderr, "[dwarf] %s: malformed .debug_line\n", elf_path);
        return -1;
    }
    qsort(g_rows, g_nrows, sizeof(dwarf_row_t), row_cmp);
    fprintf(stderr, "[dwarf] %s: %d line rows\n", elf_path, (int)g_nrows);
    return 0;
}
