#define ESPEAK_PORT_IMPL 1
#include "espeak_port.h"

/* =========================================================================
 * 1. BLOCK ALLOCATOR IN EXTERNAL 16MB HYPERRAM (0x64100000 .. 0x64300000 = 2 MB)
 * ========================================================================= */
#define ESPEAK_ARENA_ADDR  ((uintptr_t)0x64100000UL)
#define ESPEAK_ARENA_SIZE  (2048U * 1024U)

typedef struct blk_hdr {
    size_t size;          /* Payload size in bytes (8-byte aligned) */
    uint32_t free_flag;   /* 1 = free, 0 = allocated */
    struct blk_hdr *next;
} blk_hdr_t;

static blk_hdr_t *s_heap_head = NULL;

static void arena_init(void)
{
    if (s_heap_head) return;
    s_heap_head = (blk_hdr_t *)ESPEAK_ARENA_ADDR;
    s_heap_head->size = ESPEAK_ARENA_SIZE - sizeof(blk_hdr_t);
    s_heap_head->free_flag = 1U;
    s_heap_head->next = NULL;
}

void *espeak_malloc(size_t size)
{
    arena_init();
    if (size == 0U) size = 8U;
    size = (size + 7U) & ~((size_t)7U);

    blk_hdr_t *cur = s_heap_head;
    while (cur) {
        if (cur->free_flag && cur->size >= size) {
            if (cur->size >= size + sizeof(blk_hdr_t) + 16U) {
                blk_hdr_t *nxt = (blk_hdr_t *)((uint8_t *)(cur + 1) + size);
                nxt->size = cur->size - size - sizeof(blk_hdr_t);
                nxt->free_flag = 1U;
                nxt->next = cur->next;
                cur->size = size;
                cur->next = nxt;
            }
            cur->free_flag = 0U;
            return (void *)(cur + 1);
        }
        cur = cur->next;
    }
    return NULL;
}

void *espeak_calloc(size_t nmemb, size_t size)
{
    size_t tot = nmemb * size;
    void *p = espeak_malloc(tot);
    if (p) memset(p, 0, tot);
    return p;
}

void espeak_free(void *ptr)
{
    if (!ptr) return;
    blk_hdr_t *blk = ((blk_hdr_t *)ptr) - 1;
    blk->free_flag = 1U;
    blk_hdr_t *cur = s_heap_head;
    while (cur && cur->next) {
        if (cur->free_flag && cur->next->free_flag) {
            cur->size += sizeof(blk_hdr_t) + cur->next->size;
            cur->next = cur->next->next;
        } else {
            cur = cur->next;
        }
    }
}

void *espeak_realloc(void *ptr, size_t size)
{
    if (!ptr) return espeak_malloc(size);
    if (size == 0U) { espeak_free(ptr); return NULL; }
    blk_hdr_t *blk = ((blk_hdr_t *)ptr) - 1;
    if (blk->size >= size) return ptr;
    void *np = espeak_malloc(size);
    if (np) {
        memcpy(np, ptr, blk->size);
        espeak_free(ptr);
    }
    return np;
}

char *espeak_strdup(const char *s)
{
    if (!s) return NULL;
    size_t len = strlen(s) + 1U;
    char *p = (char *)espeak_malloc(len);
    if (p) memcpy(p, s, len);
    return p;
}

/* =========================================================================
 * 2. VIRTUAL FLASH XIP FILESYSTEM FOR espeak-ng-data
 * ========================================================================= */
extern const uint8_t espeak_data_phontab[];     extern const size_t espeak_data_phontab_len;
extern const uint8_t espeak_data_phonindex[];   extern const size_t espeak_data_phonindex_len;
extern const uint8_t espeak_data_phondata[];    extern const size_t espeak_data_phondata_len;
extern const uint8_t espeak_data_intonations[]; extern const size_t espeak_data_intonations_len;
extern const uint8_t espeak_data_en_dict[];     extern const size_t espeak_data_en_dict_len;
extern const uint8_t espeak_data_lang_en[];     extern const size_t espeak_data_lang_en_len;
extern const uint8_t espeak_data_voice_m3[];    extern const size_t espeak_data_voice_m3_len;

typedef struct {
    const uint8_t *data;
    size_t len;
    size_t pos;
    int eof;
    int unget_c;
} espeak_vfile_t;

typedef struct {
    int idx;
    int kind; /* 0 = lang, 1 = voices */
    struct dirent ent;
} espeak_vdir_t;

static const uint8_t *lookup_vfile(const char *path, size_t *out_len, int *is_dir)
{
    if (is_dir) *is_dir = 0;
    if (!path) return NULL;

    size_t plen = strlen(path);
    if ((plen >= 14U && strcmp(path + plen - 14U, "espeak-ng-data") == 0) ||
        (plen >= 4U && strcmp(path + plen - 4U, "lang") == 0) ||
        (plen >= 6U && strcmp(path + plen - 6U, "voices") == 0)) {
        if (is_dir) *is_dir = 1;
        return (const uint8_t *)1;
    }

    if (strstr(path, "phontab"))     { *out_len = espeak_data_phontab_len;     return espeak_data_phontab; }
    if (strstr(path, "phonindex"))   { *out_len = espeak_data_phonindex_len;   return espeak_data_phonindex; }
    if (strstr(path, "phondata"))    { *out_len = espeak_data_phondata_len;    return espeak_data_phondata; }
    if (strstr(path, "intonations")) { *out_len = espeak_data_intonations_len; return espeak_data_intonations; }
    if (strstr(path, "en_dict"))     { *out_len = espeak_data_en_dict_len;     return espeak_data_en_dict; }
    if (strstr(path, "/m3") || strcmp(path, "m3") == 0 || strstr(path, "!v/m3")) {
        *out_len = espeak_data_voice_m3_len;
        return espeak_data_voice_m3;
    }
    if (strstr(path, "/en") || strcmp(path, "en") == 0 || strstr(path, "gmw/en")) {
        *out_len = espeak_data_lang_en_len;
        return espeak_data_lang_en;
    }
    return NULL;
}

FILE *espeak_fopen(const char *path, const char *mode)
{
    if (!path || (mode && strchr(mode, 'w'))) return NULL;
    size_t len = 0U;
    int is_dir = 0;
    const uint8_t *d = lookup_vfile(path, &len, &is_dir);
    if (!d || is_dir) return NULL;
    espeak_vfile_t *vf = (espeak_vfile_t *)espeak_malloc(sizeof(espeak_vfile_t));
    if (!vf) return NULL;
    vf->data = d;
    vf->len = len;
    vf->pos = 0U;
    vf->eof = 0;
    vf->unget_c = -1;
    return (FILE *)vf;
}

int espeak_fclose(FILE *fp)
{
    if (!fp || fp == stdin || fp == stdout || fp == stderr) return 0;
    espeak_free(fp);
    return 0;
}

size_t espeak_fread(void *ptr, size_t size, size_t nmemb, FILE *fp)
{
    if (!fp || !ptr || size == 0U || nmemb == 0U) return 0U;
    if (fp == stdin || fp == stdout || fp == stderr) return 0U;
    espeak_vfile_t *vf = (espeak_vfile_t *)fp;
    size_t req = size * nmemb;
    size_t avail = (vf->pos < vf->len) ? (vf->len - vf->pos) : 0U;
    if (req > avail) {
        req = avail;
        vf->eof = 1;
    }
    if (req > 0U) {
        memcpy(ptr, vf->data + vf->pos, req);
        vf->pos += req;
    }
    return req / size;
}

int espeak_fseek(FILE *fp, long offset, int whence)
{
    if (!fp || fp == stdin || fp == stdout || fp == stderr) return -1;
    espeak_vfile_t *vf = (espeak_vfile_t *)fp;
    long npos = 0;
    if (whence == SEEK_SET) npos = offset;
    else if (whence == SEEK_CUR) npos = (long)vf->pos + offset;
    else if (whence == SEEK_END) npos = (long)vf->len + offset;
    if (npos < 0) npos = 0;
    if ((size_t)npos > vf->len) npos = (long)vf->len;
    vf->pos = (size_t)npos;
    vf->eof = 0;
    vf->unget_c = -1;
    return 0;
}

long espeak_ftell(FILE *fp)
{
    if (!fp || fp == stdin || fp == stdout || fp == stderr) return 0L;
    return (long)((espeak_vfile_t *)fp)->pos;
}

int espeak_feof(FILE *fp)
{
    if (!fp || fp == stdin || fp == stdout || fp == stderr) return 1;
    return ((espeak_vfile_t *)fp)->eof;
}

int espeak_ferror(FILE *fp)
{
    (void)fp;
    return 0;
}

int espeak_fgetc(FILE *fp)
{
    if (!fp || fp == stdin || fp == stdout || fp == stderr) return EOF;
    espeak_vfile_t *vf = (espeak_vfile_t *)fp;
    if (vf->unget_c >= 0) {
        int c = vf->unget_c;
        vf->unget_c = -1;
        return c;
    }
    if (vf->pos >= vf->len) {
        vf->eof = 1;
        return EOF;
    }
    return (int)vf->data[vf->pos++];
}

char *espeak_fgets(char *s, int size, FILE *fp)
{
    if (!s || size <= 1 || !fp) return NULL;
    int i = 0;
    while (i < size - 1) {
        int c = espeak_fgetc(fp);
        if (c == EOF) {
            if (i == 0) return NULL;
            break;
        }
        s[i++] = (char)c;
        if (c == '\n') break;
    }
    s[i] = '\0';
    return s;
}

int espeak_ungetc(int c, FILE *fp)
{
    if (!fp || c == EOF) return EOF;
    ((espeak_vfile_t *)fp)->unget_c = c;
    return c;
}

int espeak_stat(const char *path, struct stat *st)
{
    if (!path || !st) return -1;
    memset(st, 0, sizeof(*st));
    size_t len = 0U;
    int is_dir = 0;
    const uint8_t *d = lookup_vfile(path, &len, &is_dir);
    if (!d) return -1;
    if (is_dir) {
        st->st_mode = S_IFDIR | 0555;
    } else {
        st->st_mode = S_IFREG | 0444;
        st->st_size = (off_t)len;
    }
    return 0;
}

DIR *espeak_opendir(const char *name)
{
    if (!name) return NULL;
    espeak_vdir_t *vd = (espeak_vdir_t *)espeak_calloc(1U, sizeof(espeak_vdir_t));
    if (!vd) return NULL;
    vd->kind = strstr(name, "voices") ? 1 : 0;
    vd->idx = 0;
    return (DIR *)vd;
}

struct dirent *espeak_readdir(DIR *dirp)
{
    if (!dirp) return NULL;
    espeak_vdir_t *vd = (espeak_vdir_t *)dirp;
    if (vd->idx > 0) return NULL;
    vd->idx++;
    snprintf(vd->ent.d_name, sizeof(vd->ent.d_name), "%s", vd->kind ? "m3" : "en");
    return &vd->ent;
}

int espeak_closedir(DIR *dirp)
{
    if (dirp) espeak_free(dirp);
    return 0;
}
