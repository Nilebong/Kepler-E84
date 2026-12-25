#ifndef ESPEAK_PORT_H
#define ESPEAK_PORT_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>
#include <sys/stat.h>
#include <dirent.h>
#include <limits.h>
#include <time.h>

#undef PATH_MAX
#define PATH_MAX 128

#ifdef __cplusplus
extern "C" {
#endif

/* Allocator backed by SOCMEM_RAM gfx_mem (0x26358000, 1.25 MB) */
void *espeak_malloc(size_t size);
void *espeak_calloc(size_t nmemb, size_t size);
void *espeak_realloc(void *ptr, size_t size);
void  espeak_free(void *ptr);
char *espeak_strdup(const char *s);

/* Virtual Flash XIP filesystem for espeak-ng-data */
FILE *espeak_fopen(const char *path, const char *mode);
int   espeak_fclose(FILE *fp);
size_t espeak_fread(void *ptr, size_t size, size_t nmemb, FILE *fp);
int   espeak_fseek(FILE *fp, long offset, int whence);
long  espeak_ftell(FILE *fp);
int   espeak_feof(FILE *fp);
int   espeak_ferror(FILE *fp);
int   espeak_fgetc(FILE *fp);
char *espeak_fgets(char *s, int size, FILE *fp);
int   espeak_ungetc(int c, FILE *fp);
int   espeak_stat(const char *path, struct stat *st);

DIR           *espeak_opendir(const char *name);
struct dirent *espeak_readdir(DIR *dirp);
int            espeak_closedir(DIR *dirp);

#ifndef ESPEAK_PORT_IMPL
#define malloc   espeak_malloc
#define calloc   espeak_calloc
#define realloc  espeak_realloc
#define free     espeak_free
#define strdup   espeak_strdup

#define fopen    espeak_fopen
#define fclose   espeak_fclose
#define fread    espeak_fread
#define fseek    espeak_fseek
#define ftell    espeak_ftell
#define feof     espeak_feof
#define ferror   espeak_ferror
#define fgetc    espeak_fgetc
#define getc     espeak_fgetc
#define fgets    espeak_fgets
#define ungetc   espeak_ungetc
#define stat(p, s) espeak_stat((p), (s))

#define opendir  espeak_opendir
#define readdir  espeak_readdir
#define closedir espeak_closedir
#define time(x)  ((time_t)12345)
#endif

#ifdef __cplusplus
}
#endif

#endif /* ESPEAK_PORT_H */
