/* Symbols expected by the RV1103 uClibc runtime when loaded on musl. */
#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <sys/syscall.h>
#include <sys/sysmacros.h>
#include <unistd.h>

extern const unsigned short **__ctype_b_loc(void);
extern const int **__ctype_tolower_loc(void);
const unsigned short *__ctype_b;
const int *__ctype_tolower;

__attribute__((constructor))
static void export_ctype(void)
{
    __ctype_b = *__ctype_b_loc();
    __ctype_tolower = *__ctype_tolower_loc();
}

int __isinf(double value) { return isinf(value); }
int __isnan(double value) { return isnan(value); }
unsigned int gnu_dev_major(unsigned long long device) { return major(device); }
unsigned int gnu_dev_minor(unsigned long long device) { return minor(device); }
unsigned long long gnu_dev_makedev(unsigned int major_id, unsigned int minor_id)
{
    return makedev(major_id, minor_id);
}

/* The vendor library passes a 32-bit off_t to mmap on ARM. Musl expects 64 bits. */
void *uclibc_mmap(void *address, size_t length, int protection, int flags, int fd,
                  int32_t offset) __asm__("mmap");
void *uclibc_mmap(void *address, size_t length, int protection, int flags, int fd,
                  int32_t offset)
{
    if (offset < 0 || (offset & 4095)) {
        errno = EINVAL;
        return (void *)-1;
    }
    return (void *)syscall(SYS_mmap2, address, length, protection, flags, fd,
                           (unsigned long)offset >> 12);
}
