/* Minimal newlib support for the bare-metal CMake build. UART _write is in
 * SYSTEM/usart/usart.c; no semihosting or debugger is required. */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <reent.h>
#include <sys/stat.h>
#include <sys/types.h>
#include "FreeRTOS.h"
#include "task.h"

extern char _end;
extern char _heap_end;
static char *heap_break = &_end;

void *_sbrk(ptrdiff_t increment)
{
    char *previous = heap_break;
    if (increment < 0 || (uintptr_t)increment >
        (uintptr_t)&_heap_end - (uintptr_t)heap_break)
    {
        errno = ENOMEM;
        return (void *)-1;
    }
    heap_break += increment;
    return previous;
}

void __malloc_lock(struct _reent *reent)
{
    (void)reent;
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        vTaskSuspendAll();
}

void __malloc_unlock(struct _reent *reent)
{
    (void)reent;
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        (void)xTaskResumeAll();
}

int _close(int fd) { (void)fd; errno = EBADF; return -1; }
int _fstat(int fd, struct stat *status)
{
    (void)fd;
    status->st_mode = S_IFCHR;
    return 0;
}
int _isatty(int fd) { (void)fd; return 1; }
off_t _lseek(int fd, off_t offset, int whence)
{
    (void)fd; (void)offset; (void)whence;
    return 0;
}
int _read(int fd, char *buffer, int length)
{
    (void)fd; (void)buffer; (void)length;
    return 0;
}
int _getpid(void) { return 1; }
int _kill(int pid, int signal)
{
    (void)pid; (void)signal;
    errno = EINVAL;
    return -1;
}
void _exit(int status)
{
    (void)status;
    configASSERT(0);
    for (;;) { }
}
