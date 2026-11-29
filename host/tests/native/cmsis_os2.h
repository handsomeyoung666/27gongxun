#ifndef TEST_CMSIS_OS2_H
#define TEST_CMSIS_OS2_H
#include <stdint.h>
typedef void *osMutexId_t;
typedef struct {const char *name;uint32_t attr_bits;void *cb_mem;uint32_t cb_size;} osMutexAttr_t;
enum { osOK=0, osError=-1, osMutexPrioInherit=2 };
#define osWaitForever 0xffffffffU
osMutexId_t osMutexNew(const osMutexAttr_t *attr);
int osMutexAcquire(osMutexId_t id,uint32_t ticks);
int osMutexRelease(osMutexId_t id);
uint32_t osKernelGetTickFreq(void);
void osDelay(uint32_t ticks);
#endif
