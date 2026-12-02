#ifndef BSP_TJC_H
#define BSP_TJC_H

#include "platform_error.h"

/* Send a text assignment to an object on the active page, in task context. */
platform_err_t bsp_tjc_set_text(const char *object, const char *text);

#endif
