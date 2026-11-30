#ifndef BNO085_PORT_H
#define BNO085_PORT_H

#include "sh2_hal.h"

/* Implement these two functions for each target board. */
sh2_Hal_t *bno085_port_hal(void);
/* Sticky receive/open error. CEVA's sh2_service() returns void. */
int bno085_port_error(void);

#endif
