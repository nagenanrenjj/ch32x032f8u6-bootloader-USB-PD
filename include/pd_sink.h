#ifndef PD_SINK_H
#define PD_SINK_H

#include <stdint.h>

void pd_sink_init(void);
void pd_sink_deinit(void);
void pd_sink_task(void);
void pd_sink_cmd(char *line);
uint32_t pd_sink_millis(void);
uint8_t pd_sink_output_above_5v(void);

#endif
