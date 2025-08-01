#ifndef QUIET_RUN_H
#define QUIET_RUN_H

typedef enum
{
  QUIET_INIT,
  QUIET_IDLE,
  QUIET_ACTIVE
} QuietMode;

extern QuietMode QuietState;
extern void QuietModeRun(void);

#endif


