# Burnout shares EFI_LAUNCH_CONTROL with the spark limiter it uses.
MODULES_INC += $(PROJECT_DIR)/controllers/modules/burnout
MODULES_CPPSRC += $(PROJECT_DIR)/controllers/modules/burnout/burnout.cpp
MODULES_INCLUDE += \#include "burnout.h"\n
