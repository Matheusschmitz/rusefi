# Passive traction control shares EFI_LAUNCH_CONTROL with the torque reduction arbiter.
MODULES_INC += $(PROJECT_DIR)/controllers/modules/passive_tc
MODULES_CPPSRC += $(PROJECT_DIR)/controllers/modules/passive_tc/passive_tc.cpp
MODULES_INCLUDE += \#include "passive_tc.h"\n
