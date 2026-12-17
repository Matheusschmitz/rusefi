# Engine acceleration traction control shares EFI_LAUNCH_CONTROL with the torque reduction arbiter.
MODULES_INC += $(PROJECT_DIR)/controllers/modules/engine_accel_tc
MODULES_CPPSRC += $(PROJECT_DIR)/controllers/modules/engine_accel_tc/engine_accel_tc.cpp
MODULES_INCLUDE += \#include "engine_accel_tc.h"\n
