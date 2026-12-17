# Active traction control shares EFI_LAUNCH_CONTROL with the torque reduction arbiter.
MODULES_INC += $(PROJECT_DIR)/controllers/modules/active_tc
MODULES_CPPSRC += $(PROJECT_DIR)/controllers/modules/active_tc/active_tc.cpp
MODULES_INCLUDE += \#include "active_tc.h"\n
