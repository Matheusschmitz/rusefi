# The drag sequencer stages on the launch control activation input, so it shares EFI_LAUNCH_CONTROL.
MODULES_INC += $(PROJECT_DIR)/controllers/modules/drag_sequencer
MODULES_CPPSRC += $(PROJECT_DIR)/controllers/modules/drag_sequencer/drag_sequencer.cpp
MODULES_INCLUDE += \#include "drag_sequencer.h"\n
