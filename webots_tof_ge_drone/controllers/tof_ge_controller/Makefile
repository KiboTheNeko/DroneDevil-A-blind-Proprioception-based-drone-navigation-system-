CXX_SOURCES = tof_ge_controller.cpp
CFLAGS = -std=c++20 -O2 -Wall -Wextra -I../../../aeroprop_fc_v1/firmware/include

null :=
space := $(null) $(null)
WEBOTS_HOME_PATH ?= $(subst $(space),\ ,$(strip $(subst \,/,$(WEBOTS_HOME))))
include $(WEBOTS_HOME_PATH)/resources/Makefile.include
