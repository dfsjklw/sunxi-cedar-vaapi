# libcedarc-vaapi — Single-.so in-process VA-API 1.22 driver
# SPDX-License-Identifier: LGPL-2.1-or-later

CC        ?= gcc
CEDAR_INC ?= /usr/include
PS_DIR    ?= ../shim
COMMON_DIR?= ../common

all: cedar_inproc_drv_video.so

cedar_inproc_drv_video.so: libcedarc_vaapi.c $(PS_DIR)/cedar_hevc_ps.c $(COMMON_DIR)/cedar_util.h $(COMMON_DIR)/vpu_lock.h
	$(CC) -O2 -Wall -Wextra -Wno-deprecated-declarations -Wno-unused-function -fPIC -shared \
		-DTINA_LINUX_SUPPORT=1 \
		-I$(CEDAR_INC) -I$(PS_DIR) -I$(COMMON_DIR) \
		-o $@ libcedarc_vaapi.c $(PS_DIR)/cedar_hevc_ps.c -lva -lpthread -ldl

clean:
	rm -f cedar_inproc_drv_video.so
