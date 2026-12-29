# sunxi-cedar-vaapi — Build & Install
# SPDX-License-Identifier: LGPL-2.1-or-later

CC       ?= gcc
PREFIX   ?= /usr/local
DRI_DIR  ?= /usr/lib/aarch64-linux-gnu/dri
UDEV_DIR ?= /etc/udev/rules.d
SYS_DIR  ?= /etc/systemd/system
CHR_DIR  ?= /etc/chromium.d

BUILD_DIR := build
DAEMON    := $(BUILD_DIR)/cedar-vad
DRIVER    := $(BUILD_DIR)/cedar_drv_video.so

CEDAR_INC ?= /usr/include

.PHONY: all install install-chromium test clean

all: $(DAEMON) $(DRIVER)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(DAEMON): daemon/cedar_vad_v2.c common/cedar_ipc.h common/cedar_util.h common/vpu_lock.h | $(BUILD_DIR)
	$(CC) -O2 -Wall -Wextra -DTINA_LINUX_SUPPORT=1 \
		-I$(CEDAR_INC) -Icommon \
		-o $@ daemon/cedar_vad_v2.c -ldl -lpthread

$(DRIVER): shim/cedar_drv_video.c shim/cedar_encoder.c shim/cedar_h264_ps.h shim/cedar_hevc_ps.h shim/cedar_hevc_ps.c common/cedar_ipc.h common/cedar_util.h | $(BUILD_DIR)
	$(CC) -O2 -fPIC -shared -Wno-deprecated-declarations \
		-I$(CEDAR_INC) -Ishim -Icommon \
		-o $@ shim/cedar_drv_video.c -lva -lpthread -ldl

install: all
	install -m755 -D $(DAEMON) $(DESTDIR)$(PREFIX)/bin/cedar-vad
	install -m755 -D $(DRIVER) $(DESTDIR)$(DRI_DIR)/cedar_drv_video.so
	ln -sf cedar_drv_video.so $(DESTDIR)$(DRI_DIR)/panfrost_drv_video.so
	install -m644 -D systemd/cedar-vad.service $(DESTDIR)$(SYS_DIR)/cedar-vad.service
	sed -i 's|^ExecStart=.*|ExecStart=$(PREFIX)/bin/cedar-vad /run/cedar-vad/control.sock|' $(DESTDIR)$(SYS_DIR)/cedar-vad.service
	install -m644 -D systemd/10-reset-on-teardown.conf $(DESTDIR)$(SYS_DIR)/cedar-vad.service.d/10-reset-on-teardown.conf
	install -m644 -D udev/60-cedar.rules $(DESTDIR)$(UDEV_DIR)/60-cedar.rules
	install -m644 -D udev/61-dmaheap.rules $(DESTDIR)$(UDEV_DIR)/61-dmaheap.rules
	@if [ -z "$(DESTDIR)" ] && command -v udevadm >/dev/null 2>&1; then \
		udevadm control --reload-rules && udevadm trigger --action=change --subsystem-match=dma_heap || true; \
	fi
	@if [ -z "$(DESTDIR)" ] && command -v systemctl >/dev/null 2>&1; then \
		systemctl daemon-reload && systemctl enable cedar-vad || true; \
	fi

install-chromium:
	install -m644 -D chromium/sunxi-cedar-vaapi $(DESTDIR)$(CHR_DIR)/sunxi-cedar-vaapi

test: tests/test_ps.c shim/cedar_h264_ps.h shim/cedar_hevc_ps.h shim/cedar_hevc_ps.c | $(BUILD_DIR)
	$(CC) -O2 -Wall -Wextra -Ishim -o $(BUILD_DIR)/test_ps tests/test_ps.c
	./$(BUILD_DIR)/test_ps

clean:
	rm -rf $(BUILD_DIR)
