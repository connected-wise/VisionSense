# SPDX-License-Identifier: Apache-2.0
# Boot loader of RK-NAV, linked for the start of the flash. Called by ../Makefile.
#   PUBKEY   public key as 64 hex digits, from ../tools/sign_image.py --new-key or --public
#   RELEASE  1 for boards that leave the desk. Then the development key is refused
NAME    := rk-nav-boot
BOARD   := nav
VERSION ?= 0.1.0
APP_OFFSET := 0
BUILD   ?= ../build
INC     := -I. -I../src
APP_SRCS := main.c boot_flash.c boot.c ed25519.c ../src/bootlog.c ../src/update.c ../src/sha256.c
DEVELOPMENT_KEY := 19cb66accad078fdd3acb94ad493e7e665f07035bd328049e74d9af4974eba85
PUBKEY  ?= $(DEVELOPMENT_KEY)
override PUBKEY := $(shell echo '$(PUBKEY)' | tr A-F a-f)
RELEASE ?= 0
ifeq ($(RELEASE),1)
ifeq ($(PUBKEY),$(DEVELOPMENT_KEY))
$(error RELEASE=1 needs a PUBKEY of your own, everybody knows the development key)
endif
endif
include ../../common/rk.mk
CFLAGS += -DBOOT_KEY='$(shell echo $(PUBKEY) | sed 's/../0x&,/g')'

all: size
.PHONY: size
size: $(OUT).bin
	@test $$(stat -c %s $<) -le 32768 || { echo "the boot loader is larger than 32 KB"; rm -f $<; exit 1; }
