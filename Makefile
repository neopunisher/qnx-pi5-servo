# Build with the QNX SDP 8.0 toolchain:  source ~/qnx800/qnxsdp-env.sh && make
#   make                 aarch64le (Raspberry Pi 5) + x86_64 (QEMU, sim backend)
#   make ARCHES=aarch64le
# Output: build/<arch>/{pwm-rp1d,servoctl,servo-dance,cpuhog}
ARCHES ?= aarch64le x86_64
CC      = qcc
CFLAGS  = -O2 -g -Wall -Wextra -Wno-unused-parameter -std=gnu11 -Iinclude -Isrc/pwm-rp1d
LDLIBS  = -lm

D_SRC = src/pwm-rp1d/main.c src/pwm-rp1d/control.c src/pwm-rp1d/rp1.c \
        src/pwm-rp1d/rpigpio.c src/pwm-rp1d/sim.c
HDRS  = include/servo_devctl.h $(wildcard src/pwm-rp1d/*.h)

vgcc_aarch64le = -Vgcc_ntoaarch64le
vgcc_x86_64    = -Vgcc_ntox86_64

BINS = pwm-rp1d servoctl servo-dance cpuhog
all: $(foreach a,$(ARCHES),$(addprefix build/$(a)/,$(BINS)))

define arch_rules
build/$(1)/pwm-rp1d: $(D_SRC) $(HDRS) | build/$(1)
	$(CC) $(vgcc_$(1)) $(CFLAGS) -o $$@ $(D_SRC) $(LDLIBS)
build/$(1)/servoctl: src/servoctl/servoctl.c include/servo_devctl.h | build/$(1)
	$(CC) $(vgcc_$(1)) $(CFLAGS) -o $$@ $$< $(LDLIBS)
build/$(1)/servo-dance: src/servo-dance/servo-dance.c include/servo_devctl.h | build/$(1)
	$(CC) $(vgcc_$(1)) $(CFLAGS) -o $$@ $$< $(LDLIBS)
build/$(1)/cpuhog: src/cpuhog/cpuhog.c | build/$(1)
	$(CC) $(vgcc_$(1)) $(CFLAGS) -o $$@ $$< $(LDLIBS)
build/$(1):
	mkdir -p $$@
endef
$(foreach a,$(ARCHES),$(eval $(call arch_rules,$(a))))

clean:
	rm -rf build
.PHONY: all clean
