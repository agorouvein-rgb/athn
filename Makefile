# athn - out-of-tree build for OpenIndiana (amd64 kernel module)
# Build with: gmake   (or: make)

CC = gcc
LD = /usr/bin/ld

# Kernel code generation, shared by both objects
KFLAGS = -m64 -O2 \
	-ffreestanding -fno-builtin \
	-mcmodel=kernel -mno-red-zone -mgeneral-regs-only \
	-fno-pic -fno-pie -fno-stack-protector \
	-fno-asynchronous-unwind-tables -fno-strict-aliasing \
	-fno-omit-frame-pointer

# inc/ holds illumos kernel headers OpenIndiana doesn't install
# (net80211, MAC provider), from the same illumos commit as the system.
CFLAGS = $(KFLAGS) -D_KERNEL -Wall -Wextra -Wno-unused-parameter -Iinc

# athn_ath9k.c is Linux ath9k code (generated, see gen/README); it sees
# only its own compat headers, never the illumos ones.
ATH9K_CFLAGS = $(KFLAGS) -nostdinc -Icompat -I. \
	-Wall -Wno-unused-function -Wno-unused-variable \
	-Wno-unused-but-set-variable

ATH9K_HDRS = athn_ath9k.h athn_ath9k_compat.h reg.h ath9k/*.h \
	compat/linux/types.h compat/net/cfg80211.h

# The module needs the MAC (GLDv3) and net80211 kernel modules loaded first
LDFLAGS = -r -dy -Nmisc/mac -Nmisc/net80211

athn: athn.o athn_ath9k.o
	$(LD) $(LDFLAGS) -o athn athn.o athn_ath9k.o

athn.o: athn.c athn_eep_tmpl.h athn_ini.h athn_reg.h athn_ath9k.h
	$(CC) $(CFLAGS) -c athn.c -o athn.o

athn_ath9k.o: athn_ath9k.c $(ATH9K_HDRS)
	$(CC) $(ATH9K_CFLAGS) -c athn_ath9k.c -o athn_ath9k.o

clean:
	rm -f athn athn.o athn_ath9k.o
