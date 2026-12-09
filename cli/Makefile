###########################################
# Cross-Platform Makefile for TKG-FLASH
#
# TheKikGen Labs
###########################################

CC ?= gcc
CFLAGS = -c -Wall
LDFLAGS =
INCLUDE_DIRS = -I. -I./hidapi/hidapi

ifeq ($(OS),Windows_NT)
    SOURCES = tkg-flash.c hidapi/windows/hid.c
    LIBS = -lsetupapi -lhid
    EXECUTABLE = binaries_dist/tkg-flash.exe
else
    UNAME_S := $(shell uname -s)
    ifeq ($(UNAME_S),Darwin)
        SOURCES = tkg-flash.c hidapi/mac/hid.c
        LIBS = -framework IOKit -framework CoreFoundation
        EXECUTABLE = binaries_dist/tkg-flash
    else
        HAS_LIBUSB := $(shell pkg-config --exists libusb-1.0 && echo 1 || echo 0)
        ifeq ($(HAS_LIBUSB),1)
            SOURCES = tkg-flash.c hidapi/libusb/hid.c
            LIBS = `pkg-config libusb-1.0 --libs` -lrt -lpthread
            INCLUDE_DIRS += `pkg-config libusb-1.0 --cflags`
        else
            SOURCES = tkg-flash.c hidapi/linux/hid.c
            LIBS = `pkg-config libudev --libs` -lrt -lpthread
        endif
        CFLAGS += -std=gnu99
        LDFLAGS += -no-pie
        EXECUTABLE = binaries_dist/tkg-flash
    endif
endif

OBJECTS = $(SOURCES:.c=.o)

all: $(EXECUTABLE)

$(EXECUTABLE): $(OBJECTS)
	@mkdir -p binaries_dist
	$(CC) $(LDFLAGS) $(OBJECTS) $(LIBS) -o $@

.c.o:
	$(CC) $(CFLAGS) $(INCLUDE_DIRS) $< -o $@

clean:
	rm -f $(OBJECTS) binaries_dist/tkg-flash binaries_dist/tkg-flash.exe
