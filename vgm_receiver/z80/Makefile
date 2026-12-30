SDASZ80 ?= sdasz80
SDLDZ80 ?= sdldz80
MAKEBIN ?= makebin
BUILD_DIR ?= build

all: $(BUILD_DIR)/vgmauto1.rom

$(BUILD_DIR)/psg_batch.rel: psg_batch.s
	mkdir -p $(BUILD_DIR)
	$(SDASZ80) -o $@ $<

$(BUILD_DIR)/psg_batch.ihx: $(BUILD_DIR)/psg_batch.rel
	$(SDLDZ80) -i -o $@ $<

$(BUILD_DIR)/vgmauto1.rom: $(BUILD_DIR)/psg_batch.ihx
	$(MAKEBIN) -s 32768 $< $(BUILD_DIR)/psg_batch.bin
	dd if=$(BUILD_DIR)/psg_batch.bin of=$@ bs=16384 skip=1 count=1 status=none

.PHONY: all
