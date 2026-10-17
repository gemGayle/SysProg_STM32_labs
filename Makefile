IMAGE ?= stm32-build

CURRENT_DIR := $(CURDIR)

.PHONY: build clean test

build:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace $(IMAGE) make -C firmware all

clean:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace $(IMAGE) make -C firmware clean

test:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace gcc:13 make -C tests test