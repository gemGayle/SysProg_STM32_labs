IMAGE ?= stm32-build

CURRENT_DIR := $(shell cd)

build:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace $(IMAGE) make -C firmware all

clean:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace $(IMAGE) make -C firmware clean