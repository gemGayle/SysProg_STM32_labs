IMAGE ?= stm32-build

CURRENT_DIR := $(CURDIR)

.PHONY: build clean test coverage arch-check

build:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace $(IMAGE) make -C firmware all

clean:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace $(IMAGE) make -C firmware clean

test:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace gcc:13 make -C tests test

coverage:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace gcc:13 make -C tests coverage

arch-check:
	docker run --rm -v "$(CURRENT_DIR):/workspace" -w /workspace gcc:13 sh scripts/check_architecture.sh