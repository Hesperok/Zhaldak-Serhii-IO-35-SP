IMAGE ?= luxdose-arm:local
HOST_CC ?= cc

.PHONY: image build clean check-deps test coverage

image:
	docker build -t $(IMAGE) docker

build: image
	docker run --rm -v "$(CURDIR):/workspace" -w /workspace \
		--user "$(shell id -u):$(shell id -g)" $(IMAGE) \
		make -j4 -C firmware all

clean:
	$(MAKE) -C firmware clean
	rm -rf tests/build

check-deps:
	@echo "Checking layer dependency rules (sensors/ and app/ must not include HAL/CMSIS/board)..."
	@if grep -rnE '#include\s+[<"](stm32|main\.h|stand\.h|core_cm)' firmware/sensors firmware/app; then \
		echo "ERROR: Forbidden hardware include found in platform-independent layer!"; \
		exit 1; \
	fi
	@echo "Layer dependency check PASSED."

test: check-deps
	mkdir -p tests/build
	$(HOST_CC) -std=c11 -Wall -Wextra -Werror -O0 -g --coverage \
		-Ifirmware/sensors -Ifirmware/app \
		firmware/sensors/optics.c firmware/sensors/sd_spi.c \
		firmware/app/card_store.c firmware/app/luxdose.c \
		tests/test_luxdose.c -o tests/build/test_luxdose
	./tests/build/test_luxdose

coverage: test
	@if command -v llvm-cov >/dev/null 2>&1; then \
		llvm-cov gcov -b tests/build/*.gcno 2>/dev/null | grep -E 'File|Lines executed|Branches executed'; \
	else \
		gcov -b tests/build/*.gcno | grep -E 'File|Lines executed|Branches executed'; \
	fi
	rm -f *.gcov
