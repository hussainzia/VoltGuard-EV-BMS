# VoltGuard: build and verify everything.
#   make            firmware tests, STM32 build, RTL lint+sim, Python tests
#   make evaluate   full Monte Carlo study (~3 min on 2 cores) + figures
#   make synth      Yosys synthesis (fetches the SKY130 cell library once)

.PHONY: all firmware stm32 rtl sim evaluate figures synth clean

all: firmware stm32 rtl sim

firmware:
	cmake -S firmware -B firmware/build -DCMAKE_BUILD_TYPE=Release
	cmake --build firmware/build -j
	cd firmware/build && ctest --output-on-failure

stm32:
	$(MAKE) -C firmware/port/stm32f446

rtl:
	$(MAKE) -C rtl lint sim

synth:
	$(MAKE) -C rtl synth

sim: firmware
	cd sim && python3 -m pytest -q

evaluate: firmware
	python3 sim/scenarios/evaluate.py

figures: evaluate
	python3 sim/scenarios/make_figures.py

clean:
	rm -rf firmware/build firmware/build-san
	$(MAKE) -C firmware/port/stm32f446 clean
	$(MAKE) -C rtl clean
