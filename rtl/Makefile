# VoltGuard hardware safety monitor: lint, simulate, synthesise.
SRC := src/vg_pec15.v src/vg_afe_rx.v src/vg_window_cmp.v src/vg_oc_monitor.v \
       src/vg_dev_cusum.v src/vg_watchdog.v src/vg_safety_monitor.v
VECTORS := protection isc_hard_short healthy_rest
BUILD := build

.PHONY: all lint vectors sim synth clean
all: lint sim synth

lint:
	verilator --lint-only -Wall -Wno-DECLFILENAME $(SRC) --top-module vg_safety_monitor
	@echo "verilator lint: clean"

vectors:
	python3 model/golden.py

$(BUILD)/tb.vvp: $(SRC) tb/tb_safety_monitor.v
	@mkdir -p $(BUILD)
	iverilog -g2005 -Wall -Wno-timescale -o $@ tb/tb_safety_monitor.v $(SRC)

sim: vectors $(BUILD)/tb.vvp
	@fail=0; for v in $(VECTORS); do \
	  out=$$(vvp -n $(BUILD)/tb.vvp +VEC=tb/vectors/$$v.memh | grep -E "^(PASS|FAIL)"); echo "$$v: $$out"; \
	  echo "$$out" | grep -q '^PASS' || fail=1; done; exit $$fail

synth:
	./synth/run_synth.sh

clean:
	rm -rf $(BUILD) tb/vectors synth/reports
