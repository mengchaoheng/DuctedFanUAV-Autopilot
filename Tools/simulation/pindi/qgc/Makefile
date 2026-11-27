PINDI_BUNDLE ?= $(CURDIR)/PINDI_SIH_复现
export PYTHONDONTWRITEBYTECODE := 1
PYTHON := $(shell if [ -x "$(PINDI_BUNDLE)/PX4-Autopilot/.venv/bin/python3" ]; then \
	printf '%s' "$(PINDI_BUNDLE)/PX4-Autopilot/.venv/bin/python3"; \
	elif [ -x "$(HOME)/pindi-sih/PX4-Autopilot/.venv/bin/python3" ]; then \
	printf '%s' "$(HOME)/pindi-sih/PX4-Autopilot/.venv/bin/python3"; \
	else command -v python3; fi)

.PHONY: px4_sitl_sih sihsim_ductedfan4 pindi_exp2

px4_sitl_sih:
	@"$(PYTHON)" pindi_qgc.py build "$(PINDI_BUNDLE)"

sihsim_ductedfan4: px4_sitl_sih
	@"$(PYTHON)" pindi_qgc.py start "$(PINDI_BUNDLE)"

pindi_exp2: px4_sitl_sih
	@"$(PYTHON)" pindi_qgc.py batch-exp2 "$(PINDI_BUNDLE)"
