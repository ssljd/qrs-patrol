PYTHON ?= python3
QRS := PYTHONPATH=src $(PYTHON) -m qrs_patrol

.PHONY: smoke preflight train eval system fault report test

smoke:
	$(QRS) smoke
preflight:
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@test -n "$(ISAAC_GYM_ROOT)" || (echo "ISAAC_GYM_ROOT is required" >&2; exit 2)
	@test -n "$(LEGGED_GYM_ROOT)" || (echo "LEGGED_GYM_ROOT is required" >&2; exit 2)
	@test -n "$(RSL_RL_ROOT)" || (echo "RSL_RL_ROOT is required" >&2; exit 2)
	$(QRS) preflight --output "$(OUTPUT)" --isaac-gym-root "$(ISAAC_GYM_ROOT)" --legged-gym-root "$(LEGGED_GYM_ROOT)" --rsl-rl-root "$(RSL_RL_ROOT)" $(if $(RECOVERY_ROOT),--recovery-root "$(RECOVERY_ROOT)",)
train:
	$(QRS) train
eval:
	$(QRS) eval
system:
	$(QRS) system
fault:
	$(QRS) fault
report:
	$(QRS) report
test:
	PYTHONPATH=src $(PYTHON) -m unittest discover -s tests -v
