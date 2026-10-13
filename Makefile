PYTHON ?= python3
QRS := PYTHONPATH=src $(PYTHON) -m qrs_patrol
WORKSPACE_TMP ?= $(abspath ../../tmp)
LEGACY_ENV := TORCH_EXTENSIONS_DIR=$(WORKSPACE_TMP)/cache/torch_extensions MPLCONFIGDIR=$(WORKSPACE_TMP)/cache/matplotlib PYTHONPYCACHEPREFIX=$(WORKSPACE_TMP)/pycache

.PHONY: smoke preflight train scale baseline ablation viewer metrics eval eval-suite ablation-report e06-train-batch e06-eval-batch e06-audit system fault report test

smoke:
	$(QRS) smoke
preflight:
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@test -n "$(ISAAC_GYM_ROOT)" || (echo "ISAAC_GYM_ROOT is required" >&2; exit 2)
	@test -n "$(LEGGED_GYM_ROOT)" || (echo "LEGGED_GYM_ROOT is required" >&2; exit 2)
	@test -n "$(RSL_RL_ROOT)" || (echo "RSL_RL_ROOT is required" >&2; exit 2)
	$(QRS) preflight --output "$(OUTPUT)" --isaac-gym-root "$(ISAAC_GYM_ROOT)" --legged-gym-root "$(LEGGED_GYM_ROOT)" --rsl-rl-root "$(RSL_RL_ROOT)" $(if $(RECOVERY_ROOT),--recovery-root "$(RECOVERY_ROOT)",)
train:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.legacy train --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs 64 --seed "$(or $(SEED),0)" --max_iterations 5 --run_name "$(or $(RUN_NAME),e02_s$(or $(SEED),0))" --headless
scale:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(NUM_ENVS)" in 512|1024|2048) ;; *) echo "NUM_ENVS must be 512, 1024, or 2048" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.legacy train --scale-stage --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs "$(NUM_ENVS)" --seed "$(or $(SEED),0)" --max_iterations 5 --run_name "$(or $(RUN_NAME),e03_n$(NUM_ENVS)_s$(or $(SEED),0))" --headless
baseline:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(SEED)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.legacy train --baseline-stage --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs 2048 --seed "$(SEED)" --max_iterations 300 --run_name "$(or $(RUN_NAME),e04_s$(SEED))" --headless
ablation:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(SEED)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@case "$(VARIANT)" in orientation_x2|tracking_lin_vel_x2|action_rate_x2) ;; *) echo "invalid VARIANT" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.legacy train --ablation-stage --ablation "$(VARIANT)" --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs 2048 --seed "$(SEED)" --max_iterations 300 --run_name "$(or $(RUN_NAME),e06_$(VARIANT)_s$(SEED))" --headless
viewer:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.legacy viewer --log-root "$(LOG_ROOT)" --viewer-steps "$(or $(STEPS),600)" --task anymal_c_flat --num_envs 1 $(if $(LOAD_RUN),--load_run "$(LOAD_RUN)",) $(if $(CHECKPOINT),--checkpoint "$(CHECKPOINT)",)
metrics:
	@test -n "$(LOG)" || (echo "LOG is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training_metrics --log "$(LOG)" --output "$(OUTPUT)"
eval:
	@test -n "$(TRAINING_ROOT)" || (echo "TRAINING_ROOT is required" >&2; exit 2)
	@test -n "$(LOAD_RUN)" || (echo "LOAD_RUN is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@case "$(SCENARIO)" in flat_tracking|slope|stairs|random_terrain|push|low_friction) ;; *) echo "invalid SCENARIO" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.legacy_eval --training-log-root "$(TRAINING_ROOT)" --output "$(OUTPUT)" --scenario "$(SCENARIO)" --episodes 20 --task anymal_c_flat --num_envs 20 --seed 42 --load_run "$(LOAD_RUN)" --checkpoint 300 --headless
eval-suite:
	@test -n "$(TRAINING_ROOT)" || (echo "TRAINING_ROOT is required" >&2; exit 2)
	@test -n "$(LOAD_RUN)" || (echo "LOAD_RUN is required" >&2; exit 2)
	@test -n "$(OUTPUT_ROOT)" || (echo "OUTPUT_ROOT is required" >&2; exit 2)
	@for scenario in flat_tracking slope stairs random_terrain push low_friction; do \
		$(MAKE) eval PYTHON="$(PYTHON)" TRAINING_ROOT="$(TRAINING_ROOT)" LOAD_RUN="$(LOAD_RUN)" OUTPUT="$(OUTPUT_ROOT)/$$scenario" SCENARIO="$$scenario" || exit $$?; \
	done
ablation-report:
	@test -n "$(RUNS_ROOT)" || (echo "RUNS_ROOT is required" >&2; exit 2)
	@test -n "$(BASELINE)" || (echo "BASELINE is required" >&2; exit 2)
	@test -n "$(OUTPUT_JSON)" || (echo "OUTPUT_JSON is required" >&2; exit 2)
	@test -n "$(OUTPUT_MD)" || (echo "OUTPUT_MD is required" >&2; exit 2)
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.ablation_report --runs-root "$(RUNS_ROOT)" --baseline "$(BASELINE)" --config configs/e06_ablations.json --output-json "$(OUTPUT_JSON)" --output-md "$(OUTPUT_MD)" $(if $(BATCH_ID),--batch-id "$(BATCH_ID)",)
e06-train-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/p01_e06_train_reward_ablations.sh
e06-eval-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/p01_e06_evaluate_reward_ablations.sh
e06-audit:
	$(PYTHON) scripts/experiments/p01_e06_audit_reward_ablations.py $(if $(BATCH_ID),--batch-id "$(BATCH_ID)",) $(if $(REPORT),--report "$(REPORT)",)
system:
	$(QRS) system
fault:
	$(QRS) fault
report:
	$(QRS) report
test:
	PYTHONPATH=src $(PYTHON) -m unittest discover -s tests -v
