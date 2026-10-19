PYTHON ?= python3
RL_PYTHON ?= /home/sljd/anaconda3/envs/robotics_rl/bin/python
PYTHON_BIN_DIR := $(patsubst %/,%,$(dir $(PYTHON)))
RL_PYTHON_BIN_DIR := $(patsubst %/,%,$(dir $(RL_PYTHON)))
QRS := PYTHONPATH=src $(PYTHON) -m qrs_patrol
WORKSPACE_TMP ?= $(abspath ../../tmp)
export PYTHONPYCACHEPREFIX := $(WORKSPACE_TMP)/pycache
LEGACY_ENV := PATH=$(PYTHON_BIN_DIR):$(PATH) TORCH_EXTENSIONS_DIR=$(WORKSPACE_TMP)/cache/torch_extensions MPLCONFIGDIR=$(WORKSPACE_TMP)/cache/matplotlib PYTHONPYCACHEPREFIX=$(WORKSPACE_TMP)/pycache
RL_VIEW_ENV := PATH=$(RL_PYTHON_BIN_DIR):$(PATH) TORCH_EXTENSIONS_DIR=$(WORKSPACE_TMP)/cache/torch_extensions MPLCONFIGDIR=$(WORKSPACE_TMP)/cache/matplotlib PYTHONPYCACHEPREFIX=$(WORKSPACE_TMP)/pycache

.PHONY: smoke ros-build preflight train scale baseline ablation robust-debug robust-scale robust robustness-report export-policy verify-policy viewer rl-algorithms rl-train rl-validate-dry-run rl-validate rl-visualize-list rl-visualize-dry-run rl-visualize metrics eval eval-suite ablation-report ablation-train-batch ablation-eval-batch ablation-audit robustness-train-batch robustness-eval-batch policy-export-batch gazebo-validate sensors-validate navigation-validate mission-validate obstacle-validate anomaly-validate policy-select locomotion-validate terrain-validate integrated-patrol-validate safety-validate benchmark-plan benchmark-audit benchmark-validate visualize-list visualize-dry-run visualize system-dry-run system fault report test

smoke:
	$(QRS) smoke
ros-build:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" scripts/build_ros.sh
preflight:
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@test -n "$(ISAAC_GYM_ROOT)" || (echo "ISAAC_GYM_ROOT is required" >&2; exit 2)
	@test -n "$(LEGGED_GYM_ROOT)" || (echo "LEGGED_GYM_ROOT is required" >&2; exit 2)
	@test -n "$(RSL_RL_ROOT)" || (echo "RSL_RL_ROOT is required" >&2; exit 2)
	$(QRS) preflight --output "$(OUTPUT)" --isaac-gym-root "$(ISAAC_GYM_ROOT)" --legged-gym-root "$(LEGGED_GYM_ROOT)" --rsl-rl-root "$(RSL_RL_ROOT)" $(if $(RECOVERY_ROOT),--recovery-root "$(RECOVERY_ROOT)",)
train:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs 64 --seed "$(or $(SEED),0)" --max_iterations 5 --run_name "$(or $(RUN_NAME),smoke_s$(or $(SEED),0))" --headless
scale:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(NUM_ENVS)" in 512|1024|2048) ;; *) echo "NUM_ENVS must be 512, 1024, or 2048" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --scale-stage --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs "$(NUM_ENVS)" --seed "$(or $(SEED),0)" --max_iterations 5 --run_name "$(or $(RUN_NAME),capacity_n$(NUM_ENVS)_s$(or $(SEED),0))" --headless
baseline:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(SEED)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --baseline-stage --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs 2048 --seed "$(SEED)" --max_iterations 300 --run_name "$(or $(RUN_NAME),baseline_s$(SEED))" --headless
ablation:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(SEED)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@case "$(VARIANT)" in orientation_x2|tracking_lin_vel_x2|action_rate_x2) ;; *) echo "invalid VARIANT" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --ablation-stage --ablation "$(VARIANT)" --log-root "$(LOG_ROOT)" --task anymal_c_flat --num_envs 2048 --seed "$(SEED)" --max_iterations 300 --run_name "$(or $(RUN_NAME),ablation_$(VARIANT)_s$(SEED))" --headless
robust-debug:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(PHASE)" in dr0|dr1|dr2|dr3) ;; *) echo "PHASE must be dr0, dr1, dr2, or dr3" >&2; exit 2;; esac
	@case "$(or $(SEED),0)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --robust-stage "$(PHASE)" --robust-debug --log-root "$(LOG_ROOT)" --task qrs_anymal_c_robust --num_envs 64 --seed "$(or $(SEED),0)" --max_iterations 5 --run_name "$(or $(RUN_NAME),robust_debug_$(PHASE)_s$(or $(SEED),0))" --headless
robust-scale:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(PHASE)" in dr0|dr1|dr2|dr3) ;; *) echo "PHASE must be dr0, dr1, dr2, or dr3" >&2; exit 2;; esac
	@case "$(NUM_ENVS)" in 512|1024|2048) ;; *) echo "NUM_ENVS must be 512, 1024, or 2048" >&2; exit 2;; esac
	@case "$(or $(SEED),0)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --robust-stage "$(PHASE)" --robust-scale-stage --log-root "$(LOG_ROOT)" --task qrs_anymal_c_robust --num_envs "$(NUM_ENVS)" --seed "$(or $(SEED),0)" --max_iterations 5 --run_name "$(or $(RUN_NAME),robust_scale_$(PHASE)_n$(NUM_ENVS)_s$(or $(SEED),0))" --headless
robust:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(PHASE)" in dr0|dr1|dr2|dr3) ;; *) echo "PHASE must be dr0, dr1, dr2, or dr3" >&2; exit 2;; esac
	@case "$(SEED)" in 0|1|2) ;; *) echo "SEED must be 0, 1, or 2" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner train --robust-stage "$(PHASE)" --log-root "$(LOG_ROOT)" --task qrs_anymal_c_robust --num_envs 2048 --seed "$(SEED)" --max_iterations 300 --run_name "$(or $(RUN_NAME),robust_$(PHASE)_s$(SEED))" --headless
robustness-report:
	@test -n "$(RUNS_ROOT)" || (echo "RUNS_ROOT is required" >&2; exit 2)
	@test -n "$(BASELINE)" || (echo "BASELINE is required" >&2; exit 2)
	@test -n "$(BATCH_ID)" || (echo "BATCH_ID is required" >&2; exit 2)
	@test -n "$(OUTPUT_JSON)" || (echo "OUTPUT_JSON is required" >&2; exit 2)
	@test -n "$(OUTPUT_MD)" || (echo "OUTPUT_MD is required" >&2; exit 2)
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.reports.robustness --runs-root "$(RUNS_ROOT)" --baseline "$(BASELINE)" --config configs/experiments/robustness_stages.json --batch-id "$(BATCH_ID)" --output-json "$(OUTPUT_JSON)" --output-md "$(OUTPUT_MD)"
export-policy:
	@test -n "$(TRAINING_ROOT)" || (echo "TRAINING_ROOT is required" >&2; exit 2)
	@test -n "$(LOAD_RUN)" || (echo "LOAD_RUN is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@test -n "$(FIXED_SAMPLES)" || (echo "FIXED_SAMPLES is required" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.export --training-log-root "$(TRAINING_ROOT)" --output "$(OUTPUT)" --fixed-samples "$(FIXED_SAMPLES)" --source-phase dr2 --source-seed 2 --sample-count 64 --task anymal_c_flat --num_envs 4 --seed 42 --load_run "$(LOAD_RUN)" --checkpoint 300 --headless
verify-policy:
	@test -n "$(MODEL)" || (echo "MODEL is required" >&2; exit 2)
	@test -n "$(MANIFEST)" || (echo "MANIFEST is required" >&2; exit 2)
	@test -n "$(SAMPLES)" || (echo "SAMPLES is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/pycache"
	CUDA_VISIBLE_DEVICES= PYTHONPYCACHEPREFIX=$(WORKSPACE_TMP)/pycache PYTHONPATH=src $(PYTHON) -m qrs_patrol.locomotion.inference --model "$(MODEL)" --manifest "$(MANIFEST)" --samples "$(SAMPLES)" --output "$(OUTPUT)" --warmup 1000 --iterations 10000 --threads 1
viewer:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.runner viewer --log-root "$(LOG_ROOT)" --viewer-steps "$(or $(STEPS),600)" --task anymal_c_flat --num_envs 1 $(if $(LOAD_RUN),--load_run "$(LOAD_RUN)",) $(if $(CHECKPOINT),--checkpoint "$(CHECKPOINT)",)
rl-algorithms:
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.visualize --list-algorithms
rl-train:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@test -x "$(RL_PYTHON)" || (echo "RL_PYTHON is not executable: $(RL_PYTHON)" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(RL_VIEW_ENV) PYTHONPATH=src $(RL_PYTHON) -m qrs_patrol.training.runner train --algorithm "$(or $(ALGORITHM),ppo)" --log-root "$(LOG_ROOT)" --task "$(or $(TASK),anymal_c_flat)" --num_envs "$(or $(NUM_ENVS),64)" --seed "$(or $(SEED),0)" --max_iterations "$(or $(ITERATIONS),5)" --run_name "$(or $(RUN_NAME),$(or $(ALGORITHM),ppo)_s$(or $(SEED),0))" --headless
rl-validate-dry-run:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(SCENARIO)" in flat_tracking|slope|stairs|random_terrain|push|low_friction) ;; *) echo "SCENARIO must be flat_tracking, slope, stairs, random_terrain, push, or low_friction" >&2; exit 2;; esac
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.visualize --algorithm "$(or $(ALGORITHM),ppo)" --training-log-root "$(LOG_ROOT)" --scenario "$(SCENARIO)" --steps "$(or $(STEPS),600)" --dry-run
rl-validate:
	@test -n "$(LOG_ROOT)" || (echo "LOG_ROOT is required" >&2; exit 2)
	@case "$(SCENARIO)" in flat_tracking|slope|stairs|random_terrain|push|low_friction) ;; *) echo "SCENARIO must be flat_tracking, slope, stairs, random_terrain, push, or low_friction" >&2; exit 2;; esac
	@test -x "$(RL_PYTHON)" || (echo "RL_PYTHON is not executable: $(RL_PYTHON)" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(RL_VIEW_ENV) PYTHONPATH=src $(RL_PYTHON) -m qrs_patrol.training.visualize --algorithm "$(or $(ALGORITHM),ppo)" --training-log-root "$(LOG_ROOT)" --scenario "$(SCENARIO)" --steps "$(or $(STEPS),600)"
rl-visualize-list:
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.visualize --list
rl-visualize-dry-run:
	@case "$(SCENARIO)" in flat_tracking|slope|stairs|random_terrain|push|low_friction) ;; *) echo "SCENARIO must be flat_tracking, slope, stairs, random_terrain, push, or low_friction" >&2; exit 2;; esac
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.visualize --algorithm "$(or $(ALGORITHM),ppo)" --scenario "$(SCENARIO)" --steps "$(or $(STEPS),600)" --dry-run $(if $(LOG_ROOT),--training-log-root "$(LOG_ROOT)",) $(if $(CHECKPOINT_FILE),--checkpoint-file "$(CHECKPOINT_FILE)",)
rl-visualize:
	@case "$(SCENARIO)" in flat_tracking|slope|stairs|random_terrain|push|low_friction) ;; *) echo "SCENARIO must be flat_tracking, slope, stairs, random_terrain, push, or low_friction" >&2; exit 2;; esac
	@test -x "$(RL_PYTHON)" || (echo "RL_PYTHON is not executable: $(RL_PYTHON)" >&2; exit 2)
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(RL_VIEW_ENV) PYTHONPATH=src $(RL_PYTHON) -m qrs_patrol.training.visualize --algorithm "$(or $(ALGORITHM),ppo)" --scenario "$(SCENARIO)" --steps "$(or $(STEPS),600)" $(if $(LOG_ROOT),--training-log-root "$(LOG_ROOT)",) $(if $(CHECKPOINT_FILE),--checkpoint-file "$(CHECKPOINT_FILE)",)
metrics:
	@test -n "$(LOG)" || (echo "LOG is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.metrics --log "$(LOG)" --output "$(OUTPUT)"
eval:
	@test -n "$(TRAINING_ROOT)" || (echo "TRAINING_ROOT is required" >&2; exit 2)
	@test -n "$(LOAD_RUN)" || (echo "LOAD_RUN is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	@case "$(SCENARIO)" in flat_tracking|slope|stairs|random_terrain|push|low_friction) ;; *) echo "invalid SCENARIO" >&2; exit 2;; esac
	@mkdir -p "$(WORKSPACE_TMP)/cache/torch_extensions" "$(WORKSPACE_TMP)/cache/matplotlib" "$(WORKSPACE_TMP)/pycache"
	$(LEGACY_ENV) PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.evaluate --algorithm "$(or $(ALGORITHM),ppo)" --training-log-root "$(TRAINING_ROOT)" --output "$(OUTPUT)" --scenario "$(SCENARIO)" --episodes 20 --task anymal_c_flat --num_envs 20 --seed 42 --load_run "$(LOAD_RUN)" --checkpoint 300 --headless
eval-suite:
	@test -n "$(TRAINING_ROOT)" || (echo "TRAINING_ROOT is required" >&2; exit 2)
	@test -n "$(LOAD_RUN)" || (echo "LOAD_RUN is required" >&2; exit 2)
	@test -n "$(OUTPUT_ROOT)" || (echo "OUTPUT_ROOT is required" >&2; exit 2)
	@for scenario in flat_tracking slope stairs random_terrain push low_friction; do \
		$(MAKE) eval PYTHON="$(PYTHON)" ALGORITHM="$(or $(ALGORITHM),ppo)" TRAINING_ROOT="$(TRAINING_ROOT)" LOAD_RUN="$(LOAD_RUN)" OUTPUT="$(OUTPUT_ROOT)/$$scenario" SCENARIO="$$scenario" || exit $$?; \
	done
ablation-report:
	@test -n "$(RUNS_ROOT)" || (echo "RUNS_ROOT is required" >&2; exit 2)
	@test -n "$(BASELINE)" || (echo "BASELINE is required" >&2; exit 2)
	@test -n "$(OUTPUT_JSON)" || (echo "OUTPUT_JSON is required" >&2; exit 2)
	@test -n "$(OUTPUT_MD)" || (echo "OUTPUT_MD is required" >&2; exit 2)
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.training.reports.ablation --runs-root "$(RUNS_ROOT)" --baseline "$(BASELINE)" --config configs/experiments/reward_ablations.json --output-json "$(OUTPUT_JSON)" --output-md "$(OUTPUT_MD)" $(if $(BATCH_ID),--batch-id "$(BATCH_ID)",)
ablation-train-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/train_reward_ablations.sh
ablation-eval-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/evaluate_reward_ablations.sh
ablation-audit:
	$(PYTHON) scripts/experiments/audit_reward_ablations.py $(if $(BATCH_ID),--batch-id "$(BATCH_ID)",) $(if $(REPORT),--report "$(REPORT)",)
robustness-train-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/train_robustness_stages.sh
robustness-eval-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/evaluate_robustness_stages.sh
policy-export-batch:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/export_and_verify_policy.sh
gazebo-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/validate_ros_gazebo.sh
sensors-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/validate_tf_sensors.sh
navigation-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/validate_navigation.sh
mission-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) $(if $(NAVIGATION_BATCH_ID),NAVIGATION_BATCH_ID="$(NAVIGATION_BATCH_ID)",) scripts/experiments/validate_patrol_mission.sh
obstacle-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) $(if $(NAVIGATION_BATCH_ID),NAVIGATION_BATCH_ID="$(NAVIGATION_BATCH_ID)",) scripts/experiments/validate_obstacle_avoidance.sh
anomaly-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/validate_anomaly_detection.sh
policy-select:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/select_and_export_policy.sh
locomotion-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/validate_policy_integration.sh
terrain-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) $(if $(M0_BATCH_ID),M0_BATCH_ID="$(M0_BATCH_ID)",) scripts/experiments/validate_terrain.sh
integrated-patrol-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) $(if $(M0_BATCH_ID),M0_BATCH_ID="$(M0_BATCH_ID)",) $(if $(TERRAIN_BATCH_ID),TERRAIN_BATCH_ID="$(TERRAIN_BATCH_ID)",) scripts/experiments/validate_integrated_patrol.sh
safety-validate:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) $(if $(M0_BATCH_ID),M0_BATCH_ID="$(M0_BATCH_ID)",) $(if $(TERRAIN_BATCH_ID),TERRAIN_BATCH_ID="$(TERRAIN_BATCH_ID)",) $(if $(PATROL_BATCH_ID),PATROL_BATCH_ID="$(PATROL_BATCH_ID)",) scripts/experiments/validate_fault_recovery.sh
benchmark-plan:
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.benchmarking.campaign plan --tier "$(if $(TIER),$(TIER),M0)" $(if $(OUTPUT),--output "$(OUTPUT)",)
benchmark-audit:
	@test -n "$(RESULTS)" || (echo "RESULTS is required" >&2; exit 2)
	@test -n "$(OUTPUT)" || (echo "OUTPUT is required" >&2; exit 2)
	PYTHONPATH=src $(PYTHON) -m qrs_patrol.benchmarking.campaign audit --results "$(RESULTS)" --output "$(OUTPUT)"
benchmark-validate:
	PYTHON="$(PYTHON)" WORKSPACE_TMP="$(WORKSPACE_TMP)" $(if $(BATCH_ID),BATCH_ID="$(BATCH_ID)",) scripts/experiments/validate_four_scenes.sh --run
visualize-list:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" scripts/visualize.sh --list
visualize-dry-run:
	@test -n "$(SCENARIO)" || (echo "SCENARIO is required" >&2; exit 2)
	WORKSPACE_TMP="$(WORKSPACE_TMP)" scripts/visualize.sh "$(SCENARIO)" --dry-run
visualize:
	@test -n "$(SCENARIO)" || (echo "SCENARIO is required" >&2; exit 2)
	WORKSPACE_TMP="$(WORKSPACE_TMP)" scripts/visualize.sh "$(SCENARIO)"
system:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" scripts/run_system.sh $(if $(SCENE),--scene "$(SCENE)",) $(if $(HEADLESS),--headless,) $(if $(ALLOW_FAULT_INJECTION),--allow-fault-injection,)
system-dry-run:
	WORKSPACE_TMP="$(WORKSPACE_TMP)" scripts/run_system.sh --dry-run $(if $(SCENE),--scene "$(SCENE)",) $(if $(HEADLESS),--headless,) $(if $(ALLOW_FAULT_INJECTION),--allow-fault-injection,)
fault:
	@test -n "$(FAULT)" || (echo "FAULT is required" >&2; exit 2)
	scripts/inject_fault.sh "$(FAULT)"
report:
	$(QRS) report
test:
	PYTHONPATH=src $(PYTHON) -m unittest discover -s tests -v
