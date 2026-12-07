.PHONY: test-unit test-sdk test-motion test-all

export PYTHONPATH := src/amp_ros_bridge:$(PYTHONPATH)

test-unit:
	python3 tests/test_plans.py
	python3 tests/test_perception.py

test-sdk:
	docker exec -i rc10_amp-amp-agent-1 python - < tests/test_sdk_patch.py

test-motion:
	docker exec -i rc10_amp-amp-bridge-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && PYTHONPATH=/ws/src/amp_ros_bridge:$$PYTHONPATH python3 tests/motion_gate.py'

test-all: test-unit test-sdk test-motion
