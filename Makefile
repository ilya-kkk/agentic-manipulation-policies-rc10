.PHONY: test-unit test-sdk test-motion test-stop test-all

export PYTHONPATH := src/amp_ros_bridge:$(PYTHONPATH)
COMPOSE := docker compose exec -T

test-unit:
	python3 tests/test_plans.py
	python3 tests/test_episode.py
	python3 tests/test_perception.py

test-sdk:
	$(COMPOSE) amp-agent python - < tests/test_sdk_patch.py

test-motion:
	$(COMPOSE) amp-bridge bash -lc 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && PYTHONPATH=/ws/tests:/ws/src/amp_ros_bridge:$$PYTHONPATH python3 tests/motion_closed.py'

test-stop:
	$(COMPOSE) amp-bridge bash -lc 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && cd /ws && PYTHONPATH=/ws/tests:/ws/src/amp_ros_bridge:$$PYTHONPATH python3 tests/motion_stop.py && python3 tests/gate2_live.py'

test-all: test-unit test-sdk test-motion test-stop
