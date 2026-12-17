# Entry point in the physical deployment. lab7.mk contains the common Lab 7 targets.
override LAB7_ENV_FILE := .env.real
include lab7.mk

ifneq ($(USE_SIM_TIME)/$(ROS_LOCALHOST_ONLY),false/0)
$(error The physical workspace requires USE_SIM_TIME=false and ROS_LOCALHOST_ONLY=0 in .env.real)
endif

.PHONY: check-survey-config
check-survey-config: mast-head require-robot ## Check the on-site survey settings offline
	@$(ROS_BASE) exec python3 scripts/survey_rooms.py --check-config
