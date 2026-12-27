"""Sole formal user entry; composes deployment around the packaged application."""
from functools import partial
from companionbot_behavior.app import main as application_main
from companionbot_bringup.hardware_profile import run_profile

main = partial(application_main, hardware_runner=run_profile)

if __name__ == "__main__":
    main()
