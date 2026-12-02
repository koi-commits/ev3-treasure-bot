"""Module constants of src/mission.py that the function-level tests need."""
import harness  # noqa: F401  (puts src/ and the mocks on sys.path)
import config

SPOTS = ((config.SENSOR_OFFSET_MM, config.SENSOR_LATERAL_MM),
         (config.SENSOR_RIGHT_OFFSET_MM, config.SENSOR_RIGHT_LATERAL_MM))
