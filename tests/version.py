"""The umbrella header must report the version from the Arduino manifest."""
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
version = re.search(r"^version=(.+)$", (root / "library.properties").read_text(), re.M)[1]
header = (root / "src/ArduinoNRF_Thread.h").read_text()
assert f'#define ARDUINONRF_THREAD_VERSION "{version}"' in header.splitlines()
