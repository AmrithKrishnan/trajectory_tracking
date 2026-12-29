"""The `path-lab` command: starts Streamlit on app.py."""

import subprocess
import sys
from pathlib import Path


def main() -> None:
    app = Path(__file__).with_name("app.py")
    command = [sys.executable, "-m", "streamlit", "run", str(app), "--theme.base", "light"]
    command += ["--server.address", "localhost", "--browser.gatherUsageStats", "false",
                "--client.toolbarMode", "minimal", *sys.argv[1:]]
    try:
        sys.exit(subprocess.call(command))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
