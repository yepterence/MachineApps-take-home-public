"""
Application Logging
===================

Central logging setup: writes to logs/app.log (rotating at 10MB) and the terminal.

Named app_logging (not logging) so it never shadows the stdlib module.
Modules just call logging.getLogger(__name__); call setup_logging() once at startup.
"""

import logging
import os
import sys
from logging.handlers import RotatingFileHandler
from pathlib import Path

# [timestamp] [backend-module-name] [level] [message]
LOG_FORMAT = "[%(asctime)s] [%(name)s] [%(levelname)s] [%(message)s]"
DEFAULT_LOG_DIR = Path(__file__).resolve().parent / "logs"
DEFAULT_LOG_FILENAME = "app.log"
MAX_LOG_BYTES = 10 * 1024 * 1024  # rotate at 10MB
BACKUP_COUNT = 5

_HANDLER_TAG = "_palletizer_handler"


def setup_logging(
    log_dir: Path | str | None = None,
    filename: str = DEFAULT_LOG_FILENAME,
    level: int = logging.INFO,
) -> Path:
    """
    Configure root logging with a rotating file handler and a console handler.

    Idempotent: calling again replaces only the handlers this function installed,
    so reloads (uvicorn --reload) do not duplicate output.

    Args:
        log_dir: Directory for log files (default: LOG_DIR env var, else backend/logs).
        filename: Log file name inside log_dir.
        level: Minimum level to record.

    Returns:
        Path to the active log file.
    """
    directory = Path(log_dir or os.getenv("LOG_DIR") or DEFAULT_LOG_DIR)
    directory.mkdir(parents=True, exist_ok=True)
    log_path = directory / filename

    formatter = logging.Formatter(LOG_FORMAT)

    file_handler = RotatingFileHandler(
        log_path,
        maxBytes=MAX_LOG_BYTES,
        backupCount=BACKUP_COUNT,
        encoding="utf-8",
    )
    console_handler = logging.StreamHandler(sys.stdout)

    root = logging.getLogger()
    for handler in list(root.handlers):
        if getattr(handler, _HANDLER_TAG, False):
            root.removeHandler(handler)
            handler.close()

    for handler in (file_handler, console_handler):
        handler.setFormatter(formatter)
        handler.setLevel(level)
        setattr(handler, _HANDLER_TAG, True)
        root.addHandler(handler)

    root.setLevel(level)
    return log_path
