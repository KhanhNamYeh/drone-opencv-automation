"""Access-log filters for the Flask development server."""

import logging


class CenteringStatusAccessLogFilter(logging.Filter):
    def filter(self, record):
        return "/centering_status" not in record.getMessage()


def suppress_centering_status_access_logs():
    logger = logging.getLogger("werkzeug")
    if getattr(logger, "_centering_status_filter_installed", False):
        return
    logger.addFilter(CenteringStatusAccessLogFilter())
    logger._centering_status_filter_installed = True
