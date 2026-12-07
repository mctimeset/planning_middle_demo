"""Per-request gateway validation timestamps, independent of downstream work."""
from datetime import datetime, timezone
import json
import logging
import time
from uuid import uuid4

LOG = logging.getLogger(__name__)


def _utc(epoch_ns):
    seconds, fraction = divmod(epoch_ns, 1_000_000_000)
    return datetime.fromtimestamp(seconds, timezone.utc).replace(
        microsecond=fraction // 1000).isoformat(timespec='microseconds').replace('+00:00', 'Z')


class ValidationTiming:
    """Capture body completion and freeze the result before business execution."""

    def __init__(self, path, client_ip):
        self.request_id = uuid4().hex
        self.path, self.client_ip = path, client_ip
        self.received_ns = None
        self.received_epoch_ns = None
        self.result = None

    def body_received(self):
        self.received_ns = time.perf_counter_ns()
        self.received_epoch_ns = time.time_ns()

    def finish(self, outcome='valid'):
        if self.result is not None:
            return self.result
        end_ns = time.perf_counter_ns()
        end_epoch_ns = time.time_ns()
        measured = self.received_ns is not None and outcome in ('valid', 'invalid')
        self.result = dict(
            scope='gateway_body_to_validation', request_id=self.request_id,
            path=self.path, client_ip=self.client_ip,
            outcome=outcome if self.received_ns is not None else 'body_not_received',
            body_received_at_utc=_utc(self.received_epoch_ns) if self.received_ns is not None else None,
            validation_completed_at_utc=_utc(end_epoch_ns) if measured else None,
            parse_validate_ns=end_ns-self.received_ns if measured else None,
            parse_validate_ms=round((end_ns-self.received_ns)/1_000_000, 6) if measured else None)
        LOG.info('gateway_validation_latency %s', json.dumps(self.result, ensure_ascii=False))
        return self.result
