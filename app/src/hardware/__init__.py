"""The arm's hardware behind one small HTTP service (docs/current/54 §3): motion, camera, models, microphone.

Nothing here knows about blocks, bins or plans. `server.py` runs next to the hardware; `client.py` (standard
library only) is what everything else uses, on the board or on the computer.
"""
PROTOCOL = "1.0"
PORT = 8766              # the old console keeps 8765; both cannot run at once (safe_arm.exclusive_lock, /dev/video0)


class HardwareError(Exception):
    """An error with a code the caller can act on (docs/current/54 §3.1)."""
    STATUS = dict(bad_request=400, not_found=404, lease_held=409, lease_lost=409, busy=409, start_mismatch=409,
                  limit=422, stalled=409, stale=503, unavailable=501, failed=500)

    def __init__(self, code: str, message: str, **detail):
        super().__init__(message)
        self.code, self.message, self.detail = code, message, detail

    @property
    def status(self) -> int:
        return self.STATUS.get(self.code, 500)

    def to_dict(self) -> dict:
        return dict(code=self.code, message=self.message, detail=self.detail)
