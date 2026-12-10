"""Reference for the native Z timer's state changes; no editor or motion calls."""
from dataclasses import dataclass, replace

from beholder_leg7_input_admission import AdmittedLeg7InputRoute


@dataclass(frozen=True)
class ZPlayback:
    admission: AdmittedLeg7InputRoute
    cursor: int
    status: str = 'running'

    @classmethod
    def start(cls, admission):
        if not isinstance(admission, AdmittedLeg7InputRoute):
            raise ValueError('Z playback requires a preflight-admitted route')
        if admission.seated_index != admission.track.pose_count - 1 or admission.seated_index < 1:
            raise ValueError('Z playback requires a seated starting index with at least one step')
        return cls(admission, admission.seated_index)

    def points_at(self, index):
        track = self.admission.track
        return track.points[index*track.point_count:(index+1)*track.point_count]

    def request_step(self, current_points, *, context_unchanged):
        """Return (new state, requested source index); None means do not dispatch."""
        if self.status != 'running':
            return self, None
        if context_unchanged is not True or current_points != self.points_at(self.cursor):
            return replace(self, status='stale_context'), None
        return self, self.cursor

    def observe_step(self, reply, published_points, *, endpoint_matches=False):
        """Consume one Blueprint reply; stopped states are terminal for this run."""
        if self.status != 'running':
            return self
        if (not isinstance(reply, tuple) or len(reply) != 2 or type(reply[0]) is not bool
                or type(reply[1]) is not int):
            return replace(self, status='unverified_step')
        if reply == (False, self.cursor) and published_points == self.points_at(self.cursor):
            return replace(self, status='blocked')
        next_index = self.cursor - 1
        if reply != (True, next_index) or published_points != self.points_at(next_index):
            return replace(self, status='unverified_step')
        status = 'running' if next_index else 'reached' if endpoint_matches is True else 'endpoint_mismatch'
        return replace(self, cursor=next_index, status=status)
