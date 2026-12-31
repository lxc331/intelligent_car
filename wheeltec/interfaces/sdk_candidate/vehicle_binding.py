"""Explicit reviewed identity, separate from credentials and source freshness.

Physical numbering is user-confirmed. boot_id must be reviewed anew before a
future live trial; fixture boot IDs are simulation only, never current claims.
"""
from dataclasses import asdict, dataclass
import uuid

IDENTITIES = {
    'wheeltec-02': (1, 'LOCAL_HOST2_HERE', 'LOCAL_SN2_HERE', 1),
    'wheeltec-01': (2, 'LOCAL_HOST1_HERE', 'LOCAL_SN1_HERE', 2),
}

@dataclass(frozen=True)
class VehicleBinding:
    vehicle_id: str
    endpoint: str
    board_sn: str
    domain_id: int
    boot_id: str

    def __post_init__(self):
        if type(self.domain_id) is not int:
            raise ValueError('explicit integer Domain required')
        known = IDENTITIES.get(self.vehicle_id)
        if known is None or (self.endpoint, self.board_sn, self.domain_id) != known[1:]:
            raise ValueError('vehicle_ip_board_domain_mismatch')
        if str(uuid.UUID(self.boot_id)) != self.boot_id:
            raise ValueError('explicit canonical reviewed boot UUID required')

    @property
    def physical_number(self):
        return IDENTITIES[self.vehicle_id][0]

    def wire(self):
        return asdict(self)

    def check_observed(self, board_sn, boot_id):
        if (board_sn.rstrip('\0\n'), boot_id.strip()) != (self.board_sn, self.boot_id):
            raise ValueError('observed_board_or_boot_mismatch')
