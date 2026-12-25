"""AGG15 local-link Ethernet endpoint. Host configuration, never an RMII bit driver."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Ethernet:
    local: int = 1
    peer: int = 2
    rx_flow: int | None = 0
    tx: bool = True
    g2: bool = False

    def __post_init__(self):
        if self.local not in range(256) or self.peer not in range(256):
            raise ValueError('station IDs are bytes; peer 255 selects broadcast')
        if self.rx_flow is not None and self.rx_flow not in range(8):
            raise ValueError('expected receive flow 0..7')
        if not self.tx and self.rx_flow is None:
            raise ValueError('select at least one direction')
        if self.g2 and self.tx:
            raise ValueError('G2 is receive-only; use G1 for Ethernet transmission')

    @property
    def control(self):
        return 0x80 | (0x40 if self.tx else 0) | (0 if self.rx_flow is None else 0x20 | self.rx_flow << 2)

    def enable(self, host):
        """Requires idle pair 0/1. Set weights, routes and other port programs separately."""
        if host.read(0xf0,4) != b'AGG1' or host.read(0x16,1) != b'\0':
            raise RuntimeError('expected an idle AGG15 MAC')
        if any(host.read(0x10,2)) or any((b & 7)<2 for b in host.read(6,4)):
            raise RuntimeError('release both engine roles and extension ownership first')
        ids=bytes([self.local,self.peer])
        # On earlier AGG1 chips these addresses are reserved and read zero.
        # First require an unambiguous write/readback before touching any pins.
        test=bytes([self.local or 1,self.peer])
        host.write(0x1e,test)
        if host.read(0x1e,2)!=test:
            raise RuntimeError('no writable MAC station registers')
        if test!=ids:
            host.write(0x1e,ids)
        if host.read(0x1e,2)!=ids:
            raise RuntimeError('station readback mismatch')
        gang=0x40 if self.g2 else 0x20
        host.write(0,[gang])
        if host.read(0,1)!=bytes([gang]):
            raise RuntimeError('gang not available')
        host.write(0x16,[self.control])
        if host.read(0x16,1)!=bytes([self.control]):
            raise RuntimeError('MAC lease rejected; check busy engines, queue occupancy and pin owners')

    @staticmethod
    def stop(host):
        """Release when fully drained. Do not change pad mode underneath the PHY."""
        host.write(0x16,[0])
        if host.read(0x16,1)!=b'\0':
            raise RuntimeError('MAC busy; stop sources, drain both directions and retry')

    @staticmethod
    def counters(host):
        rx,tx=host.read(0x52,2)
        bad,overflow=host.read(0x5e,2)
        return dict(received=rx,sent=tx,rejected=bad,overflow=overflow,status=host.read(0x17,1)[0])
