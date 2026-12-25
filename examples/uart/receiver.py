"""Compile a gapless 8N1 receive image and bound the sender's bit period."""
from dataclasses import dataclass
from fractions import Fraction

from programs import assemble, sense


@dataclass(frozen=True)
class Receiver:
    image: bytes
    samples: tuple[int, ...]
    stop_hold: int
    min_period: Fraction
    max_period: Fraction
    scale: int = 1


def receive(baud, hz=50_000_000, *, scale=1):
    """Use absolute sample times to avoid accumulating bit rounding error.

    The returned period envelope is in fabric clocks. It assumes back-to-back
    frames, idle qualification before the first start, and sync_tx(2) egress.
    """
    if not all(type(v) is int and v > 0 for v in (hz, baud)):
        raise ValueError("clock frequency and baud must be positive integers")
    if type(scale) is not int or scale not in (1, 8):
        raise ValueError("use a 1 or 8 clock time unit")
    # Every center lies at 1 + k*scale from the detected falling edge.
    # Round absolute times to that grid. Preserve the classic floor for x1.
    centers = tuple(1 + ((2*i+1)*hz - 2*baud + 2*baud*(scale//2)) //
                    (2*baud*scale) * scale for i in range(10))
    # Launch on the first low observation. The delay begins one tick later.
    words = [sense("wait", 1024, bit=1), sense("wait", 1024)]

    def hold(op, ticks, bit=0):
        ticks, residue = divmod(ticks, scale)
        if residue:
            raise ValueError("duration outside selected time grid")
        if ticks < 1 or ticks > 32 * 1024:
            raise ValueError("sample spacing cannot be encoded")
        words.append(sense(op, min(ticks, 1024), bit=bit))
        ticks -= 1024
        while ticks > 0:
            words.append(sense("delay", min(ticks, 1024)))
            ticks -= 1024

    hold("delay", centers[0] - 1)
    for i, (left, right) in enumerate(zip(centers, centers[1:])):
        hold("expect" if i == 0 else "sample", right - left)
    # At slow rates half a stop bit can exceed the next WAIT. Keep the
    # receiver busy until about half a WAIT before the next nominal start.
    tail = max(1, (10 * hz // baud - centers[-1])//scale - 512) * scale
    hold("expect", tail, 1)
    image = assemble(words)

    # A sample at s sees elapsed time [s, s+1) in the ideal sampled model.
    # It must stay inside bit i for every phase. Allow 40 ticks per sync TX.
    earliest = max(Fraction(s + 1, i + 1) for i, s in enumerate(centers))
    latest = min(Fraction(s, i) for i, s in enumerate(centers) if i)
    # After the stop hold: drop busy, retire, rearm, qualify high, wait low.
    idle = centers[-1] + tail + 3
    earliest = max(earliest, Fraction(idle + 1, 10), Fraction(40, 10))
    latest = min(latest, Fraction(idle + 1024*scale, 10))
    if not earliest <= Fraction(hz, baud) <= latest:
        raise ValueError("insufficient time to sample and rearm at this baud")
    return Receiver(image, centers, tail, earliest, latest, scale)


def receive_stream(baud, hz=50_000_000, *, qualify=True):
    """FABRIC_STREAM_RX: one run receives back-to-back frames.

    Load lane 0 after control 27 instead of an ordinary CLEAR. Elsewhere the
    final word is an ordinary DELAY.

    After the stop check, LOOP publishes the byte and returns to the start
    WAIT in one clock, so the run never retires between frames. Check the
    stop bit as late as the rearm allows.
    """
    from programs import loop
    if not all(type(v) is int and v > 0 for v in (hz, baud)):
        raise ValueError("clock frequency and baud must be positive integers")
    period = Fraction(hz, baud)
    centers = [1 + ((2*i+1)*hz - 2*baud) // (2*baud) for i in range(10)]
    # Stop check, LOOP and the live start WAIT take three clocks. Check the
    # stop bit early enough to leave a clock of margin before the next start,
    # which centres the period window on the nominal rate at 5 ticks per bit.
    frame = 10 * hz // baud
    centers[9] = min(centers[9], frame - 4)
    if centers[9] <= centers[8]:
        raise ValueError("insufficient time to check the stop bit and loop")
    words = [sense("wait", 1024, bit=1)] if qualify else []
    target = len(words)
    words.append(sense("wait", 1024))

    def hold(op, ticks, bit=0):
        if ticks < 1 or ticks > 1024:
            raise ValueError("sample spacing cannot be encoded")
        words.append(sense(op, ticks, bit=bit))

    hold("delay", centers[0] - 1)
    for i, (left, right) in enumerate(zip(centers, centers[1:])):
        hold("expect" if i == 0 else "sample", right - left)
    hold("expect", 1, 1)
    words.append(loop(target))
    image = assemble(words)
    earliest = max(Fraction(s + 1, i + 1) for i, s in enumerate(centers))
    latest = min(Fraction(s, i) for i, s in enumerate(centers) if i)
    # Back-to-back: the WAIT is live at centers[9] + 2 and must precede
    # the next start by a clock. Idle gaps are unconstrained up to 1024.
    earliest = max(earliest, Fraction(centers[9] + 3, 10))
    if not earliest <= period <= latest:
        raise ValueError("insufficient time to sample and loop at this baud")
    return Receiver(image, tuple(centers), 1, earliest, latest)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baud", type=int)
    parser.add_argument("--scale", type=int, choices=(1, 8), default=1)
    args = parser.parse_args()
    try:
        rx = receive(args.baud, scale=args.scale)
    except ValueError as error:
        parser.error(str(error))
    if rx.scale == 8:
        print("Select lane 0 and issue control 31 instead of ordinary CLEAR.")
    print(f"{len(rx.image)//2} words, stop hold {rx.stop_hold} clocks")
    print(f"Peer bit period {rx.min_period} to {rx.max_period} clocks")
    print(rx.image.hex(" "))
