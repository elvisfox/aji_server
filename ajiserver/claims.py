"""AJI resource claims: arbitration between clients sharing a TAP.

A claim is (type, length, value), see AJI_CLAIM_TYPE / AJI_CLAIM2 in aji.h:

    type bits  11 WEAK | 10 OVERLAID | 9 OVERLAY | 8 SHARED | 7..0 RESOURCE
    RESOURCE   0 = IR value, 1 = overlay DR value (SLD hub node select + virtual IR)
    length     overlay claims only: overlay DR length in bits, 0 = any
    value      ~0 with WEAK = every value of that resource

Division of labour (from libaji_client, jtag_client_chain.cpp claimed_class()):
the client itself refuses instructions it did not claim at all, and treats
strong (exclusive / shared) claims as safe - it may even defer them, assuming
success.  Only weak claims are left to the server.  So the server:

* at OPEN_DEVICE: refuses an open whose strong claims collide with another
  client's strong claims on the same TAP, unless both are SHARED
  (AJI_CHAINS_CLAIMED).  Weak claims never collide at open time.
* at access time (AJI_INSTRUCTION_CLAIMED on refusal):
  - a value the client holds a strong claim on: always allowed;
  - a weakly claimed value, or one with no matching claim at all (raw
    whole-chain access, or an overlay value the client's claims do not
    describe): refused only if another client holds an *exclusive* claim on it.

  aji.h says "a subsequent exclusive or shared claim will override a weak
  claim".  We read that as precedence when claims compete, not as "shared
  claims block weak access": on real hardware, refusing Quartus' memory editor
  (weak claims) an overlay value that System Console held *shared* made the
  Quartus client send a nonsense ACCESS_DR and abort, i.e. Intel's server
  evidently does not refuse there.  A shared claim invites others in.

"Other client" means another connection: opens of the same session never
conflict with each other (e.g. Quartus Programmer + its own SFL hub client).
Unmatched overlay values are not refused outright because some clients
(OpenOCD's vjtag driver) claim bare virtual-IR values that do not match the
overlay value they actually write, and that works with Intel's server.
"""
from __future__ import annotations

from typing import Iterable

Claim = tuple[int, int, int]          # (type, length, value)

RES_IR = 0x00
RES_OVERLAY = 0x01
SHARED = 0x0100
OVERLAY = 0x0200
OVERLAID = 0x0400
WEAK = 0x0800
ALL_VALUES = (0xFFFFFFFFFFFFFFFF, 0xFFFFFFFF)


def resource(ctype: int) -> int:
    return ctype & 0xFF


def is_weak(ctype: int) -> bool:
    return bool(ctype & WEAK)


def is_shared(ctype: int) -> bool:
    return bool(ctype & SHARED)


def _len_ok(clen: int, length: int | None) -> bool:
    return clen == 0 or length is None or clen == length


def matches(claim: Claim, res: int, value: int, length: int | None = None) -> bool:
    """Does this claim cover (resource, value[, overlay length])?"""
    ctype, clen, cval = claim
    if resource(ctype) != res:
        return False
    if res == RES_OVERLAY and not _len_ok(clen, length):
        return False
    if is_weak(ctype) and cval in ALL_VALUES:
        return True
    return cval == value


def _collide(a: Claim, b: Claim) -> bool:
    """Two strong claims on the same resource value that are not both SHARED."""
    (ta, la, va), (tb, lb, vb) = a, b
    if is_weak(ta) or is_weak(tb) or resource(ta) != resource(tb) or va != vb:
        return False
    if resource(ta) == RES_OVERLAY and la and lb and la != lb:
        return False
    return not (is_shared(ta) and is_shared(tb))


def validate(claims: Iterable[Claim]) -> bool:
    """Exclusive access to an overlay register (IR with OVERLAY bit) is not allowed."""
    return all(not (resource(t) == RES_IR and t & OVERLAY and not t & SHARED and not t & WEAK)
               for t, _, _ in claims)


def open_conflict(new: Iterable[Claim], others: Iterable[Claim]) -> Claim | None:
    """First strong claim of `others` that `new` collides with, or None."""
    others = [c for c in others if not is_weak(c[0])]
    for c in new:
        for o in others:
            if _collide(c, o):
                return o
    return None


def may_access(own: Iterable[Claim], others: Iterable[Claim], res: int, value: int,
               length: int | None = None) -> bool:
    if any(not is_weak(c[0]) and matches(c, res, value, length) for c in own):
        return True                                           # own strong claim
    # weak or unclaimed: only another client's exclusive claim blocks
    return not any(not is_weak(c[0]) and not is_shared(c[0]) and matches(c, res, value, length)
                   for c in others)


def overlay_irs(claims: Iterable[Claim]) -> set[int]:
    """IR values declared as selecting the overlay register (OVERLAY bit)."""
    return {v for t, _, v in claims if resource(t) == RES_IR and t & OVERLAY}


def overlaid_irs(claims: Iterable[Claim]) -> set[int]:
    """IR values whose DR meaning depends on the overlay (OVERLAID bit)."""
    return {v for t, _, v in claims if resource(t) == RES_IR and t & OVERLAID}
