from openpilot.cereal import messaging
from openpilot.selfdrive.pandad import can_capnp_to_list
from openpilot.sunnypilot.navd.street_lane import NO_OFFER

# DAS_autoLaneChangeState in DAS_status, see tesla_model3_party.dbc. It works with Autopilot off, and it doesn't offer the lane of oncoming traffic.
DAS_STATUS, AUTOPILOT_BUS = 0x39B, 2
STATE_BIT, STATE_MASK = 46, 0x1F
OFFERS = {6: (1, -1), 7: (-1, 1), 8: (1, 1)}
OFFER_TIME = 2.0  # s, it comes twice a second
MARK = DAS_STATUS.to_bytes(4, 'little')


def decode_offer(das_status: bytes) -> tuple[int, int]:
  return OFFERS.get(int.from_bytes(das_status, 'little') >> STATE_BIT & STATE_MASK, NO_OFFER)


class LaneChangeOffer:
  """The sides Tesla would change lanes to, read straight from CAN to leave the code that drives the car alone."""

  def __init__(self):
    self._sock = messaging.sub_sock('can')
    self._offer = NO_OFFER
    self._age = OFFER_TIME

  def read(self, dt: float) -> tuple[int, int]:
    self._age += dt
    # most packets don't have the message, and finding that out is quicker than unpacking them
    packets = [packet for packet in messaging.drain_sock_raw(self._sock) if MARK in packet]
    for _, frames in can_capnp_to_list(packets):
      for address, data, bus in frames:
        if address == DAS_STATUS and bus == AUTOPILOT_BUS and len(data) == 8:
          self._offer = decode_offer(data)
          self._age = 0.0
    return self._offer if self._age < OFFER_TIME else NO_OFFER
