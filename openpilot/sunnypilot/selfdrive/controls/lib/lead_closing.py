"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL

V_LEAD_STD_0 = 3.0  # m/s, how far off the model's speed may be for a new lead
LEAD_ACCEL_STD = 0.6  # m/s per sqrt(s)
CONFIDENCE = 0.7  # standard deviations the speed from distance must be slower by
CORRECTION_MAX = 8.0  # m/s
NEAR_BP = [20.0, 35.0]  # m, closer than this the model's own speed is right: none, full
UNSURE_STD = 0.12  # of the distance: torn between two cars, the model slides its distance from one to the other
LOST_FRAMES = 10  # unsure or without a lead for this long: start over
JUMP_STD, JUMP_MIN, JUMP_FRAMES = 5.0, 2.5, 3  # a distance this far off (std, m) for this long is another car
NOISE_CORR = 6.0  # frames the distance noise stays correlated


class LeadClosing:
  """The model reads a far, slower car as almost as fast as us, while its distance shrinks at the true rate.
  A Kalman filter gets the lead's speed from its distance and our own speed; it only ever makes the lead slower."""

  def __init__(self):
    self.active = False

  def correct(self, lead, d_std, v_ego):
    """Slow a camera-only lead (radarState leadOne or leadTwo) down to what its distance says."""
    if lead.radar or not lead.present:
      self.skip(v_ego, 0.0)
      return

    std = 0.2 + 0.011 * lead.dRel
    if d_std > UNSURE_STD * lead.dRel:
      self.skip(v_ego, lead.aLeadK)
    elif not self.active:
      self.start(lead, std)
    else:
      self.predict(v_ego, lead.aLeadK)
      self.lost = 0
      if not self.measure(lead, std):
        return  # maybe another car: this one's speed says nothing about it

    if self.active:
      slower = max(self.v + CONFIDENCE * self.p11 ** 0.5, 0.0) - lead.vLead
      dv = float(np.clip(slower, -CORRECTION_MAX, 0.0) * np.interp(lead.dRel, NEAR_BP, [0.0, 1.0]))
      lead.vRel += dv
      lead.vLead += dv
      lead.vLeadK += dv

  def start(self, lead, std):
    self.d, self.v = lead.dRel, lead.vLead
    self.p00, self.p01, self.p11 = NOISE_CORR * std ** 2, 0.0, V_LEAD_STD_0 ** 2  # covariance
    self.jumps = self.lost = 0
    self.active = True

  def skip(self, v_ego, a_lead):
    if self.active:
      self.predict(v_ego, a_lead)
      self.lost += 1
      self.active = self.lost < LOST_FRAMES

  def predict(self, v_ego, a_lead):
    self.d += (self.v - v_ego) * DT_MDL
    self.v += a_lead * DT_MDL
    self.p00 += DT_MDL * (2 * self.p01 + DT_MDL * self.p11)
    self.p01 += DT_MDL * self.p11
    self.p11 += LEAD_ACCEL_STD ** 2 * DT_MDL

  def measure(self, lead, std):
    err = lead.dRel - self.d
    if abs(err) > max(JUMP_STD * std, JUMP_MIN):
      self.jumps += 1
      if self.jumps >= JUMP_FRAMES:
        self.start(lead, std)
      return False
    self.jumps = 0

    s = self.p00 + NOISE_CORR * std ** 2
    k0, k1 = self.p00 / s, self.p01 / s
    self.d += k0 * err
    self.v += k1 * err
    self.p11 -= k1 * self.p01
    self.p01 -= k0 * self.p01
    self.p00 -= k0 * self.p00
    return True
