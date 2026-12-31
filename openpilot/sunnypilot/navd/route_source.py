class RouteSource:
  """What the sources of NavDestination share: each reports its status and only removes its own destination."""

  def __init__(self, params, status_key: str):
    self._params = params
    self._status_key = status_key
    self._status: str | None = None
    self._destination: dict[str, float] | None = None

  def set_status(self, status: str):
    if status != self._status:
      self._status = status
      self._params.put(self._status_key, status)

  def clear(self):
    # another source may have set its own since
    if self._destination is not None and self._params.get("NavDestination") == self._destination:
      self._params.remove("NavDestination")
    self._destination = None
