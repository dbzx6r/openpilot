from openpilot.selfdrive.ui.mici.layouts.settings.wrx_lighting import SubaruLightingButton
from openpilot.system.ui.widgets.scroller import NavScroller


class WrxPilotLayoutMici(NavScroller):
  """Features made for this fork."""

  def __init__(self):
    super().__init__()
    self._scroller.add_widgets([SubaruLightingButton()])
