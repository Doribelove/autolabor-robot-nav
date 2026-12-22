# -*- coding: utf-8 -*-
"""Qt-authorised cloud planning and MCP control for the indoor J6M robot."""

__version__ = "0.3.0"

# Source-launched MCP workers also need the catkin-generated msg/srv modules.
from pkgutil import extend_path
__path__ = extend_path(__path__, __name__)
