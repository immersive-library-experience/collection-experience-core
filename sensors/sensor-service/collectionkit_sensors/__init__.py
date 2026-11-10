"""CollectionKit sensor-service.

Camera (MediaPipe hands/gestures) + HLK-LD2450 radar → intents → OSC to TouchDesigner / conductor,
following src/Renderers.TD/contract.md (v0.2). Frames never leave this process; only skeleton
coordinates and intents are emitted.
"""

__version__ = "0.1.0"
