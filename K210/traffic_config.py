# K210 CanMV, QVGA RGB565. Tune with the actual camera, lighting and track.
HMIRROR = False
VFLIP = False
SIGN_BLACK = (0, 65, -128, 127, -128, 127)  # grey printed toner differs from tape
RED = (15, 95, 30, 127, -20, 100)
GREEN = (15, 95, -90, -20, -40, 100)
# Traffic-light meaning requested: a sufficiently large red/green object.
# Full image by default; overlays are drawn ONLY AFTER all detections.
LIGHT_ROI = (0, 0, 320, 240)
LIGHT_MIN_PIXELS = 1991  # 2560 * 700 / 900, rounded
LIGHT_MIN_AREA = 2560  # 1/30 of a 320x240 image
# Search the whole image so a close / low-mounted sign is not cropped out.
SIGN_ROI = (0, 0, 320, 240)
SIGN_MIN_SIDE = 26
SIGN_MAX_SIDE = 230
SIGN_MIN_PIXELS = 100
SIGN_MAX_CANDIDATES = 3
SIGN_THRESHOLD = 0.74
SIGN_MARGIN = 0.035
SIGN_CONFIRM_FRAMES = 1
SIGN_HOLD_MS = 0
GRID = 24
MIN_CONTRAST = 12
# "center_line": follows existing single black tape.
# "two_edges": follows midpoint of two separated black lane boundaries.
LANE_MODE = "two_edges"
# Multiple scan bands. Use consistent perspective across at least three.
LANE_ROIS = tuple((2, y-5, 316, 10) for y in (42, 57, 72, 87, 102, 117))
LANE_REFERENCE_Y = (66, 102)
LANE_CENTER_X = (160, 160)
LANE_MIN_PIXELS = 24
LANE_MIN_L_GAP = 6
LANE_MIN_SIDE_CONTRAST = 10
LANE_PAIR_MAX_DX = 95
LANE_SMOOTH_NEW = 0.55
LANE_DEADBAND_PX = 4
LANE_MAX_BLOB_WIDTH = 110
UART_RX_PIN = 0
UART_TX_PIN = 1
UART_BAUD = 115200
FRAME_PERIOD_MS = 50  # upper frame-rate limit, not a synthetic heartbeat
FRAME_MAX_PROCESS_MS = 1000  # a late image result must not be advertised as fresh
SHOW_LCD = True
DEBUG_PERIOD_MS = 500

# Hardware image brightness boost. Optional setters fail softly on older sensors.
CAMERA_BRIGHTNESS = 2  # Sipeed supported range: -2 .. +2
CAMERA_CONTRAST = 1
CAMERA_WARMUP_MS = 3000
SIGN_ADAPTIVE_GAP = 8  # LAB L gap below the estimated light background
DARK_L_LEVEL = 25
DARK_CONFIRM_FRAMES = 4
DARK_EXPOSURE_US = 40000  # 40 ms; avoid arbitrarily long motion-blurring exposure
DARK_GAIN_DB = 16
BRIGHT_L_LEVEL = 80
