"""PC 端保护参数。来源、单位与限制见 docs/参数手册.md。"""
import numpy as np

FLOOR_MM = 18.0
DROP_MM = 4.0
SPAN_MM = 2.0
RATE = np.array([200., 320., 320., 280., 300., 220.])
ACCEL = np.array([500., 720., 720., 620., 700., 500.])
RATE.flags.writeable = ACCEL.flags.writeable = False
