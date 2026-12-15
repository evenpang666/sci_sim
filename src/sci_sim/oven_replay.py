"""Shared views for the passive oven and two-arm handoff."""

OVEN_CAPTIONS = {
    "open_dryer": "左臂拉开干燥箱门",
    "load_dryer": "将玻片送入箱内固定层架",
    "close_dryer": "左臂关闭干燥箱门",
    "dry_substrate": "裸玻片在箱内保温干燥",
    "reopen_dryer": "干燥完成，左臂重新开门",
    "unload_dryer": "从固定层架取片并放回暂存位",
    "park_dryer": "关闭空箱箱门",
    "handover": "左臂将干玻片送到交接托盘",
}

_DOOR = ([-0.74, -0.88, 1.42], [-0.32, -0.13, 0.989], 0.84)
_RACK = ([-0.49, -0.72, 1.093], [-0.39, -0.074, 0.955], 0.68)
OVEN_VIEWS = {
    "open_dryer": _DOOR,
    "load_dryer": _RACK,
    "close_dryer": _DOOR,
    "dry_substrate": _DOOR,
    "reopen_dryer": _DOOR,
    "unload_dryer": _RACK,
    "park_dryer": _DOOR,
    "handover": ([-0.175, -1.0, 1.55], [-0.19, -0.322, 0.92], 0.69),
}


PIPETTE_CAPTIONS = {
    "grasp_pipette": "左臂夹持移液器握柄",
    "withdraw_pipette": "抬起移液器并退出叉架",
    "approach_precursor": "将吸头移至液面上方",
    "press_first_stop_in_air": "右臂按下柱塞至第一停点",
    "immerse_pressed_tip": "保持按压，双臂同步下移",
    "release_plunger_in_liquid": "保持吸头浸入，释放柱塞",
}
PIPETTE_VIEWS = {op: ([0.04, -0.85, 1.17], [0.26, -0.31, 0.934], 0.70) for op in PIPETTE_CAPTIONS}

PIPETTE_CAPTIONS.update(
    {
        "position_over_glass": "将吸头对准玻片中心",
        "dispense_first_stop": "按至第一停点排液",
        "dispense_blowout": "按至第二停点排尽余液",
        "clear_dispense_area": "释放柱塞，移开吸头",
    }
)
PIPETTE_VIEWS.update(
    {
        "grasp_pipette": ([0.005, -0.54, 1.045], [0.28, -0.38, 0.94], 0.992),
        "press_first_stop_in_air": ([0.438, -0.387, 1.125], [0.257, -0.266, 1.073], 0.467),
        "immerse_pressed_tip": ([0.59, -0.317, 1.073], [0.256, -0.267, 0.946], 1.08),
        "release_plunger_in_liquid": ([0.346, -0.371, 0.855], [0.257, -0.27, 0.805], 0.609),
        "position_over_glass": ([0.865, -0.64, 1.316], [0.4, -0.18, 1.018], 0.866),
        "dispense_first_stop": ([0.808, -0.36, 1.236], [0.5, -0.12, 1.039], 0.888),
        "dispense_blowout": ([0.806, -0.29, 1.056], [0.515, -0.11, 0.872], 0.44),
        "clear_dispense_area": ([0.865, -0.64, 1.316], [0.4, -0.18, 1.018], 0.866),
    }
)
