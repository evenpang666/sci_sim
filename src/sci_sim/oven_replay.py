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

RACK_ACTIONS = {
    "load_carrier": "从竖槽中夹取玻片，插入圆架",
    "load_beaker": "夹提杆，将整架放入去离子水中",
    "load_cleaner": "抓住杯壁，把整杯放入超声槽网篮",
    "return_beaker": "取回装有玻片架的整只烧杯",
    "remove_rack": "从台面上的烧杯取出整架",
    "clear_wash": "撤离清洗区",
    "stage_rack": "整架转到烘箱前",
    "dry_substrate": "带片圆架在烘箱内保温",
    "load_dryer": "带片圆架放在下层固定搁架",
    "unload_dryer": "从烘箱取出整架",
    "park_dryer": "关闭空烘箱",
    "return_dry_rack": "放下整架，换臂搬运",
    "present_dry_rack": "将整架送至单片取出位",
    "retrieve_carrier": "从干架取片，转平后放在交接盘",
    "open_uv": "夹住把手打开紫外臭氧仪",
    "load_uv": "把干燥玻片放在样品台上",
    "close_uv": "合上臭氧仪上盖",
    "uv_power_on": "拨动机背电源开关",
    "uv_time": "按 TIME 选择 15 分钟档",
    "uv_start": "按 START/STOP 启动处理",
    "uv_expose": "闭盖处理计时",
    "uv_wait": "停止照射后继续闭盖等待",
    "uv_power_off": "关闭机背电源开关",
    "reopen_uv": "断电后打开上盖",
    "handover": "从样品台取出处理后的玻片并交接",
    "park_uv": "合上空的臭氧仪",
}


def rack_view(task, op, fallback):
    """Views in station coordinates used by the two budget renderers."""
    eye, target, fov = fallback
    if task == "slide_cleaning":
        if op in (
            "open_dryer",
            "load_dryer",
            "close_dryer",
            "dry_substrate",
            "reopen_dryer",
            "unload_dryer",
            "park_dryer",
            "return_dry_rack",
            "stage_rack",
        ):
            eye, target, fov = [-0.71, -0.84, 1.51], [-0.31, -0.108, 0.966], 0.93
        elif op in ("load_carrier", "retrieve_carrier", "clear_cassette"):
            eye, target, fov = [0.77, -0.80, 1.27], [0.59, -0.30, 0.862], 0.84
        else:
            eye, target, fov = [0.32, -0.79, 1.587], [0.248, -0.173, 0.882], 0.80
    if task == "spin_coating" and (op in RACK_ACTIONS or op == "ready"):
        eye, target, fov = [-0.056, -0.889, 1.431], [-0.281, -0.215, 0.926], 0.96
        if op in ("uv_power_on", "uv_power_off"):
            eye, target, fov = [0.097, 0.268, 1.15], [-0.18, -0.080, 0.904], 0.70
    return eye, target, fov
