"""Instruction text for Skydive, built from the task's part list and the views on the page."""
from __future__ import annotations

from .parts import PART_BY_NAME

UPRIGHT_LABEL = "car stood up (left side up)"

VIEW_NOTES_EN = {
    "scene": "SCENE is the main camera, above and behind the robot's right shoulder. Forward = away from "
             "the robot's base; Left/Right = the robot's own left and right (wheel rack on the left, parts "
             "tray on the right).",
    "wrist": "WRIST is a camera on the front of the gripper looking down at the fingers: both fingertips "
             "and anything held are in the lower middle. Image up = forward, image left = left (gripper "
             "not rotated).",
    "side": "SIDE looks at the car from its front-left corner, low down; use it to judge heights and "
            "whether a wheel is pushed onto its shaft.",
    "top": "TOP looks straight down on the car and the parts: image up = forward, image left = left.",
}
VIEW_NOTES_ZH = {
    "scene": "SCENE 是主相机，在机械臂右肩的后上方。Forward 是远离机械臂底座；Left/Right 是机械臂自己的左右"
             "（轮子架在左边，零件盘在右边）。",
    "wrist": "WRIST 是装在夹爪前面的相机，往下看着手指：两根指尖和夹着的东西在画面中下部。夹爪没转动时，画面上方是 forward，画面左边是 left。",
    "side": "SIDE 从小车左前方低处看过去，用来判断高度，以及轮子有没有推到轴上。",
    "top": "TOP 从正上方俯视小车和零件：画面上方是 forward，画面左边是 left。",
}
SIDE_NOTE_FLIP_EN = ("CLOSE-UP looks from in front of the car at its front-left motor shaft, as it is once the car "
                     "stands up: use it to line the wheel up over the shaft and to see whether the wheel sits down "
                     "on the yellow motor.")
SIDE_NOTE_FLIP_ZH = "CLOSE-UP 从车头前方看小车立起来之后的左前电机轴：用它把轮子对准轴，并确认轮子有没有落到黄色电机上。"
ZH_LABELS = {"front-left wheel": "左前轮", "front-right wheel": "右前轮", "rear-left wheel": "左后轮",
             "rear-right wheel": "右后轮", "battery pack": "电池盒", "controller board": "控制板",
             "ultrasonic sensor": "超声波传感器"}


def goal_text(parts: list[str], lang: str = "en", setup: str = "flat") -> str:
    names = [PART_BY_NAME[p].label for p in parts]
    if setup == "upright":
        if lang == "zh":
            return ("小车已经侧立在支架上（左侧朝上）。用机械臂装上：" + "、".join(ZH_LABELS[n] for n in names)
                    + "。装好后点 DONE。")
        return ("The car already stands on its side in a holder (left side up). Use the robot arm to install: "
                + ", ".join(names) + ". Click DONE when it is installed.")
    if setup == "flip":
        if lang == "zh":
            return ("第一步，用翻转工装把小车侧着立起来（左侧朝上）；第二步，装上：" + "、".join(ZH_LABELS[n] for n in names)
                    + "。两步都完成后点 DONE。")
        return ("First stand the car up on its side with the turnover fixture (left side up), then install: "
                + ", ".join(names) + ". Click DONE when both steps are done.")
    if lang == "zh":
        return ("用机械臂把零件装到架子上的小车底盘上：" + "、".join(ZH_LABELS[n] for n in names) +
                "。全部装好后点 DONE。")
    return ("Use the robot arm to install these parts on the car chassis sitting on the stand: "
            + ", ".join(names) + ". Click DONE when everything is installed.")


def skydive_prompt(parts: list[str], views: list[str], lang: str = "en", setup: str = "flat") -> str:
    kinds = {PART_BY_NAME[p].kind for p in parts}
    flip = setup == "flip"
    if setup == "upright":
        return _upright_prompt_zh(parts, views) if lang == "zh" else _upright_prompt_en(parts, views)
    if lang == "zh":
        lines = ["屏幕上有一个标题为 “Robot Arm Car Assembly” 的浏览器页面，里面是一台 Franka 机械臂和一个小车套件的仿真。"
                 "只能用这个页面上的按钮（或页面列出的键盘快捷键）控制机械臂；不要使用其他应用，不要修改网页或网址。",
                 "", "任务：" + goal_text(parts, "zh", setup), "", "页面说明："]
        lines += ["- " + (FLIP_VIEW_SHORT_ZH[v] if flip and v in ("side", "top") else VIEW_NOTES_ZH[v]) for v in views]
        if flip:
            lines.append("- 第一步，把车立起来：小车顶面朝上，躺在一个蓝色托架上，托架绕小车右侧旁边的铰链转动。"
                         "铰链上竖着一根顶上带圆球的橙色拨杆，就在小车右边。先闭合夹爪，把指尖移到拨杆左边、圆球稍下方"
                         "（太低的话手会碰到圆球，显示 BLOCKED），然后一小步一小步把拨杆往右推。推过大约 20° 后弹簧会接手："
                         "小车翻到右侧并自动锁住，左侧朝上，拨杆平躺到桌上，清单里的 “car stood up” 会打勾。"
                         "翻转时把夹爪往上移开。立起来后，小车左侧的两根白色电机轴笔直朝上；离机械臂远的那根是左前轴。")
            lines.append("- 第二步，装轮子：轮子平躺在左边一根灰色短柱上。张开夹爪，从轮子中心正上方下去，"
                         "让两根手指夹在轮胎相对的两侧，然后闭合。把轮子抬到比小车高很多的位置"
                         "（轴的顶端离桌面约 175 mm），移到左前轴正上方，再往下放，直到轮子落在黄色电机上。"
                         "在那里张开夹爪，轮子就会卡住。电机上的红线和红圈标出了轴心。车立起来之前轮子装不上。"
                         "如果轮子掉到桌面上（没对准就松开、或从夹爪里滑落），本轮立即判为失败。")
        elif "wheel" in kinds:
            lines.append("- 轮子竖着插在左边的轮架上。从上方夹住轮子靠近顶部的两个侧面（指尖在轮毂上方），"
                         "这样推上轴时手指不会撞到底板。抬起来，移到底盘侧面对准黄色电机伸出的白色轴，"
                         "再水平推上去；对准后松开夹爪，轮子就会卡住。"
                         "如果轮子掉到桌面上（没对准就松开、或从夹爪里滑落），本轮立即判为失败。")
        if kinds & {"battery", "controller", "sensor"}:
            lines.append("- 电池盒、控制板、超声波传感器在右边的托盘里。底盘顶板上画了白色框，表示它们各自的位置和朝向"
                         "（箭头指向车头）。放进框里、朝向对齐，然后松开夹爪就会固定。")
        lines += ["- 每次点击都只让夹爪移动一小步，然后停下。状态显示 IDLE 后再看结果。"
                  "日志里的 BLOCKED 表示撞到了东西，OUT OF REACH 表示够不到。",
                  "- 右侧清单会显示哪些零件已经装好。",
                  "- STOP 取消当前动作。全部装好后只点一次 DONE（需要再点一次确认），本轮到此结束。"]
        text = "\n".join(lines)
        return text.replace("（轮子架在左边，零件盘在右边）", "（放轮子的短柱在左边）") if flip else text

    if flip:
        return _flip_prompt_en(parts, views)
    lines = ['A browser page titled "Robot Arm Car Assembly" shows a simulated Franka robot arm next to a '
             "small-car kit. Control the arm only with the buttons on that page (or the keyboard shortcuts "
             "it lists). Do not use other apps, and do not edit the page or its URL.",
             "", "Task: " + goal_text(parts, "en", setup), "", "How the page works:"]
    lines += ["- " + (SIDE_NOTE_FLIP_EN if flip and v == "side" else VIEW_NOTES_EN[v]) for v in views]
    if flip:
        lines.append("- Step 1, stand the car up: the car lies top-up in a blue cradle that turns on a hinge along "
                     "the car's right side. An orange lever with a round knob on top stands straight up from that "
                     "hinge, just to the right of the car. Close the gripper, bring the fingertips just to the left "
                     "of the lever, a little below the knob (too low and the hand hits the knob: BLOCKED), and push "
                     "the lever to the right in small steps. After about 20 degrees a spring takes over: the car tips "
                     "over onto its right side and locks there with its left side facing up, the lever ends up lying "
                     "on the bench, and the checklist marks \"car stood up\". Move the gripper up while it swings. "
                     "The two white motor shafts on the car's left side then point straight up; the front-left one "
                     "is the one farther from the robot.")
        lines.append("- Step 2, the wheel: it lies flat on a short grey post on the left. Open the gripper, come "
                     "down over the middle of the wheel and close the fingers on opposite sides of the tyre. Lift "
                     "it well above the car (the shaft tips are about 175 mm above the bench), move it straight "
                     "over the front-left shaft, and lower it until the wheel rests on the yellow motor. Open the "
                     "gripper there and the wheel clicks in. A wheel only clicks in once the car stands up. If the "
                     "wheel falls onto the bench (released before it is lined up, or slipping out of the fingers), "
                     "the episode ends at once as a failure.")
    elif "wheel" in kinds:
        lines.append("- The wheels stand upright in the wheel rack on the left. Grip a wheel from above by its "
                     "two flat sides near the top (fingertips above the hub), so the fingers stay clear of the "
                     "chassis plate when you push it on. Lift it, line it up with the white shaft sticking out of a "
                     "yellow motor on the side of the chassis, and push it straight on. Open the gripper when "
                     "it is lined up and the wheel clicks into place. If a wheel falls onto the bench "
                     "(released before it is lined up, or slipping out of the fingers), the episode ends "
                     "at once as a failure.")
    if kinds & {"battery", "controller", "sensor"}:
        lines.append("- The battery pack, controller board and ultrasonic sensor are in the tray on the right. "
                     "White outlines on the chassis top show where each one goes and which way it faces "
                     "(the arrow points to the front of the car). Put it inside its outline, turned to match, "
                     "and open the gripper; it locks in place.")
    lines += ["- Each click moves the gripper one small step, then it stops. Wait for IDLE before judging "
              "the result. BLOCKED in the log means it hit something; OUT OF REACH means the arm cannot "
              "go there.",
              "- The checklist shows which parts are installed.",
              "- STOP cancels the current move. Click DONE once, when everything is installed (it asks you "
              "to click again to confirm). The episode ends there."]
    text = "\n".join(lines)
    if flip:
        text = text.replace("(wheel rack on the left, parts tray on the right)", "(wheel posts on the left)").replace(
            "The checklist shows which parts are installed.", "The checklist shows which steps are done.")
    return text


FLIP_VIEW_SHORT_EN = {"scene": "SCENE (above the robot's right shoulder)",
                      "wrist": "WRIST (on the gripper, looking down at the fingers and what they hold)",
                      "side": "CLOSE-UP FRONT (level with the front-left motor once the car is up, from in front of "
                              "the car; image right = the robot's left: shows left/right misalignment and whether "
                              "the wheel sits on the motor)",
                      "top": "CLOSE-UP LEFT (the same motor from the robot's left; image left = forward: shows "
                             "forward/back misalignment)"}


def _flip_prompt_en(parts: list[str], views: list[str]) -> str:
    """The flip task's prompt, kept short: the Skydive service refuses a prompt over 2048 characters
    ("Invalid value for session.input[0].content[0].text"), and the supervisor adds a ~90-character
    note on every reconnection."""
    lines = ['A browser page titled "Robot Arm Car Assembly" shows a simulated Franka robot arm next to a '
             "small-car kit. Control the arm only with the buttons on that page (or the keyboard shortcuts "
             "it lists). Do not use other apps, and do not edit the page or its URL.",
             "", "Task: " + goal_text(parts, "en", "flip"), "",
             "- Views: " + ", ".join(FLIP_VIEW_SHORT_EN[v].split(": shows")[0] + (")" if ": shows" in FLIP_VIEW_SHORT_EN[v] else "") for v in views) + ". Forward = away from the robot; "
             "Left/Right = the robot's own left and right.",
             "- Step 1: the car lies flat in a blue cradle hinged along its right side. An orange lever with a "
             "knob stands up on that hinge, right of the car. With the gripper closed, put the fingertips just "
             "left of the lever, a bit below the knob, and push right in small steps. Past about 20 degrees a "
             "spring swings the car onto its right side and locks it (checklist: \"car stood up\"); lift the "
             "gripper while it swings. The car's two left motor shafts then point up; the front-left one is the "
             "one farther from the robot.",
             "- Step 2: the wheel lies flat on a grey post on the left. Open the gripper, come down over the "
             "wheel and close on opposite sides of the tyre. Lift it well above the car (shaft tips are about "
             "175 mm above the bench), move it over the front-left shaft, lower it until it rests on the yellow "
             "motor (red marks show the shaft's centre), and open the gripper: it clicks in. If the wheel falls "
             "onto the bench, the episode fails at once.",
             "- Each click moves one small step; wait for IDLE. BLOCKED = hit something; OUT OF REACH = cannot "
             "go there. STOP cancels a move. Click DONE once when both steps are done (click again to confirm); "
             "the episode ends there."]
    return "\n".join(lines)


WHEEL_FROM_ABOVE_EN = ("the wheel lies flat on a grey post on the left. Open the gripper, come down over the "
                       "wheel and close on opposite sides of the tyre. Lift it well above the car (shaft tips are "
                       "about 175 mm above the bench), move it over the front-left shaft, lower it until it rests "
                       "on the yellow motor, and open the gripper: it clicks in. If the wheel falls onto the "
                       "bench, the episode fails at once.")
STEPS_EN = ("- Each click moves one small step; wait for IDLE. BLOCKED = hit something; OUT OF REACH = cannot "
            "go there. STOP cancels a move. Click DONE once when it is installed (click again to confirm); "
            "the episode ends there.")


def _upright_prompt_en(parts: list[str], views: list[str]) -> str:
    """Setup "upright": the car is already on its side, only the wheel goes on. Short, like the flip prompt."""
    lines = ['A browser page titled "Robot Arm Car Assembly" shows a simulated Franka robot arm next to a '
             "small-car kit. Control the arm only with the buttons on that page (or the keyboard shortcuts "
             "it lists). Do not use other apps, and do not edit the page or its URL.",
             "", "Task: " + goal_text(parts, "en", "upright"), "",
             "- Views: " + ", ".join(FLIP_VIEW_SHORT_EN[v].replace(" once the car is up", "") for v in views)
             + ". Forward = away from the robot; Left/Right = the robot's own left and right.",
             "- The car's two left motor shafts point straight up; the front-left one is the one farther from "
             "the robot. Red lines on the motor's faces and a red ring round the shaft mark the shaft's centre: "
             "in both close-ups, line the middle of the wheel up with the red line before lowering it.",
             "- T" + WHEEL_FROM_ABOVE_EN[1:],
             STEPS_EN]
    return "\n".join(lines)


FLIP_VIEW_SHORT_ZH = {"scene": "SCENE（机械臂右肩后上方）", "wrist": "WRIST（夹爪上往下看着手指和夹着的东西）",
                      "side": "CLOSE-UP FRONT（和左前电机一样高，从车头前方看，画面右边是机械臂的左边：看左右有没有对准、"
                              "轮子有没有落到电机上）",
                      "top": "CLOSE-UP LEFT（从机械臂左侧平视同一个电机，画面左边是 forward：看前后有没有对准）"}


def _upright_prompt_zh(parts: list[str], views: list[str]) -> str:
    lines = ["屏幕上有一个标题为 “Robot Arm Car Assembly” 的浏览器页面，里面是一台 Franka 机械臂和一个小车套件的仿真。"
             "只能用这个页面上的按钮（或页面列出的键盘快捷键）控制机械臂；不要使用其他应用，不要修改网页或网址。",
             "", "任务：" + goal_text(parts, "zh", "upright"), "",
             "- 画面：" + "、".join(FLIP_VIEW_SHORT_ZH[v] for v in views) + "。Forward 是远离机械臂；Left/Right 是机械臂自己的左右。",
             "- 小车左侧的两根白色电机轴笔直朝上；离机械臂远的那根是左前轴。电机侧面的红线和轴根部的红圈标出了轴心："
             "往下放之前，在两个特写画面里都让轮子的正中对准红线。",
             "- 轮子平躺在左边一根灰色短柱上。张开夹爪，从轮子正上方下去，让两根手指夹在轮胎相对的两侧，然后闭合。"
             "把轮子抬到比小车高很多的位置（轴的顶端离桌面约 175 mm），移到左前轴正上方，再往下放，直到轮子落在黄色电机上。"
             "在那里张开夹爪，轮子就会卡住。如果轮子掉到桌面上，本轮立即判为失败。",
             "- 每次点击只移动一小步，状态显示 IDLE 后再看结果。BLOCKED 表示撞到东西，OUT OF REACH 表示够不到。"
             "STOP 取消当前动作。装好后点一次 DONE（需要再点一次确认），本轮到此结束。"]
    return "\n".join(lines)
