"""Назви тем та допоміжні функції обміну JSON-повідомленнями між вузлами."""
import json

from std_msgs.msg import String

GOAL = "/mission/goal"                    # менеджер -> планувальник, виконавець
PATH = "/mission/path"                    # планувальник -> виконавець (порожній = скасування)
PLANNER_EVENT = "/mission/planner_event"  # планувальник -> менеджер, логер
FOLLOWER_EVENT = "/mission/follower_event"  # виконавець -> менеджер, логер
REPLAN_REQUEST = "/mission/replan_request"  # виконавець -> планувальник
SAFETY_EVENT = "/mission/safety_event"    # safety -> менеджер, виконавець
STATUS = "/mission/status"                # менеджер -> усі

# Тема команд швидкості ArduPilot (DDS) та сервіси керування
CMD_VEL = "/ap/v1/cmd_vel"
AP_STATUS = "/ap/v1/status"
SRV_PREARM = "/ap/v1/prearm_check"
SRV_MODE = "/ap/v1/mode_switch"
SRV_ARM = "/ap/v1/arm_motors"
SRV_TAKEOFF = "/ap/v1/experimental/takeoff"

GUIDED_MODE = 4
LAND_MODE = 9


def to_msg(data: dict) -> String:
    msg = String()
    msg.data = json.dumps(data, ensure_ascii=False)
    return msg


def from_msg(msg: String) -> dict:
    try:
        value = json.loads(msg.data)
    except json.JSONDecodeError:
        return {}
    return value if isinstance(value, dict) else {}
