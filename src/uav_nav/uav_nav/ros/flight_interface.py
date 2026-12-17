"""Асинхронні виклики сервісів ArduPilot (режим, arm, зліт, перевірка готовності)."""
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from std_srvs.srv import Trigger

from . import topics


class PendingCall:
    """Незавершений виклик сервісу; результат читається після done."""

    def __init__(self, future, description):
        self._future = future
        self.description = description

    @property
    def done(self):
        return self._future.done()

    def result(self):
        """Повертає (відповідь, помилка). Помилка - текст або None."""
        try:
            return self._future.result(), None
        except Exception as error:  # noqa: BLE001 - будь-яка помилка сервісу
            return None, f"{self.description}: {error}"


class FlightInterface:
    """Клієнти сервісів ArduPilot та стан польотного контролера."""

    def __init__(self, node):
        self.node = node
        self.status = None
        node.create_subscription(Status, topics.AP_STATUS, self._on_status, 10)
        self._prearm = node.create_client(Trigger, topics.SRV_PREARM)
        self._mode = node.create_client(ModeSwitch, topics.SRV_MODE)
        self._arm = node.create_client(ArmMotors, topics.SRV_ARM)
        self._takeoff = node.create_client(Takeoff, topics.SRV_TAKEOFF)

    def _on_status(self, msg):
        self.status = msg

    @property
    def armed(self):
        return None if self.status is None else bool(self.status.armed)

    def services_ready(self):
        return all(c.service_is_ready()
                   for c in (self._prearm, self._mode, self._arm, self._takeoff))

    def prearm_check(self):
        return PendingCall(self._prearm.call_async(Trigger.Request()),
                           "перевірка prearm")

    def switch_mode(self, mode):
        request = ModeSwitch.Request()
        request.mode = int(mode)
        return PendingCall(self._mode.call_async(request), f"режим {mode}")

    def arm(self, value=True):
        request = ArmMotors.Request()
        request.arm = bool(value)
        return PendingCall(self._arm.call_async(request), "arm")

    def takeoff(self, altitude):
        request = Takeoff.Request()
        request.alt = float(altitude)
        return PendingCall(self._takeoff.call_async(request), "зліт")
