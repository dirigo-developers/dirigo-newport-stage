from threading import Lock
from time import sleep

import serial
from dirigo import units
from dirigo.hw_interfaces.scanner import ObjectiveZScanner
from dirigo.hw_interfaces.stage import StageInfo

_NOT_REFERENCED = {0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11}
_CONFIGURATION = {0x14}
_HOMING = {0x1E, 0x1F}
_MOVING = {0x28}
_READY = {0x32, 0x33, 0x34, 0x35}
_DISABLED = {0x3C, 0x3D, 0x3E}
_JOGGING = {0x46, 0x47}

_ERROR_CODES = {
    "A": "Unknown message code or floating point controller address.",
    "B": "Controller address not correct.",
    "C": "Parameter missing or out of range.",
    "D": "Execution not allowed.",
    "E": "home sequence already started.",
    "G": "Target position out of limits.",
    "H": "Execution not allowed in NOT REFERENCED state.",
    "I": "Execution not allowed in CONFIGURATION state.",
    "J": "Execution not allowed in DISABLE state.",
    "K": "Execution not allowed in READY state.",
    "L": "Execution not allowed in HOMING state.",
    "M": "Execution not allowed in MOVING state.",
}


class _Connection:

    def __init__(self, port: str, address: int, timeout: float) -> None:
        if type(address) is not int or not 1 <= address <= 31:
            raise ValueError("SMC100 controller address must be an integer from 1 to 31")
        self._address = address
        self._lock = Lock()
        self._port = serial.Serial(
            port=port,
            baudrate=57600,
            xonxoff=True,
            timeout=timeout,
            write_timeout=timeout,
        )
    
    def _write(self, command: str) -> None:
        request = f"{self._address}{command}\r\n".encode("ascii")
        self._port.write(request)

    def _exchange(self, command: str) -> str:
        self._write(command)
        prefix = f"{self._address}{command.removesuffix('?')}".encode("ascii")
        reply = self._port.read_until(b"\r\n", size=64)
        if not (reply.endswith(b"\r\n") and reply.startswith(prefix) and reply.isascii()):
            raise ConnectionError(
                f"Expected a reply to {command} from axis {self._address}, got {reply!r}"
            )
        return reply[len(prefix):-2].decode("ascii").strip()

    def query(self, command: str) -> str:
        with self._lock:
            return self._exchange(command)

    def command(self, command: str) -> None:
        with self._lock:
            self._write(command)
            sleep(0.001)
            error = self._exchange("TE")
            if error != "@":
                raise RuntimeError(
                    f"SMC100 axis {self._address} rejected {command} ({_ERROR_CODES[error]})"
                )

def _to_m(reply: str) -> float:
    """Converts millimeter return strings to meters float."""
    return float(reply) / 1000


class SMC100ObjectiveZActuator(ObjectiveZScanner):
    BLOCKING_POLL_INTERVAL = units.Time("5 ms")

    def __init__(
        self,
        port: str,
        address: int = 1,
        **kwargs,
    ) -> None:
        super().__init__( **kwargs)

        self._controller = _Connection(port, address, timeout=1.0)
        self._prev_velocity: units.Velocity | None = None

    @property
    def device_info(self) -> StageInfo:
        return StageInfo("Newport", "SMC100")

    def home(self, blocking: bool = False) -> None:
        self._controller.command("OR")

        if blocking:
            while True:
                sleep(float(self.BLOCKING_POLL_INTERVAL))
                status = self._controller.query("TS")
                state = int(status[4:], 16)
                if state not in _HOMING:
                    break

    @property
    def homed(self) -> bool:
        status = self._controller.query("TS")
        state = int(status[4:], 16)
        return state in (_MOVING | _READY | _DISABLED | _JOGGING)

    def _get_device_position_limits(self) -> units.PositionRange: 
        return units.PositionRange(
            min=_to_m(self._controller.query("SL?")), 
            max=_to_m(self._controller.query("SR?"))
        )

    def _get_device_position(self) -> units.Position: 
        return units.Position(_to_m(self._controller.query("TP")))

    def _move_to_device(self, position: units.Position, blocking: bool): 
        target_mm = 1000 * float(position)
        self._controller.command(f"PA{target_mm:.5f}")

        if blocking:
            while True:
                sleep(float(self.BLOCKING_POLL_INTERVAL))
                status = self._controller.query("TS")
                state = int(status[4:], 16)
                if state not in _MOVING:
                    break

    def _move_velocity_device(self, velocity: units.Velocity): 
        raise NotImplementedError("Move at constant velocity not supported on SMC100 device.")
    
    @property
    def moving(self) -> bool:
        status = self._controller.query("TS")
        state = int(status[4:], 16)
        return state in (_MOVING | _HOMING)

    def stop(self) -> None:
        self._controller.command("ST")
    
    @property
    def max_velocity(self) -> units.Velocity:
        return units.Velocity(_to_m(self._controller.query("VA?")))

    @max_velocity.setter
    def max_velocity(self, value: units.Velocity) -> None:
        if not isinstance(value, units.Velocity):
            raise TypeError("max_velocity requires a units.Velocity")
        target_mm_per_s = 1000 * float(value)
        self._controller.command(f"VA{target_mm_per_s:.5f}")

    @property
    def acceleration(self) -> units.Acceleration:
        return units.Acceleration(_to_m(self._controller.query("AC?")))

    @acceleration.setter
    def acceleration(self, value: units.Acceleration) -> None:
        if not isinstance(value, units.Acceleration):
            raise TypeError("max_velocity requires a units.Acceleration")
        target_mm_per_s2 = 1000 * float(value)
        self._controller.command(f"AC{target_mm_per_s2:.5f}")
