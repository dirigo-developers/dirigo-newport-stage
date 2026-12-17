import re
from dataclasses import dataclass
from math import isfinite
from threading import Lock
from time import monotonic, sleep

import serial
from dirigo import units
from dirigo.hw_interfaces.scanner import ObjectiveZScanner
from dirigo.hw_interfaces.stage import StageInfo

_NOT_REFERENCED = {0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x11}
_HOMING = {0x1E, 0x1F}
_READY = {0x32, 0x33, 0x34, 0x35}
_DISABLED = {0x3C, 0x3D, 0x3E}
_JOGGING = {0x46, 0x47}
_MOVING = 0x28
_BUSY = _HOMING | _JOGGING | {_MOVING}
_REFERENCED = _READY | _DISABLED | _JOGGING | {_MOVING}
_STATES = _NOT_REFERENCED | _HOMING | _REFERENCED | {0x10, 0x14}
_FAULTS = (
    "negative end of run",
    "positive end of run",
    "peak current limit",
    "RMS current limit",
    "short circuit detection",
    "following error",
    "homing timeout",
    "wrong ESP stage",
    "DC voltage too low",
    "80 W output power exceeded",
)


class _SMC100Connection:
    """Own the port and serialize commands, replies and command-error checks."""

    COMMAND_INTERVAL = 0.02

    def __init__(self, port: str, address: int, timeout: float) -> None:
        if type(address) is not int or not 1 <= address <= 31:
            raise ValueError("SMC100 controller address must be an integer from 1 to 31")
        self.address = address
        self.lock = Lock()
        self._desynchronized = False
        self._port = serial.Serial(
            port=port,
            baudrate=57600,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            xonxoff=True,
            timeout=timeout,
            write_timeout=timeout,
        )

    def _write(self, command: str) -> None:
        request = f"{self.address}{command}\r\n".encode("ascii")
        try:
            if self._port.write(request) != len(request):
                raise serial.SerialTimeoutException("short write")
        except serial.SerialException as exc:
            self._desynchronized = True
            raise ConnectionError(f"SMC100 write failed for {request!r}") from exc

    def _exchange(self, command: str) -> str:
        self._write(command)
        prefix = f"{self.address}{command.removesuffix('?')}".encode("ascii")
        try:
            reply = self._port.read_until(b"\r\n", size=512)
        except serial.SerialException as exc:
            self._desynchronized = True
            raise ConnectionError(f"SMC100 read failed for {command}") from exc
        if not (reply.endswith(b"\r\n") and reply.startswith(prefix) and reply.isascii()):
            self._desynchronized = True
            raise ConnectionError(
                f"Expected a reply to {command} from axis {self.address}, got {reply!r}"
            )
        return reply[len(prefix):-2].decode("ascii").strip()

    def _check_link(self) -> None:
        if self._desynchronized:
            raise ConnectionError("SMC100 serial synchronization was lost. Reopen the scanner.")

    def query(self, command: str) -> str:
        with self.lock:
            self._check_link()
            return self._exchange(command)

    def number(self, command: str) -> float:
        payload = self.query(command)
        try:
            value = float(payload)
        except ValueError as exc:
            raise ConnectionError(
                f"Invalid SMC100 numeric reply to {command}: {payload!r}"
            ) from exc
        if not isfinite(value):
            raise ConnectionError(f"Nonfinite SMC100 numeric reply to {command}: {payload!r}")
        return value

    def command(self, command: str) -> None:
        with self.lock:
            self._check_link()
            self._write(command)
            # Give a write-only command time to execute before checking TE.
            sleep(self.COMMAND_INTERVAL)
            error = self._exchange("TE")
            if error != "@":
                if re.fullmatch(r"[A-Z]", error) is None:
                    self._desynchronized = True
                    raise ConnectionError(f"Invalid SMC100 TE reply: {error!r}")
                raise RuntimeError(f"SMC100 axis {self.address} rejected {command} (TE {error})")

    def stop(self) -> None:
        with self.lock:
            if self._desynchronized:
                self._write("ST")
                raise ConnectionError("Sent SMC100 stop without serial confirmation")
            self.command("ST")

    def close(self) -> None:
        with self.lock:
            self._port.close()


@dataclass
class _Motion:
    deadline: float
    target_mm: float | None = None  # None represents an origin search.
    idle_since: float | None = None
    done: bool = False
    error: Exception | None = None


def _positive_time(value: str | float, name: str) -> float:
    seconds = float(units.Time(value))
    if not isfinite(seconds) or seconds <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return seconds


def _decimal(value: float) -> str:
    """Format a number in controller units using a fixed decimal point."""
    return f"{value:.12f}".rstrip("0").rstrip(".")


class SMC100ObjectiveZScanner(ObjectiveZScanner):
    """Use a commissioned MFA-CC and its controller's millimeter coordinate scale."""

    POLL_INTERVAL = 0.05
    SETTLE_GRACE = 0.15

    def __init__(
        self,
        port: str,
        address: int = 1,
        *,
        axis: str = "z",
        position_limits: dict[str, str] | None = None,
        io_timeout: str | float = "1 s",
        move_timeout: str | float = "30 s",
        home_timeout: str | float = "60 s",
        position_tolerance: str = "0.1 um",
        **kwargs,
    ) -> None:
        super().__init__(axis=axis, **kwargs)
        self._focus_limits = None
        if position_limits is not None:
            self._validate_limits_dict(position_limits)
            focus_limits = units.PositionRange(position_limits["min"], position_limits["max"])
            if not isfinite(focus_limits.min) or not isfinite(focus_limits.max):
                raise ValueError("Position limits must be finite")
            self._focus_limits = focus_limits

        self._move_timeout = _positive_time(move_timeout, "move_timeout")
        self._home_timeout = _positive_time(home_timeout, "home_timeout")
        self._position_tolerance_mm = 1000 * float(units.Position(position_tolerance))
        if not isfinite(self._position_tolerance_mm) or self._position_tolerance_mm <= 0:
            raise ValueError("position_tolerance must be finite and positive")

        self._encoder_increment_mm: float | None = None
        self._motion: _Motion | None = None
        timeout = _positive_time(io_timeout, "io_timeout")
        self._controller = _SMC100Connection(port, address, timeout)
        try:
            self._state(allow_end_of_run=True)
            self.firmware_revision = self._controller.query("VE")
            if self.firmware_revision.startswith("SMC_PP"):
                raise RuntimeError("The MFA-CC requires an SMC100CC, a DC servo controller")
            self.stage_identifier = self._controller.query("ID?")
            stage_reference = self._controller.query("ZX?")
            if (
                stage_reference.upper() not in {"MFA-CC", "UNKNOWN"}
                or self.stage_identifier.partition("_")[0].upper() != "MFA-CC"
            ):
                raise RuntimeError(
                    f"Expected a controller configured for an MFA-CC. "
                    f"Controller reports ID {self.stage_identifier!r}, ZX {stage_reference!r}."
                )
        except BaseException:
            self._controller.close()
            raise

    @property
    def device_info(self) -> StageInfo:
        return StageInfo(manufacturer="Newport", model="MFA-CC")

    def _state(self, *, allow_end_of_run: bool = False) -> int:
        status = self._controller.query("TS")
        if re.fullmatch(r"[0-9A-Fa-f]{6}", status) is None:
            raise ConnectionError(f"Invalid SMC100 status reply: {status!r}")
        faults = int(status[:4], 16)
        state = int(status[4:], 16)
        if allow_end_of_run and state in (_NOT_REFERENCED | _HOMING):
            faults &= ~0x0003
        if faults or state == 0x10:
            names = [name for bit, name in enumerate(_FAULTS) if faults & (1 << bit)]
            description = ", ".join(names) or "ESP stage error or unknown fault"
            raise RuntimeError(f"SMC100 status {status}: {description}")
        if state not in _STATES:
            raise RuntimeError(f"Unknown SMC100 controller state {state:02X}")
        return state

    @property
    def moving(self) -> bool:
        with self._controller.lock:
            motion = self._motion
            if motion is not None and not motion.done:
                return not self._poll_motion(motion)
            return self._state(allow_end_of_run=True) in _BUSY

    @property
    def homed(self) -> bool:
        with self._controller.lock:
            try:
                return self._state(allow_end_of_run=True) in _REFERENCED
            except (RuntimeError, ConnectionError) as exc:
                motion = self._motion
                if motion is not None and not motion.done:
                    self._fail_motion(motion, exc)
                raise

    def _get_device_position(self) -> units.Position:
        return units.Position(self._controller.number("TP") / 1000)

    def _get_device_position_limits(self) -> units.PositionRange:
        with self._controller.lock:
            lo = units.Position(self._controller.number("SL?") / 1000)
            hi = units.Position(self._controller.number("SR?") / 1000)
        if self._focus_limits is not None:
            focus_lo, focus_hi = sorted((
                self._dirigo_to_device(self._focus_limits.min),
                self._dirigo_to_device(self._focus_limits.max),
            ))
            lo = max(lo, focus_lo)
            hi = min(hi, focus_hi)
        return units.PositionRange(lo, hi)

    @property
    def position_limits(self) -> units.PositionRange:
        limits = self._get_device_position_limits()
        lo, hi = sorted((self._device_to_dirigo(limits.min), self._device_to_dirigo(limits.max)))
        return units.PositionRange(lo, hi)

    def move_to(self, position: units.Position, blocking: bool = False) -> None:
        if not isinstance(position, units.Position):
            raise TypeError("move_to requires a units.Position")
        if not isfinite(position):
            raise ValueError("Move position must be finite")
        super().move_to(position, blocking)

    def _move_to_device(self, position: units.Position, blocking: bool) -> None:
        with self._controller.lock:
            self._check_previous_motion()
            state = self._state()
            if state not in _READY:
                raise RuntimeError(f"SMC100 must be referenced and ready (state {state:02X})")
            limits = self._get_device_position_limits()
            if not limits.min <= position <= limits.max:
                raise ValueError(f"Device target {position} is outside the permitted range {limits}")
            if self._encoder_increment_mm is None:
                increment = self._controller.number("SU?")
                if increment <= 0:
                    raise RuntimeError(f"Invalid SMC100 encoder increment: {increment}")
                self._encoder_increment_mm = increment
            target_mm = 1000 * float(position)
            motion = self._start_motion(f"PA{_decimal(target_mm)}", self._move_timeout, target_mm)
        if blocking:
            self._wait(motion)

    def _move_velocity_device(self, velocity: units.Velocity) -> None:
        raise NotImplementedError("The SMC100CC does not provide continuous velocity moves")

    def home(self, blocking: bool = False) -> None:
        """Run the configured origin search when the controller is unreferenced."""
        with self._controller.lock:
            self._check_previous_motion()
            state = self._state(allow_end_of_run=True)
            if state in (_READY | _DISABLED):
                self._motion = None
                return
            if state not in _NOT_REFERENCED:
                raise RuntimeError(f"SMC100 cannot home from state {state:02X}")
            motion = self._start_motion("OR", self._home_timeout)
        if blocking:
            self._wait(motion)

    def _start_motion(
        self, command: str, timeout: float, target_mm: float | None = None
    ) -> _Motion:
        motion = _Motion(deadline=monotonic() + timeout, target_mm=target_mm)
        try:
            self._controller.command(command)
        except ConnectionError as exc:
            self._try_stop(exc)
            raise
        self._motion = motion
        return motion

    def _try_stop(self, original_error: Exception) -> None:
        try:
            self._controller.stop()
        except (RuntimeError, ConnectionError) as stop_error:
            original_error.add_note(f"SMC100 stop could not be confirmed: {stop_error}")

    def _fail_motion(self, motion: _Motion, error: Exception) -> None:
        motion.error = error
        motion.done = True
        self._try_stop(error)

    def _check_previous_motion(self) -> None:
        motion = self._motion
        if motion is not None and not motion.done and not self._poll_motion(motion):
            raise RuntimeError("An SMC100 motion is already in progress")

    def _poll_motion(self, motion: _Motion) -> bool:
        if motion.done:
            if motion.error is not None:
                raise motion.error
            return True

        try:
            if self._motion_finished(motion):
                motion.done = True
                return True
            if monotonic() >= motion.deadline:
                raise TimeoutError("Timed out waiting for SMC100 motion")
        except (RuntimeError, ConnectionError, TimeoutError) as exc:
            self._fail_motion(motion, exc)
            raise
        return False

    def _motion_finished(self, motion: _Motion) -> bool:
        target_mm = motion.target_mm
        state = self._state(allow_end_of_run=target_mm is None)
        if state in _BUSY:
            motion.idle_since = None
            return False

        if target_mm is None:
            if state == 0x32:
                return True
        elif state in _READY:
            actual_mm = self._controller.number("TP")
            tolerance_mm = max(self._position_tolerance_mm, self._encoder_increment_mm or 0)
            if abs(actual_mm - target_mm) <= tolerance_mm:
                return True

        # The first status read after a write can precede the motion state transition.
        now = monotonic()
        if motion.idle_since is None:
            motion.idle_since = now
        if now - motion.idle_since >= self.SETTLE_GRACE:
            raise RuntimeError(f"SMC100 stopped before completing the motion (state {state:02X})")
        return False

    def _wait(self, motion: _Motion) -> None:
        while True:
            with self._controller.lock:
                if self._poll_motion(motion):
                    return
            sleep(self.POLL_INTERVAL)

    def wait_until_move_finished(self) -> None:
        """Wait for the current motion and report any failure to reach the target."""
        with self._controller.lock:
            motion = self._motion
        if motion is not None:
            self._wait(motion)
            return
        deadline = monotonic() + max(self._move_timeout, self._home_timeout)
        while self.moving:
            if monotonic() >= deadline:
                raise TimeoutError("Timed out waiting for SMC100 motion")
            sleep(self.POLL_INTERVAL)

    def stop(self) -> None:
        """Request an addressed decelerating stop from the controller."""
        with self._controller.lock:
            motion = self._motion
            try:
                self._controller.stop()
            except (RuntimeError, ConnectionError) as exc:
                if motion is not None and not motion.done:
                    motion.done = True
                    motion.error = exc
                raise
            if motion is not None and not motion.done:
                motion.done = True
                motion.error = InterruptedError("SMC100 motion was stopped")

    def close(self) -> None:
        """Stop any outstanding plugin motion and release the serial port."""
        with self._controller.lock:
            try:
                if self._motion is not None and not self._motion.done:
                    self.stop()
            finally:
                self._controller.close()

    def _set_working_parameter(self, command: str, value: float) -> None:
        value_in_mm = 1000 * float(value)
        if not 1e-6 < value_in_mm < 1e12:
            raise ValueError("Motion parameter must be between 1e-6 and 1e12 in controller units")
        with self._controller.lock:
            self._check_previous_motion()
            state = self._state()
            if state not in (_READY | _DISABLED):
                raise RuntimeError(f"SMC100 cannot change working {command} in state {state:02X}")
            self._controller.command(f"{command}{_decimal(value_in_mm)}")

    @property
    def max_velocity(self) -> units.Velocity:
        return units.Velocity(self._controller.number("VA?") / 1000)

    @max_velocity.setter
    def max_velocity(self, value: units.Velocity) -> None:
        if not isinstance(value, units.Velocity):
            raise TypeError("max_velocity requires a units.Velocity")
        self._set_working_parameter("VA", value)

    @property
    def acceleration(self) -> units.Acceleration:
        return units.Acceleration(self._controller.number("AC?") / 1000)

    @acceleration.setter
    def acceleration(self, value: units.Acceleration) -> None:
        if not isinstance(value, units.Acceleration):
            raise TypeError("acceleration requires a units.Acceleration")
        self._set_working_parameter("AC", value)
