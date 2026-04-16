from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional, Tuple


def clamp(value: float, limits: Tuple[Optional[float], Optional[float]]) -> float:
    lower, upper = limits
    if lower is not None and value < lower:
        return lower
    if upper is not None and value > upper:
        return upper
    return value


@dataclass
class PID:
    kp: float
    ki: float
    kd: float

    setpoint: float = 0.0
    output_limits: Tuple[Optional[float], Optional[float]] = (None, None)
    integral_limits: Tuple[Optional[float], Optional[float]] = (None, None)

    derivative_on_measurement: bool = True
    integral: float = field(default=0.0, init=False)
    prev_error: Optional[float] = field(default=None, init=False)
    prev_measurement: Optional[float] = field(default=None, init=False)

    def reset(self) -> None:
        """Clear controller state."""
        self.integral = 0.0
        self.prev_error = None
        self.prev_measurement = None

    def update(self, measurement: float, dt: float, setpoint: Optional[float] = None) -> float:
        """
        Calculate PID output.

        Args:
            measurement: Current measured value.
            dt: Time step in seconds. Must be > 0.
            setpoint: Optional new setpoint for this update call.

        Returns:
            Control output after clamping.
        """
        if dt <= 0.0:
            raise ValueError("dt must be > 0")

        if setpoint is not None:
            self.setpoint = setpoint

        error = self.setpoint - measurement

        # Proportional
        p = self.kp * error

        # Integral with clamping
        self.integral += error * dt
        self.integral = clamp(self.integral, self.integral_limits)
        i = self.ki * self.integral

        # Derivative
        if self.derivative_on_measurement:
            if self.prev_measurement is None:
                d = 0.0
            else:
                d_input = (measurement - self.prev_measurement) / dt
                d = -self.kd * d_input
        else:
            if self.prev_error is None:
                d = 0.0
            else:
                d_error = (error - self.prev_error) / dt
                d = self.kd * d_error

        # Raw output
        output = p + i + d

        # Clamp final output
        clamped_output = clamp(output, self.output_limits)

        # Simple anti-windup:
        # If output was saturated, undo the last integral step
        # when the error would push farther into saturation.
        if clamped_output != output:
            lower, upper = self.output_limits

            pushing_high = upper is not None and output > upper and error > 0
            pushing_low = lower is not None and output < lower and error < 0

            if pushing_high or pushing_low:
                self.integral -= error * dt
                self.integral = clamp(self.integral, self.integral_limits)
                i = self.ki * self.integral
                output = p + i + d
                clamped_output = clamp(output, self.output_limits)

        self.prev_error = error
        self.prev_measurement = measurement

        return clamped_output