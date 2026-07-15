"""물체 접근 제어 법칙 (순수 함수, 하드웨어 불필요).

LiDAR로 잰 물체까지의 거리(range_mm)와 정면 기준 방위(bearing_deg, +우측)를 받아
메카넘 차체 속도명령 (vx, vy, w) 과 상태를 돌려준다. 부호는 common.mecanum 과 동일
(vx +전진 / w +우회전).

정책(안전 우선, 단순·견고):
  1) range_mm 없음(None)            -> 정지, "LOST"   (물체 놓침/스캔평면 이탈)
  2) range_mm < min_safe_mm         -> 정지, "TOO_CLOSE" (X4 사거리 한계=블라인드존)
  3) 정면 향하고(±face_tol) 목표±deadband -> 정지, "ARRIVED"
  4) 그 외                           -> "APPROACH":
       - 먼저 물체를 정면으로(회전): w = clamp(kw*bearing)   (+우측물체 -> +우회전)
       - 정면을 향했을 때만 전진/후진: vx = clamp(kx*(range-target))  (멀면 +전진, 가까우면 후진)
       - vy(strafe)는 자동접근에선 0 (물체를 카메라 정면에 유지하려 회전으로 정렬)
"""


def _clamp(v, m):
    return max(-m, min(m, v))


def _motion_mode(command, epsilon=0.5):
    """Return the dominant chassis motion mode for a (vx, vy, w) command."""
    vx, vy, w = command
    if max(abs(vx), abs(vy), abs(w)) <= epsilon:
        return "STOP"
    if abs(w) > max(abs(vx), abs(vy)):
        return "TURN_RIGHT" if w > 0 else "TURN_LEFT"
    if abs(vx) >= abs(vy):
        return "FORWARD" if vx > 0 else "REVERSE"
    return "STRAFE_RIGHT" if vy > 0 else "STRAFE_LEFT"


def _wheel_commands(command):
    """Return logical FL/FR/RL/RR commands without normalization."""
    vx, vy, w = command
    return (vx + vy + w, vx - vy - w, vx - vy + w, vx + vy - w)


def _move_toward(current, target, max_delta):
    if current < target:
        return min(current + max_delta, target)
    if current > target:
        return max(current - max_delta, target)
    return target


class MotionTransitionController:
    """자동주행 방향 전환 시 감속-정지대기-재가속을 강제한다.

    firmware의 PWM ramp와 별도로 PC 명령 자체를 천천히 바꾼다. 전진/후진/회전
    모드가 달라지거나 논리 바퀴 중 하나라도 회전 부호가 바뀌면 현재 명령을 0까지
    감속하고, ``stop_hold_s`` 동안 ``V 0 0 0``을 유지한 뒤 새 방향으로 가속한다.
    ``STOP``/``ESTOP`` 같은 즉시 안전정지는 호출측이 직접 전송하고 ``reset()``한다.
    """

    def __init__(self, accel_pct_s=35.0, decel_pct_s=70.0,
                 stop_hold_s=0.4, epsilon_pct=0.5, max_dt_s=0.5):
        if accel_pct_s <= 0 or decel_pct_s <= 0:
            raise ValueError("accel_pct_s and decel_pct_s must be positive")
        if stop_hold_s < 0 or epsilon_pct < 0 or max_dt_s <= 0:
            raise ValueError("invalid motion transition timing")
        self.accel_pct_s = float(accel_pct_s)
        self.decel_pct_s = float(decel_pct_s)
        self.stop_hold_s = float(stop_hold_s)
        self.epsilon_pct = float(epsilon_pct)
        self.max_dt_s = float(max_dt_s)
        self.reset()

    def reset(self, now_s=None):
        self.current = (0.0, 0.0, 0.0)
        self.pending = (0.0, 0.0, 0.0)
        self.active_mode = "STOP"
        self.phase = "IDLE"
        self.hold_until = None
        self.last_t = None if now_s is None else float(now_s)

    def _normalize(self, command):
        if len(command) != 3:
            raise ValueError("motion command must contain vx, vy, w")
        return tuple(float(max(-100.0, min(100.0, v))) for v in command)

    def _is_zero(self, command):
        return max(abs(v) for v in command) <= self.epsilon_pct

    def _wheel_reversal(self, current, desired):
        for old, new in zip(_wheel_commands(current), _wheel_commands(desired)):
            if abs(old) > self.epsilon_pct and abs(new) > self.epsilon_pct and old * new < 0:
                return True
        return False

    def _output(self):
        values = tuple(0 if abs(v) <= self.epsilon_pct else int(round(v)) for v in self.current)
        return values + (self.phase,)

    def _decelerate_to_zero(self, dt):
        step = self.decel_pct_s * dt
        self.current = tuple(_move_toward(v, 0.0, step) for v in self.current)
        if self._is_zero(self.current):
            self.current = (0.0, 0.0, 0.0)
            pending_mode = _motion_mode(self.pending, self.epsilon_pct)
            if pending_mode == "STOP":
                self.phase = "IDLE"
                self.active_mode = "STOP"
                self.hold_until = None
            else:
                self.phase = "HOLD"
                self.active_mode = "STOP"
        return self._output()

    def update(self, desired, now_s):
        """Return ``(vx, vy, w, phase)`` for the current control tick."""
        desired = self._normalize(desired)
        now_s = float(now_s)
        if self.last_t is None:
            dt = 0.0
        else:
            dt = max(0.0, min(now_s - self.last_t, self.max_dt_s))
        self.last_t = now_s
        desired_mode = _motion_mode(desired, self.epsilon_pct)

        if self.phase == "DECEL":
            self.pending = desired
            result = self._decelerate_to_zero(dt)
            if self.phase == "HOLD":
                self.hold_until = now_s + self.stop_hold_s
            return result

        if self.phase == "HOLD":
            self.current = (0.0, 0.0, 0.0)
            self.pending = desired
            if desired_mode == "STOP":
                self.phase = "IDLE"
                self.active_mode = "STOP"
                self.hold_until = None
                return self._output()
            if self.hold_until is None:
                self.hold_until = now_s + self.stop_hold_s
            if now_s < self.hold_until:
                return self._output()
            self.phase = "ACCEL"
            self.active_mode = desired_mode
            self.hold_until = None
            return self._output()

        if self.phase == "IDLE":
            self.current = (0.0, 0.0, 0.0)
            self.pending = desired
            if desired_mode == "STOP":
                return self._output()
            self.phase = "ACCEL"
            self.active_mode = desired_mode
            return self._output()

        direction_changed = (
            desired_mode != "STOP"
            and (desired_mode != self.active_mode or self._wheel_reversal(self.current, desired))
        )
        if desired_mode == "STOP" or direction_changed:
            self.pending = desired
            self.phase = "DECEL"
            result = self._decelerate_to_zero(dt)
            if self.phase == "HOLD":
                self.hold_until = now_s + self.stop_hold_s
            return result

        self.pending = desired
        values = []
        for current, target in zip(self.current, desired):
            slowing = current * target < 0 or abs(target) < abs(current)
            rate = self.decel_pct_s if slowing else self.accel_pct_s
            values.append(_move_toward(current, target, rate * dt))
        self.current = tuple(values)
        if all(abs(a - b) <= self.epsilon_pct for a, b in zip(self.current, desired)):
            self.current = desired
            self.phase = "RUN"
        else:
            self.phase = "ACCEL"
        return self._output()


def cam_approach_command(cam_range_mm, bearing_deg, min_cam_mm=600.0,
                         face_tol_deg=8.0, kw=1.2, vx_far=22, w_max=30):
    """카메라 단독(단안 거리) '원거리' 접근 — LiDAR 가 표적을 아직 못 잡는 구간용.

    동작: 표적을 회전으로 정면 정렬(±face_tol) -> 정면일 때만 서행 전진(vx_far).
    LiDAR 가 잡히면 호출측이 일반 approach_command 로 인계한다(이 함수는 모름).
    안전: cam_range < min_cam_mm 인데도 여기 머문다(=LiDAR 미획득)면 'CAM_LIMIT'
    정지 — 단안 오차(±수~10%)로 더 파고드는 맹목 접근을 금지. 측정 없으면 LOST.
    returns (vx, vy, w, state)  state: CAM_APPROACH | CAM_LIMIT | LOST
    """
    if cam_range_mm is None:
        return 0, 0, 0, "LOST"
    if cam_range_mm < min_cam_mm:
        return 0, 0, 0, "CAM_LIMIT"
    w = int(round(_clamp(kw * bearing_deg, w_max)))
    vx = int(vx_far) if abs(bearing_deg) <= face_tol_deg else 0
    return vx, 0, w, "CAM_APPROACH"


class RangeGate:
    """원거리 거리 추적 게이트(스파이크 억제) — 순수 로직, 하드웨어 불필요.

    배경: X4 각해상도 ~0.5deg 에서 9cm 물체는 2m=~5빔, 3.5m=~3빔만 받는다.
    회전마다 빔이 빗나가면 min_distance_in_arc 가 '배경' 거리를 반환해 값이 튀고,
    freshest 모드는 시간 평활이 없어 그대로 통과한다(실측: 2m+에서 거리 폭증).
    median 복원은 움직이는 물체를 가리므로(test_lidar_freshest) 대신 '추적 게이트':

      - 첫 측정은 그대로 수용(TRACK).
      - 이후 |새값-직전값| <= gate_mm 면 수용(TRACK) -> 움직이는 표적도 창이 따라감.
      - 게이트 밖(배경 점프)/측정 없음(빔 미스)은 직전값을 hold_s 동안 유지(HOLD).
      - hold_s 초과 시 상실(LOST, None) -> 다음 유효 측정을 새로 수용.
    """

    def __init__(self, gate_mm=300.0, hold_s=0.8):
        self.gate_mm = float(gate_mm)
        self.hold_s = float(hold_s)
        self.last = None      # 마지막 '수용'된 거리(mm)
        self.last_t = None    # 그 수용 시각(s)

    def reset(self):
        """추적 대상 변경(새 클릭) 시 호출 — 이전 표적의 거리 창을 버린다."""
        self.last = None
        self.last_t = None

    def update(self, meas_mm, now_s):
        """측정 1회 반영. returns (거리 mm 또는 None, 상태 'TRACK'|'HOLD'|'LOST')."""
        if meas_mm is not None and (self.last is None or abs(meas_mm - self.last) <= self.gate_mm):
            self.last = meas_mm
            self.last_t = now_s
            return meas_mm, "TRACK"
        if self.last is not None and (now_s - self.last_t) <= self.hold_s:
            return self.last, "HOLD"     # 스파이크/미스 -> 직전값 유지(coast)
        self.reset()
        if meas_mm is not None:          # 상실 후 재획득: 새 값을 그대로 수용
            self.last = meas_mm
            self.last_t = now_s
            return meas_mm, "TRACK"
        return None, "LOST"


def approach_command(range_mm, bearing_deg, target_mm,
                     deadband_mm=25.0, min_safe_mm=130.0, face_tol_deg=8.0,
                     kx=0.25, kw=1.2, vx_max=35, w_max=30):
    """returns (vx, vy, w, state). vx/vy/w 는 정수 퍼센트(-100~100)."""
    if range_mm is None:
        return 0, 0, 0, "LOST"
    if range_mm < min_safe_mm:
        return 0, 0, 0, "TOO_CLOSE"

    facing = abs(bearing_deg) <= face_tol_deg
    err = range_mm - target_mm
    if facing and abs(err) <= deadband_mm:
        return 0, 0, 0, "ARRIVED"

    w = int(round(_clamp(kw * bearing_deg, w_max)))        # +우측물체 -> +우회전
    vx = int(round(_clamp(kx * err, vx_max))) if facing else 0  # 정면 향했을 때만 전/후진
    return vx, 0, w, "APPROACH"
