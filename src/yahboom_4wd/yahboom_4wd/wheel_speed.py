"""Per-wheel PI speed control on the Pi, using calibrated encoder feedback.

Bù ma sát tĩnh: bánh đang đứng yên mà có lệnh chạy thì PWM được đẩy nhanh lên mức
"khởi động" (breakaway) thay vì chờ khâu tích phân cộng dồn 1-3 s. Mức khởi động được tự học
riêng cho đi thẳng và xoay tại chỗ, nên lần dừng/chạy lại sau (gặp người, collision monitor
hãm) phản ứng gần như ngay.
"""

import math

STRAIGHT, TURN = 0, 1


class WheelSpeed:
    def __init__(self, max_pwm, speed_at_max_pwm, kp, ki, start_pwm=0., turn_start_pwm=None,
                 stall_speed=.004, boost_rate=300., kinetic_ratio=.5):
        self.max_pwm = max_pwm
        self.speed_at_max_pwm = speed_at_max_pwm
        self.kp = kp
        self.ki = ki
        self.stall_speed = stall_speed
        self.boost_rate = boost_rate
        self.kinetic_ratio = kinetic_ratio
        start = float(start_pwm)
        turn = float(start if turn_start_pwm is None else turn_start_pwm)
        self.compensate = start > 0 or turn > 0
        # Mức khởi động đã học, khởi tạo bằng giá trị cấu hình (đi thẳng, xoay tại chỗ).
        self.breakaway = [min(start, max_pwm), min(turn, max_pwm)]
        self.reset()

    def reset(self):
        self.integral = [0.] * 4
        self.previous_duty = [0.] * 4
        self.previous_target = [0.] * 4
        self.boost = [0.] * 4

    def learn(self, kind, duty):
        """Bánh vừa bắt đầu quay ở `duty`: cập nhật mức khởi động (lệch dần, không nhảy)."""
        self.breakaway[kind] = min(self.max_pwm, .7 * self.breakaway[kind] + .3 * duty)

    def update(self, targets, measured, dt, turning=False):
        kind = TURN if turning else STRAIGHT
        output = []
        for index, (target, actual) in enumerate(zip(targets, measured)):
            if abs(target) < .001:
                self.integral[index] = 0.
                self.previous_target[index] = 0.
                self.previous_duty[index] = 0.
                self.boost[index] = 0.
                output.append(0)
                continue
            if target * self.previous_target[index] <= 0:
                self.integral[index] = 0.
                self.previous_duty[index] = 0.
                self.boost[index] = 0.
            self.previous_target[index] = target
            sign = math.copysign(1., target)
            error = (target - actual) * sign
            ratio = min(1., abs(target) / self.speed_at_max_pwm)
            kinetic = self.kinetic_ratio * self.breakaway[kind] if self.compensate else 0.
            feedforward = kinetic + (self.max_pwm - kinetic) * ratio
            candidate = self.integral[index] * sign + self.ki * error * dt
            demand = feedforward + self.kp * error + candidate
            # Integrate only toward the usable PWM interval, preventing windup.
            if (0 <= demand <= self.max_pwm
                    or demand > self.max_pwm and error < 0
                    or demand < 0 and error > 0):
                self.integral[index] = max(-self.max_pwm, min(self.max_pwm, candidate)) * sign
            demand = feedforward + self.kp * error + self.integral[index] * sign
            if self.compensate:
                stalled = actual * sign < self.stall_speed
                if stalled:
                    # Bắt đầu từ ~90% mức đã học, tăng nhanh tới khi encoder báo bánh quay.
                    floor = .9 * self.breakaway[kind]
                    self.boost[index] = min(self.max_pwm, max(self.boost[index], floor)
                                            + self.boost_rate * dt)
                    demand = max(demand, self.boost[index])
                elif self.boost[index] > 0:
                    self.learn(kind, self.previous_duty[index])
                    self.boost[index] = 0.
            # Only limit acceleration. Obstacle stops and reductions apply immediately.
            cap = min(self.max_pwm, self.previous_duty[index] + 400. * dt)
            self.previous_duty[index] = max(0., min(cap, demand))
            output.append(round(self.previous_duty[index]) * int(sign))
        return output
