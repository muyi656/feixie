#!/usr/bin/env python3
# -*- coding:utf-8 -*-

import time


class PID:

    def __init__(self,
                 kp=0.0,
                 ki=0.0,
                 kd=0.0,
                 output_limit=None,
                 integral_limit=None):

        ###################################################
        # PID参数
        ###################################################

        self.kp = kp
        self.ki = ki
        self.kd = kd

        ###################################################
        # 限幅
        ###################################################

        self.output_limit = (
            abs(output_limit)
            if output_limit is not None
            else None
        )
        self.integral_limit = (
            abs(integral_limit)
            if integral_limit is not None
            else None
        )

        ###################################################
        # 状态变量
        ###################################################

        self.last_error = 0.0
        self.integral = 0.0

        self.last_time = None

    ###################################################
    # 清零
    ###################################################

    def reset(self):

        self.last_error = 0.0
        self.integral = 0.0
        self.last_time = None

    ###################################################
    # 修改参数
    ###################################################

    def set_gain(self,
                 kp=None,
                 ki=None,
                 kd=None):

        if kp is not None:
            self.kp = kp

        if ki is not None:
            self.ki = ki

        if kd is not None:
            self.kd = kd

    ###################################################
    # 更新
    ###################################################

    def update(self, error):

        now = time.time()

        ###################################################
        # 第一次调用
        ###################################################

        if self.last_time is None:

            self.last_time = now
            self.last_error = error

            return self.kp * error

        ###################################################
        # dt
        ###################################################

        dt = now - self.last_time

        if dt <= 0:

            return 0.0

        # Limit the effective control interval. A very small dt can amplify
        # derivative noise, while a long scheduler pause can cause a sudden
        # integral jump.
        dt = min(max(dt, 1.0e-3), 0.2)

        ###################################################
        # P
        ###################################################

        p = self.kp * error

        ###################################################
        # I
        ###################################################

        self.integral += error * dt

        if self.integral_limit is not None:

            if self.integral > self.integral_limit:
                self.integral = self.integral_limit

            elif self.integral < -self.integral_limit:
                self.integral = -self.integral_limit

        i = self.ki * self.integral

        ###################################################
        # D
        ###################################################

        derivative = (error - self.last_error) / dt

        d = self.kd * derivative

        ###################################################
        # PID输出
        ###################################################

        output = p + i + d

        ###################################################
        # 输出限幅
        ###################################################

        if self.output_limit is not None:

            if output > self.output_limit:
                output = self.output_limit

            elif output < -self.output_limit:
                output = -self.output_limit

        ###################################################
        # 保存状态
        ###################################################

        self.last_error = error
        self.last_time = now

        return output
