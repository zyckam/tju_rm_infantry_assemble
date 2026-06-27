#!/usr/bin/env python3
"""
test_pid.py — PID 控制器单元测试 (Python 移植版)

目标：
  对照验证 pid.c 中 PID 算法的数值正确性。
  等 push 到 GitHub 后，CI 会编译 C 版本跑一模一样的测试。

与 C 版 (test/test_pid.c) 的关系：
  - 算法完全相同（逐行翻译自 pid.c）
  - 测试用例完全相同
  - 预期输出值完全相同
"""

import math
import sys

# ─── 测试框架 ──────────────────────────────────────────────

tests_passed = 0
tests_failed = 0
asserts_total = 0

GREEN = "\033[92m"
RED = "\033[91m"
YELLOW = "\033[93m"
CYAN = "\033[96m"
RESET = "\033[0m"


def assert_eq(a, b, tol, msg):
    global asserts_total, tests_failed
    asserts_total += 1
    if abs(a - b) > tol:
        print(f"{RED}  [FAIL] {msg} (got {a:.6f}, expected {b:.6f}, tol {tol}){RESET}")
        tests_failed += 1
        raise AssertionError
    return True


def assert_true(cond, msg):
    global asserts_total, tests_failed
    asserts_total += 1
    if not cond:
        print(f"{RED}  [FAIL] {msg}{RESET}")
        tests_failed += 1
        raise AssertionError
    return True


def test_run(name, fn):
    global tests_passed, tests_failed
    print(f"{CYAN}  ==> {name} ... {RESET}", end="")
    prev_fail = tests_failed
    try:
        fn()
        if prev_fail == tests_failed:
            print(f"{GREEN}OK{RESET}")
            tests_passed += 1
        else:
            tests_passed -= 1
    except AssertionError:
        tests_passed -= 1


# ─── PID 算法（从 pid.c 翻译） ────────────────────────────

PID_POSITION = 0
PID_DELTA = 1


class PIDTypeDef:
    """对应 pid.c 的 pid_type_def 结构体"""

    def __init__(self):
        self.mode = 0
        self.Kp = self.Ki = self.Kd = 0.0
        self.max_out = self.max_iout = 0.0
        self.set = self.fdb = 0.0
        self.out = self.Pout = self.Iout = self.Dout = 0.0
        self.Dbuf = [0.0, 0.0, 0.0]
        self.error = [0.0, 0.0, 0.0]


def PID_init(pid, mode, PID, max_out, max_iout):
    """对应 pid.c 的 PID_init"""
    if pid is None or PID is None:
        return
    pid.mode = mode
    pid.Kp, pid.Ki, pid.Kd = PID
    pid.max_out = max_out
    pid.max_iout = max_iout
    pid.Dbuf = [0.0, 0.0, 0.0]
    pid.error = [0.0, 0.0, 0.0]
    pid.Pout = pid.Iout = pid.Dout = pid.out = 0.0


def PID_calc(pid, ref, set_):
    """对应 pid.c 的 PID_calc"""
    if pid is None:
        return 0.0

    pid.error[2] = pid.error[1]
    pid.error[1] = pid.error[0]
    pid.set = set_
    pid.fdb = ref
    pid.error[0] = set_ - ref

    if pid.mode == PID_POSITION:
        pid.Pout = pid.Kp * pid.error[0]
        pid.Iout += pid.Ki * pid.error[0]
        pid.Dbuf[2] = pid.Dbuf[1]
        pid.Dbuf[1] = pid.Dbuf[0]
        pid.Dbuf[0] = pid.error[0] - pid.error[1]
        pid.Dout = pid.Kd * pid.Dbuf[0]

        # LimitMax(pid.Iout, pid.max_iout)
        if pid.Iout > pid.max_iout:
            pid.Iout = pid.max_iout
        elif pid.Iout < -pid.max_iout:
            pid.Iout = -pid.max_iout

        pid.out = pid.Pout + pid.Iout + pid.Dout

        # LimitMax(pid.out, pid.max_out)
        if pid.out > pid.max_out:
            pid.out = pid.max_out
        elif pid.out < -pid.max_out:
            pid.out = -pid.max_out

    elif pid.mode == PID_DELTA:
        pid.Pout = pid.Kp * (pid.error[0] - pid.error[1])
        pid.Iout = pid.Ki * pid.error[0]
        pid.Dbuf[2] = pid.Dbuf[1]
        pid.Dbuf[1] = pid.Dbuf[0]
        pid.Dbuf[0] = pid.error[0] - 2.0 * pid.error[1] + pid.error[2]
        pid.Dout = pid.Kd * pid.Dbuf[0]
        pid.out += pid.Pout + pid.Iout + pid.Dout

        if pid.out > pid.max_out:
            pid.out = pid.max_out
        elif pid.out < -pid.max_out:
            pid.out = -pid.max_out

    return pid.out


def rad_format(Ang):
    """对应 user_lib.h 的 rad_format: 限制到 [-PI, PI]"""
    while Ang > math.pi:
        Ang -= 2 * math.pi
    while Ang < -math.pi:
        Ang += 2 * math.pi
    return Ang


def circle_PID_calc(pid, ref, set_):
    """对应 pid.c 的 circle_PID_calc"""
    if pid is None:
        return 0.0

    pid.error[2] = pid.error[1]
    pid.error[1] = pid.error[0]
    pid.set = set_
    pid.fdb = ref
    pid.error[0] = rad_format(set_ - ref)

    if pid.mode == PID_POSITION:
        pid.Pout = pid.Kp * pid.error[0]
        pid.Iout += pid.Ki * pid.error[0]
        pid.Dbuf[2] = pid.Dbuf[1]
        pid.Dbuf[1] = pid.Dbuf[0]
        pid.Dbuf[0] = pid.error[0] - pid.error[1]
        pid.Dout = pid.Kd * pid.Dbuf[0]

        if pid.Iout > pid.max_iout:
            pid.Iout = pid.max_iout
        elif pid.Iout < -pid.max_iout:
            pid.Iout = -pid.max_iout

        pid.out = pid.Pout + pid.Iout + pid.Dout

        if pid.out > pid.max_out:
            pid.out = pid.max_out
        elif pid.out < -pid.max_out:
            pid.out = -pid.max_out

    elif pid.mode == PID_DELTA:
        pid.Pout = pid.Kp * (pid.error[0] - pid.error[1])
        pid.Iout = pid.Ki * pid.error[0]
        pid.Dbuf[2] = pid.Dbuf[1]
        pid.Dbuf[1] = pid.Dbuf[0]
        pid.Dbuf[0] = pid.error[0] - 2.0 * pid.error[1] + pid.error[2]
        pid.Dout = pid.Kd * pid.Dbuf[0]
        pid.out += pid.Pout + pid.Iout + pid.Dout

        if pid.out > pid.max_out:
            pid.out = pid.max_out
        elif pid.out < -pid.max_out:
            pid.out = -pid.max_out

    return pid.out


def PID_clear(pid):
    """对应 pid.c 的 PID_clear"""
    if pid is None:
        return
    pid.error = [0.0, 0.0, 0.0]
    pid.Dbuf = [0.0, 0.0, 0.0]
    pid.out = pid.Pout = pid.Iout = pid.Dout = 0.0
    pid.fdb = pid.set = 0.0


# ─── 测试用例 ──────────────────────────────────────────────

PI = 3.14159265354


def test_01_init_initializes_correctly():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (2.0, 1.0, 0.5), 100.0, 50.0)

    assert_eq(pid.mode, 0, 1e-6, "mode 应为 0 (PID_POSITION)")
    assert_eq(pid.Kp, 2.0, 1e-6, "Kp 应为 2.0")
    assert_eq(pid.Ki, 1.0, 1e-6, "Ki 应为 1.0")
    assert_eq(pid.Kd, 0.5, 1e-6, "Kd 应为 0.5")
    assert_eq(pid.max_out, 100.0, 1e-6, "max_out = 100")
    assert_eq(pid.max_iout, 50.0, 1e-6, "max_iout = 50")
    assert_eq(pid.out, 0.0, 1e-6, "初始 out = 0")
    assert_eq(pid.error[0], 0.0, 1e-6, "初始 error[0] = 0")


def test_02_init_null_pointer():
    PID_init(None, PID_POSITION, (1.0, 0, 0), 10, 5)  # 不该崩
    PID_init(None, PID_DELTA, None, 10, 5)             # 也不该崩
    assert_true(True, "传 NULL 应该不崩")


def test_03_position_step_response():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (2.0, 1.0, 0.5), 100.0, 50.0)

    out = PID_calc(pid, 0.0, 10.0)  # 第1拍
    # P=2*10=20, I=0+1*10=10, D=0.5*(10-0)=5 => 35
    assert_eq(out, 35.0, 1e-4, "第1拍 = 35")

    out = PID_calc(pid, 0.0, 10.0)  # 第2拍
    # P=20, I=10+10=20, D=0.5*(10-10)=0 => 40
    assert_eq(out, 40.0, 1e-4, "第2拍 = 40")

    out = PID_calc(pid, 5.0, 10.0)  # 第3拍, 追上一半
    # error=5, P=2*5=10, I=20+1*5=25, D=0.5*(5-10)=-2.5 => 32.5
    assert_eq(out, 32.5, 1e-4, "第3拍(半程) = 32.5")

    PID_clear(pid)
    out = PID_calc(pid, 10.0, 10.0)  # 无误差
    assert_eq(out, 0.0, 1e-4, "无误差时 = 0")


def test_04_delta_step_response():
    pid = PIDTypeDef()
    PID_init(pid, PID_DELTA, (2.0, 1.0, 0.5), 100.0, 50.0)

    out = PID_calc(pid, 0.0, 10.0)
    # P=20, I=10, D=5 => 35
    assert_eq(out, 35.0, 1e-4, "增量式第1拍 = 35")

    out = PID_calc(pid, 0.0, 10.0)
    # P=0, I=10, D=0.5*(10-20+0)=-5 => +=5 => 40
    assert_eq(out, 40.0, 1e-4, "增量式第2拍 = 40")


def test_05_integral_limit():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (0.0, 100.0, 0.0), 200.0, 5.0)

    for _ in range(10):
        out = PID_calc(pid, 0.0, 10.0)

    assert_eq(pid.Iout, 5.0, 1e-4, "积分限幅到 5.0")
    assert_eq(out, 5.0, 1e-4, "输出限幅到 5.0")


def test_06_output_limit():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (100.0, 0.0, 0.0), 50.0, 999.0)

    out = PID_calc(pid, 0.0, 10.0)
    # Pout=1000 但 out 限幅到 50
    assert_eq(pid.Pout, 1000.0, 1e-4, "Pout = 1000 (unclamped)")
    assert_eq(out, 50.0, 1e-4, "输出限幅到 50")


def test_07_zero_gains():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (0.0, 0.0, 0.0), 100.0, 50.0)

    for _ in range(5):
        out = PID_calc(pid, 0.0, 999.0)
        assert_eq(out, 0.0, 1e-6, "零增益恒为 0")


def test_08_clear_resets_state():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (2.0, 1.0, 0.5), 100.0, 50.0)

    PID_calc(pid, 0.0, 10.0)
    PID_calc(pid, 0.0, 10.0)
    PID_clear(pid)

    assert_eq(pid.out, 0.0, 1e-6, "clear out=0")
    assert_eq(pid.Pout, 0.0, 1e-6, "clear Pout=0")
    assert_eq(pid.Iout, 0.0, 1e-6, "clear Iout=0")
    assert_eq(pid.Dout, 0.0, 1e-6, "clear Dout=0")
    assert_eq(pid.error[0], 0.0, 1e-6, "clear error[0]=0")
    assert_eq(pid.set, 0.0, 1e-6, "clear set=0")
    assert_eq(pid.fdb, 0.0, 1e-6, "clear fdb=0")


def test_09_clear_null_pointer():
    PID_clear(None)
    assert_true(True, "PID_clear(NULL) 不该崩")


def test_10_circle_angle_wrapping():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (1.0, 0.1, 0.0), 100.0, 50.0)

    # set=170°, ref=-170° → 走近路 -20°
    set_rad = 170.0 * PI / 180.0
    ref_rad = -170.0 * PI / 180.0
    out = circle_PID_calc(pid, ref_rad, set_rad)

    expected_error = rad_format(set_rad - ref_rad)  # 应为 -20° ≈ -0.349 rad
    assert_true(pid.error[0] < 0, "error 应 < 0 (走近路)")
    assert_eq(pid.error[0], -20.0 * PI / 180.0, 1e-4, "error = -20°")


def test_11_steady_state():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (1.0, 0.2, 0.0), 100.0, 50.0)

    for _ in range(100):
        out = PID_calc(pid, 10.0, 10.0)

    assert_eq(out, 0.0, 1e-4, "稳态输出 = 0")


def test_12_large_step():
    pid = PIDTypeDef()
    PID_init(pid, PID_POSITION, (0.5, 0.1, 0.2), 200.0, 100.0)

    out = PID_calc(pid, 0.0, 1000.0)
    assert_eq(out, 200.0, 1e-4, "大跳变输出限幅到 max_out=200")
    assert_eq(pid.Iout, 100.0, 1e-4, "大跳变 Iout 限幅到 max_iout=100")


# ─── 运行 ──────────────────────────────────────────────────

def main():
    global tests_passed, tests_failed, asserts_total
    tests_passed = tests_failed = asserts_total = 0

    print(f"\n{YELLOW}================================================{RESET}")
    print(f"{YELLOW}  小刘的 PID 单元测试 (Python 移植版){RESET}")
    print(f"{YELLOW}================================================{RESET}")
    print(f"  测试目标: pid.c (PID 算法验证)")
    print(f"  注意: 等 push 到 GitHub 后, CI 会编译 C 版本跑\n")

    tests = [
        ("PID_init 初始化正确", test_01_init_initializes_correctly),
        ("PID_init NULL 安全", test_02_init_null_pointer),
        ("位置式 PID 阶跃响应", test_03_position_step_response),
        ("增量式 PID 阶跃响应", test_04_delta_step_response),
        ("积分限幅", test_05_integral_limit),
        ("输出限幅", test_06_output_limit),
        ("零增益", test_07_zero_gains),
        ("PID_clear 清零", test_08_clear_resets_state),
        ("PID_clear NULL 安全", test_09_clear_null_pointer),
        ("圆形角度 PID 环绕", test_10_circle_angle_wrapping),
        ("稳态收敛", test_11_steady_state),
        ("大幅跳变", test_12_large_step),
    ]

    for name, fn in tests:
        test_run(name, fn)

    print(f"\n{YELLOW}----------------------------------------------{RESET}")
    print(f"{CYAN}  总断言: {asserts_total}{RESET}")
    print(f"{GREEN}  通过:   {tests_passed}/{len(tests)} 个测试用例{RESET}")

    if tests_failed > 0:
        print(f"{RED}  失败:   {tests_failed}{RESET}")
        print(f"{YELLOW}  结果:   {RED}❌ 部分失败{RESET}")
    else:
        print(f"{GREEN}  失败:   0{RESET}")
        print(f"{YELLOW}  结果:   {GREEN}[PASS] 全部通过{RESET}")

    print(f"{YELLOW}================================================{RESET}\n")
    return 1 if tests_failed > 0 else 0


if __name__ == "__main__":
    sys.exit(main())
