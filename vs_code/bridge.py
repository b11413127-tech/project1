import math
import time
import serial
import vgamepad as vg

PORT = "COM3"
FLIP_Y = True          # 左搖桿上下顛倒就改成 False
DEADZONE = 0.12        # 左搖桿死區
B = vg.XUSB_BUTTON

# ---- 左搖桿安裝方向 ----
# 搖桿模組相對「原本安裝方向（排針／線在左邊）」順時針轉了幾度：
#   0   = 原本的方向（線在左邊）
#   90  = 線在前面（遠離你的那一側）
#   180 = 線在右邊
#   270 = 線在後面（靠近你的那一側）
STICK_ROTATE_CW = 90

# ---- 視角（MPU6050 傾斜 -> 右搖桿）獨立設定 ----
# 1. 左右轉向設定（調慢速度、讓微調更滑順）
CAM_X_DEADZONE_DEG = 2.5   # 左右傾斜小於幾度不動
CAM_X_FULL_DEG = 15.0      # 左右傾斜到幾度達到最大轉速（越大越緩慢細膩）
CAM_X_MAX_SPEED = 0.80     # 左右最高轉速倍率（0.1 ~ 1.0）

# 2. 上下俯仰設定（要多轉一些角度才會觸發）
CAM_Y_DEADZONE_DEG = 5.0   # 上下傾斜小於幾度完全不動
CAM_Y_FULL_DEG = 20.0      # 上下傾斜到幾度才推滿
CAM_Y_MAX_SPEED = 0.80     # 上下最高轉速倍率（0.1 ~ 1.0）

CAM_SMOOTH = 0.25          # 0~1，越大越靈敏但越抖
INVERT_CAM_X = False       # 左右轉反了就改 True
INVERT_CAM_Y = True        # 上下轉反了就改 True
ENABLE_PITCH = True        # True = 前後傾斜控制視角上下
SWAP_XY = False            # 左右傾斜卻被當成前後傾斜時改 True
AXIS_LOCK = True           # True = 視角一次只轉一個方向（左右或上下）
AXIS_SWITCH_RATIO = 1.5    # 另一個方向要比目前方向大幾倍，才切換過去

# ---- 衝刺（快速前甩 -> X 鍵）設定 ----
ENABLE_DASH = False          # 衝刺改用實體 X 鍵（PB6），關掉甩動衝刺
DASH_THRESHOLD_DPS = 200.0   # 前甩角速度門檻（度/秒），越小越容易觸發
DASH_DIRECTION = 1           # 前甩卻沒反應、往後拉才觸發，就改成 -1
DASH_COOLDOWN_S = 0.5        # 觸發後多久內不再觸發
DASH_HOLD_S = 0.15           # X 鍵按住多久
DEBUG_GYRO = False           # True = 印出前甩角速度，用來調整門檻與方向

GYRO_LSB_PER_DPS = 65.5      # 韌體設定 +-500 dps

ser = serial.Serial(PORT, 115200, timeout=1)
pad = vg.VX360Gamepad()


def parse(line):
    try:
        p = line.strip().split(",")
        if len(p) not in (10, 12) or p[0] != "J":
            return None
        return [int(v) for v in p[1:10]]   # x, y, mask, ax, ay, az, gx, gy, gz
    except ValueError:
        return None


def norm(v, center):
    r = (v - center) / 2048.0
    r = max(-1.0, min(1.0, r))
    return 0.0 if abs(r) < DEADZONE else r


def stick_xy(nx, ny):
    """把搖桿原始方向轉成「玩家看到的」右／前，並補償模組的安裝方向"""
    fx = nx
    fy = -ny if FLIP_Y else ny
    r = STICK_ROTATE_CW % 360
    if r == 90:
        return fy, -fx
    if r == 180:
        return -fx, -fy
    if r == 270:
        return -fy, fx
    return fx, fy


def tilt(ax, ay, az):
    if SWAP_XY:
        ax, ay = ay, ax
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
    return roll, pitch


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def cam_axis(delta_deg, deadzone_deg, full_deg, max_speed):
    a = abs(delta_deg)
    if a < deadzone_deg:
        return 0.0
    v = min((a - deadzone_deg) / (full_deg - deadzone_deg), 1.0)
    return math.copysign(v * max_speed, delta_deg)


BTN_MAP = [
    (0x01, B.XUSB_GAMEPAD_A),               # PB5  A  跳躍
    (0x02, B.XUSB_GAMEPAD_Y),               # PB4  Y  互動
    (0x10, B.XUSB_GAMEPAD_B),               # PA9  B  取消
    (0x20, B.XUSB_GAMEPAD_START),           # PB0  搖桿按下 = Start
    (0x40, B.XUSB_GAMEPAD_RIGHT_SHOULDER),  # PC7  RB 繩索抓鉤
]
X_BIT = 0x80                                # PB6  X  實體鍵

print("校準中：搖桿不要碰，手把拿成你平常玩的姿勢並保持不動...")
ser.reset_input_buffer()
samples = []
while len(samples) < 40:
    d = parse(ser.readline().decode(errors="ignore"))
    if d:
        samples.append(d)

n = len(samples)
cx = sum(s[0] for s in samples) / n
cy = sum(s[1] for s in samples) / n
mx = sum(s[3] for s in samples) / n
my = sum(s[4] for s in samples) / n
mz = sum(s[5] for s in samples) / n
gx_bias = sum(s[6] for s in samples) / n
gy_bias = sum(s[7] for s in samples) / n

mpu_ok = not (mx == 0 and my == 0 and mz == 0)
if mpu_ok:
    roll0, pitch0 = tilt(mx, my, mz)
    sroll, spitch = roll0, pitch0
    print("校準完成，MPU6050 正常。傾斜手把控制視角。")
    if ENABLE_DASH:
        print("衝刺：手把快速往前甩一下，會送出 X 鍵")
    print("重新歸零：同時按住 LT + RT + 搖桿按下 約 1 秒")
else:
    roll0 = pitch0 = sroll = spitch = 0.0
    print("警告：沒有收到 MPU6050 資料，視角與衝刺停用。請檢查接線與 CubeIDE 的 I2C 設定。")
print("開始傳送（Ctrl+C 結束）")

recenter_count = 0
lock_axis = None
dash_until = 0.0
dash_ready_at = 0.0
last_debug = 0.0
next_ping = 0.0

try:
    while True:
        d = parse(ser.readline().decode(errors="ignore"))
        if not d:
            continue
        x, y, mask = d[0], d[1], d[2]
        ax, ay, az = d[3], d[4], d[5]
        gx, gy = d[6], d[7]
        now = time.monotonic()

        # ---- 連線心跳：每 0.5 秒送 1 byte，OLED 才會顯示 PC: LINKED ----
        if now >= next_ping:
            ser.write(b"H")
            next_ping = now + 0.5

        # ---- 左搖桿（含安裝方向補償）----
        fx, fy = stick_xy(norm(x, cx), norm(y, cy))
        pad.left_joystick_float(x_value_float=fx, y_value_float=fy)

        # ---- 按鈕與扳機 ----
        for bit, btn in BTN_MAP:
            if mask & bit:
                pad.press_button(button=btn)
            else:
                pad.release_button(button=btn)
        pad.right_trigger(value=255 if mask & 0x04 else 0)  # PB10 RT
        pad.left_trigger(value=255 if mask & 0x08 else 0)   # PA8  LT

        # ---- 視角（右搖桿）與衝刺 ----
        cam_x = cam_y = 0.0
        if mpu_ok and not (ax == 0 and ay == 0 and az == 0):
            roll, pitch = tilt(ax, ay, az)
            sroll += CAM_SMOOTH * wrap(roll - sroll)
            spitch += CAM_SMOOTH * wrap(pitch - spitch)

            # 重新歸零：LT(0x08) + RT(0x04) + Start(0x20)
            if (mask & 0x2C) == 0x2C:
                recenter_count += 1
                if recenter_count == 60:
                    roll0, pitch0 = sroll, spitch
                    print("視角已重新歸零")
            else:
                recenter_count = 0

            cam_x = cam_axis(wrap(sroll - roll0), CAM_X_DEADZONE_DEG, CAM_X_FULL_DEG, CAM_X_MAX_SPEED)
            if ENABLE_PITCH:
                cam_y = cam_axis(wrap(spitch - pitch0), CAM_Y_DEADZONE_DEG, CAM_Y_FULL_DEG, CAM_Y_MAX_SPEED)

            if AXIS_LOCK:
                axa, aya = abs(cam_x), abs(cam_y)
                if axa == 0 and aya == 0:
                    lock_axis = None
                elif lock_axis is None:
                    lock_axis = "x" if axa >= aya else "y"
                elif lock_axis == "x":
                    if axa == 0 or aya > axa * AXIS_SWITCH_RATIO:
                        lock_axis = "y"
                else:
                    if aya == 0 or axa > aya * AXIS_SWITCH_RATIO:
                        lock_axis = "x"
                if lock_axis == "x":
                    cam_y = 0.0
                elif lock_axis == "y":
                    cam_x = 0.0
            if INVERT_CAM_X:
                cam_x = -cam_x
            if INVERT_CAM_Y:
                cam_y = -cam_y

            if SWAP_XY:
                fwd_dps = (gx - gx_bias) / GYRO_LSB_PER_DPS
            else:
                fwd_dps = (gy - gy_bias) / GYRO_LSB_PER_DPS
            fwd_dps *= DASH_DIRECTION

            if DEBUG_GYRO and abs(fwd_dps) > 100 and now - last_debug > 0.1:
                print("前甩角速度: %.0f dps" % fwd_dps)
                last_debug = now

            if ENABLE_DASH and fwd_dps > DASH_THRESHOLD_DPS and now >= dash_ready_at:
                dash_until = now + DASH_HOLD_S
                dash_ready_at = now + DASH_COOLDOWN_S
                print("衝刺！")
        pad.right_joystick_float(x_value_float=cam_x, y_value_float=cam_y)

        # ---- X 鍵：實體鍵 或 甩動 ----
        if (mask & X_BIT) or now < dash_until:
            pad.press_button(button=B.XUSB_GAMEPAD_X)
        else:
            pad.release_button(button=B.XUSB_GAMEPAD_X)

        pad.update()
except KeyboardInterrupt:
    print("結束")