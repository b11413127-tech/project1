import serial
import vgamepad as vg

PORT = "COM3"
FLIP_Y = True      # 上下顛倒就改成 False
DEADZONE = 0.12
B = vg.XUSB_BUTTON

ser = serial.Serial(PORT, 115200, timeout=1)
pad = vg.VX360Gamepad()


def parse(line):
    try:
        p = line.strip().split(",")
        if len(p) != 4 or p[0] != "J":
            return None
        return int(p[1]), int(p[2]), int(p[3])
    except ValueError:
        return None


def norm(v, center):
    r = (v - center) / 2048.0
    r = max(-1.0, min(1.0, r))
    return 0.0 if abs(r) < DEADZONE else r


# 遮罩位元 -> 手把按鍵
BTN_MAP = [
    (0x01, B.XUSB_GAMEPAD_A),      # PB5  A  跳躍
    (0x02, B.XUSB_GAMEPAD_Y),      # PB4  Y  互動
    (0x10, B.XUSB_GAMEPAD_B),      # PA9  B  取消
    (0x20, B.XUSB_GAMEPAD_START),  # PB0  搖桿按下 = Start
]

print("校準中，請不要碰搖桿...")
ser.reset_input_buffer()
xs, ys = [], []
while len(xs) < 30:
    d = parse(ser.readline().decode(errors="ignore"))
    if d:
        xs.append(d[0])
        ys.append(d[1])
cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
print("校準完成，開始傳送（Ctrl+C 結束）")

try:
    while True:
        d = parse(ser.readline().decode(errors="ignore"))
        if not d:
            continue
        x, y, mask = d

        fx = norm(x, cx)
        fy = norm(y, cy)
        if FLIP_Y:
            fy = -fy
        pad.left_joystick_float(x_value_float=fx, y_value_float=fy)

        for bit, btn in BTN_MAP:
            if mask & bit:
                pad.press_button(button=btn)
            else:
                pad.release_button(button=btn)

        pad.right_trigger(value=255 if mask & 0x04 else 0)  # PB10 RT
        pad.left_trigger(value=255 if mask & 0x08 else 0)   # PA8  LT
        pad.update()
except KeyboardInterrupt:
    print("結束")
    
