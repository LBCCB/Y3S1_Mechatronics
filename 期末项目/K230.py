import time, os
from machine import UART, FPIOA
from media.sensor import *
from media.display import *
from media.media import *

# 串口定义
UART_TX = 40
UART_RX = 41
BAUD = 9600

# 视觉参数
ROI_COLOR = [(31, 74, -71, -19, 13, 127)]
VIEW_CENTER = 160
TOLERANCE = 80
WAIT_SEC = 0.1    # 刹车缓冲时间

ACT_STOP  = "$0,0,0,0,0,0,0,0,0,0#"
ACT_GO    = "$1,0,0,0,0,0,0,0,0,0#"
ACT_BACK  = "$2,0,0,0,0,0,0,0,0,0#"
ACT_L     = "$3,0,0,0,0,0,0,0,0,0#"
ACT_R     = "$4,0,0,0,0,0,0,0,0,0#"

# 状态常量
ST_SCAN = 0
ST_PAUSE = 1
ST_LOCK = 2

def init_device():
    "初始化硬件设备"
    fpioa = FPIOA()
    fpioa.set_function(UART_TX, FPIOA.UART1_TXD)
    fpioa.set_function(UART_RX, FPIOA.UART1_RXD)

    # 串口
    u = UART(UART.UART1, BAUD)

    # 摄像头
    s = Sensor(width=320, height=240)
    s.reset()
    s.set_framesize(Sensor.QVGA)
    s.set_pixformat(Sensor.RGB565)

    # 屏幕与媒体
    Display.init(Display.ST7701, width=640, height=480, to_ide=True)
    MediaManager.init()
    s.run()

    return u, s

def find_best_target(img):
    "寻找画面中最大的色块"
    blobs = img.find_blobs(ROI_COLOR, pixels_threshold=100, area_threshold=100, merge=True)
    if blobs:
        return max(blobs, key=lambda b: b.pixels())
    return None

def draw_ui(img, rect, msg):
    "统一绘制界面"
    if rect:
        img.draw_rectangle(rect, color=(255, 0, 0))
    img.draw_string(10, 10, msg, scale=2, color=(0, 255, 0))

uart, cam = init_device()
print("Core initialized.")

# 全局变量
state = ST_SCAN
last_act = None
timer_ref = 0

try:
    while True:
        os.exitpoint()

        # 1. 获取图像与目标
        img = cam.snapshot()
        target = find_best_target(img)

        curr_act = ACT_STOP
        ui_msg = ""

        # 2. 逻辑判断
        if not target:
            state = ST_SCAN
            curr_act = ACT_L
            ui_msg = "SCANNING..."

        else:
            # 找到目标，计算偏差
            dx = target.cx() - VIEW_CENTER

            # --- 状态机逻辑 ---
            if state == ST_SCAN:
                # 刚好在中间 -> 瞬间启动
                if abs(dx) < TOLERANCE:
                    state = ST_LOCK
                    curr_act = ACT_GO
                    ui_msg = "LOCK: RUSH"
                else:
                    # 在侧边 -> 刹车缓冲
                    state = ST_PAUSE
                    timer_ref = time.time()
                    curr_act = ACT_STOP
                    ui_msg = "BRAKING..."

            elif state == ST_PAUSE:
                curr_act = ACT_STOP
                ui_msg = "Wait..."
                if (time.time() - timer_ref) > WAIT_SEC:
                    state = ST_LOCK

            elif state == ST_LOCK:
                # 攻击模式
                if abs(dx) < TOLERANCE:
                    curr_act = ACT_GO
                    ui_msg = "TRACKING"
                    img.draw_circle(160, 120, 50, color=(0, 255, 0), fill=True)
                elif dx < 0:
                    curr_act = ACT_L
                    ui_msg = "Adj Left"
                else:
                    curr_act = ACT_R
                    ui_msg = "Adj Right"

            # 绘制目标框
            draw_ui(img, target.rect(), ui_msg)

        if not target:
             draw_ui(img, None, ui_msg)

        # 3. 发送指令 (去重)
        if curr_act != last_act:
            uart.write(curr_act.encode())
            last_act = curr_act

        Display.show_image(img)

except Exception as e:
    print(f"System Error: {e}")

finally:
    uart.write(ACT_STOP.encode())
    cam.stop()
    Display.deinit()
    MediaManager.deinit()
