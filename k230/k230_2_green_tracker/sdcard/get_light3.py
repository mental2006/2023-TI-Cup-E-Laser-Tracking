import time, os
from media.sensor import *
from media.display import *
from media.media import *
from ybUtils.YbKey import YbKey
from ybUtils.YbUart import YbUart

key = YbKey()
uart = YbUart(baudrate=115200)

WIDTH = 640
HEIGHT = 480
sensor = Sensor(width=WIDTH, height=HEIGHT, fps=60)
sensor.reset()
time.sleep_ms(100)
sensor.set_framesize(width=WIDTH, height=HEIGHT)
sensor.set_pixformat(sensor.RGB565)

# Red thresholds copied from the red K230 get_rect.py.
red_light = (67, 100, 4, 40, -12, 24)
red_light_black = (63, 80, -1, 62, -34, 28)
green_light = (91, 99, -78, -10, -14, 25)
green_light_black = (42, 100, -128, -17, 6, 66)

light_roi = (45, 40, 440, 434)

RED_THRESHOLDS = [red_light, red_light_black]
GREEN_THRESHOLDS = [green_light, green_light_black]

MAX_W = 80
MAX_H = 80
MAX_AREA = 2500

RECT_FIND_THRESHOLD = 12000
RECT_MIN_MAGNITUDE = 30000
RECT_CONFIRM_FRAMES = 2
RECT_LOCK_FRAMES = 8
RECT_SEND_INTERVAL = 10
RECT_DETECT_DIV = 2
RECT_SHRINK_X = 0.86
RECT_SHRINK_Y = 0.87

frame_count = 0
rect_confirm_count = 0
rect_send_count = 0
rect_last_outer = None
rect_last_inner = None
rect_locked = False
rect_outer_sum = [[0, 0] for _ in range(4)]
rect_inner_sum = [[0, 0] for _ in range(4)]
last_green_point = None

Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, to_ide=True)
MediaManager.init()
sensor.run()


def valid_blob(blob):
    return (blob.area() >= 1 and blob.area() <= MAX_AREA and
            blob[2] <= MAX_W and blob[3] <= MAX_H)


def find_best_blob(img, thresholds, roi, last_point=None):
    candidates = []
    for index, threshold in enumerate(thresholds):
        blobs = img.find_blobs([threshold], roi=roi,
                               area_threshold=1, pixels_threshold=1,
                               merge=True, margin=2)
        if blobs:
            for blob in blobs:
                if valid_blob(blob):
                    candidates.append((index, blob))

    if not candidates:
        return None

    def score(item):
        index, blob = item
        value = blob.area()
        if index == 0:
            value += 10000
        if last_point:
            value -= (abs(blob[5] - last_point[0]) +
                      abs(blob[6] - last_point[1])) * 4
        return value

    return max(candidates, key=score)[1]


def pack_point(x, y):
    x = max(0, min(65535, int(x)))
    y = max(0, min(65535, int(y)))
    return bytes([(x >> 8) & 0xFF, x & 0xFF,
                  (y >> 8) & 0xFF, y & 0xFF])


def send_points(red_point, green_point):
    if ((red_point[0] == 0 and red_point[1] == 0) or
        (green_point[0] == 0 and green_point[1] == 0)):
        return None

    packet = bytes([0xA3]) + pack_point(red_point[0], red_point[1]) + \
             pack_point(green_point[0], green_point[1]) + bytes([0xC3])
    uart.write(packet)
    return packet


def order_corners(corners):
    pts = [list(p) for p in corners]
    tl = min(pts, key=lambda p: p[0] + p[1])
    br = max(pts, key=lambda p: p[0] + p[1])
    tr = max(pts, key=lambda p: p[0] - p[1])
    bl = min(pts, key=lambda p: p[0] - p[1])
    return [tl, tr, br, bl]


def shrink_corners(corners, ratio_x, ratio_y):
    ordered = order_corners(corners)
    cx = sum([p[0] for p in ordered]) / 4
    cy = sum([p[1] for p in ordered]) / 4
    return [[int(cx + (p[0] - cx) * ratio_x),
             int(cy + (p[1] - cy) * ratio_y)] for p in ordered]


def draw_rect(img, corners, color, thickness=1):
    for i in range(4):
        p1 = corners[i]
        p2 = corners[(i + 1) % 4]
        img.draw_line(p1[0], p1[1], p2[0], p2[1], color=color)
        img.draw_circle(p1[0], p1[1], 3, color=color)


def send_rect(outer, inner):
    packet = bytes([0xB3])
    for p in outer + inner:
        packet += pack_point(p[0], p[1])
    packet += bytes([0xC3])
    uart.write(packet)
    return packet


def reset_rect_lock():
    global rect_confirm_count, rect_outer_sum, rect_inner_sum, rect_last_outer, rect_last_inner
    rect_confirm_count = 0
    rect_outer_sum = [[0, 0] for _ in range(4)]
    rect_inner_sum = [[0, 0] for _ in range(4)]
    rect_last_outer = None
    rect_last_inner = None


def add_rect_sample(outer, inner):
    global rect_confirm_count, rect_last_outer, rect_last_inner, rect_locked

    if rect_confirm_count == 0:
        reset_rect_lock()

    for i in range(4):
        rect_outer_sum[i][0] += outer[i][0]
        rect_outer_sum[i][1] += outer[i][1]
        rect_inner_sum[i][0] += inner[i][0]
        rect_inner_sum[i][1] += inner[i][1]

    rect_confirm_count += 1
    rect_last_outer = outer
    rect_last_inner = inner

    if rect_confirm_count >= RECT_LOCK_FRAMES:
        rect_last_outer = [[rect_outer_sum[i][0] // rect_confirm_count,
                            rect_outer_sum[i][1] // rect_confirm_count] for i in range(4)]
        rect_last_inner = [[rect_inner_sum[i][0] // rect_confirm_count,
                            rect_inner_sum[i][1] // rect_confirm_count] for i in range(4)]
        rect_locked = True


def detect_and_send_rect(img):
    global rect_confirm_count, rect_send_count, rect_last_outer, rect_last_inner, rect_locked

    if rect_locked:
        if rect_last_outer and rect_last_inner:
            draw_rect(img, rect_last_outer, (255, 255, 255), 1)
            draw_rect(img, rect_last_inner, (0, 255, 255), 1)
            rect_send_count += 1
            if rect_send_count >= RECT_SEND_INTERVAL:
                rect_send_count = 0
                send_rect(rect_last_outer, rect_last_inner)
        return

    best_rect = None
    best_mag = 0
    for rect in img.find_rects(threshold=RECT_FIND_THRESHOLD,
                               x_gradient=10,
                               y_gradient=10):
        mag = rect.magnitude()
        if mag > RECT_MIN_MAGNITUDE and mag > best_mag:
            best_mag = mag
            best_rect = rect

    if best_rect:
        outer = order_corners(best_rect.corners())
        inner = shrink_corners(outer, RECT_SHRINK_X, RECT_SHRINK_Y)
        add_rect_sample(outer, inner)
    else:
        reset_rect_lock()

    if rect_last_outer and rect_last_inner:
        draw_rect(img, rect_last_outer, (255, 255, 255), 1)
        draw_rect(img, rect_last_inner, (0, 255, 255), 1)

    if rect_locked and rect_last_outer and rect_last_inner:
        rect_send_count += 1
        if rect_send_count >= RECT_SEND_INTERVAL:
            rect_send_count = 0
            send_rect(rect_last_outer, rect_last_inner)


def color_packet_sent(img):
    global last_green_point

    red_blob = find_best_blob(img, RED_THRESHOLDS, light_roi)
    green_blob = find_best_blob(img, GREEN_THRESHOLDS, light_roi, last_green_point)

    red_point = (0, 0)
    green_point = (0, 0)

    if red_blob:
        red_point = (red_blob[5], red_blob[6])
        img.draw_rectangle(red_blob[0:4], color=(255, 0, 0), thickness=2)
        img.draw_cross(red_point[0], red_point[1], color=(255, 0, 0), thickness=2)

    if green_blob:
        green_point = (green_blob[5], green_blob[6])
        last_green_point = green_point
        img.draw_rectangle(green_blob[0:4], color=(0, 255, 0), thickness=2)
        img.draw_cross(green_point[0], green_point[1], color=(0, 255, 0), thickness=2)

    return send_points(red_point, green_point)


while True:
    os.exitpoint()
    frame_count += 1
    img = sensor.snapshot()
    img = img.gaussian(1)
    if (frame_count % RECT_DETECT_DIV) == 0:
        detect_and_send_rect(img)
    elif rect_last_outer and rect_last_inner:
        draw_rect(img, rect_last_outer, (255, 255, 255), 1)
        draw_rect(img, rect_last_inner, (0, 255, 255), 1)
    color_packet_sent(img)
    img.draw_rectangle(light_roi, color=(255, 255, 255), thickness=1)
    Display.show_image(img)
