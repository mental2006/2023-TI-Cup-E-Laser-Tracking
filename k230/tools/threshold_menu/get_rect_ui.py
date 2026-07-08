import time, os, sys, image
from media.sensor import Sensor, CAM_CHN_ID_0
from media.display import Display
from media.media import MediaManager
from libs.YbProtocol import YbProtocol
from ybUtils.YbUart import YbUart
from libs.otherKey import YbKey1, YbKey2

TRACK_ROI = (215, 85, 217, 290)
WEAK_RED_THRESHOLD = (20, 100, 10, 95, -45, 85)
LASER_HOLD_FRAMES = 6
LASER_MIN_PIXELS = 2
LASER_MIN_AREA = 2
LASER_MAX_WIDTH = 80
LASER_MAX_HEIGHT = 80
LASER_MAX_AREA = 4200
RECT_FIND_THRESHOLD = 12000
RECT_MIN_MAGNITUDE = 30000
RECT_CONFIRM_FRAMES = 2

def get_closest_rgb(lab_threshold):
    """根据LAB阈值计算最接近的RGB颜色 / Calculate closest RGB color based on LAB threshold"""
    # 获取LAB空间的中心点值
    l_center = (lab_threshold[0] + lab_threshold[1]) // 2
    a_center = (lab_threshold[2] + lab_threshold[3]) // 2
    b_center = (lab_threshold[4] + lab_threshold[5]) // 2
    return image.lab_to_rgb((l_center,a_center,b_center))

def is_valid_laser_blob(blob):
    w = blob[2]
    h = blob[3]
    area = w * h
    pixels = blob[4]
    return (pixels >= LASER_MIN_PIXELS and
            area >= LASER_MIN_AREA and
            w <= LASER_MAX_WIDTH and
            h <= LASER_MAX_HEIGHT and
            area <= LASER_MAX_AREA)

def select_laser_blob(blobs, last_point=None):
    valid_blobs = [blob for blob in blobs if is_valid_laser_blob(blob)]
    if not valid_blobs:
        return None

    def score(blob):
        pixels = blob[4]
        area = blob[2] * blob[3]
        value = pixels * 4 + area
        if last_point:
            value -= (abs(blob[5] - last_point[0]) + abs(blob[6] - last_point[1])) * 2
        return value
    return max(valid_blobs, key=score)

def find_laser_blobs(img, primary_threshold, roi):
    primary_blobs = img.find_blobs([tuple(primary_threshold)], roi=roi,
                                   area_threshold=3, pixels_threshold=3,
                                   merge=False, margin=1)
    if primary_blobs and any(is_valid_laser_blob(blob) for blob in primary_blobs):
        return primary_blobs

    weak_blobs = img.find_blobs([WEAK_RED_THRESHOLD], roi=roi,
                                area_threshold=3, pixels_threshold=3,
                                merge=False, margin=1)
    if weak_blobs:
        return weak_blobs

    return primary_blobs

def process_blobs(img, blobs, color, pto, last_point=None):
    """Process detected blobs and return the selected target blob."""
    if not blobs:
        return None

    # Prefer a strong blob close to the last valid laser position. This is more
    # stable when the red spot becomes weak on black tape.
    blob = select_laser_blob(blobs, last_point)
    if not blob:
        return None
    img.draw_rectangle(blob[0:4], color=color, thickness=4)
    img.draw_cross(blob[5], blob[6], color=color, thickness=2)
    x = blob[0]
    y = blob[1]
    w = blob[2]
    h = blob[3]
    pto_data = pto.get_color_data(x, y, w, h)
    print(pto_data)
    return blob

def draw_blob_debug(img, blobs, target_blob):
    """Show what K230 is actually tracking on the LCD."""
    blob_count = len(blobs) if blobs else 0
    img.draw_string_advanced(0, 35, 22, "DBG2 B:%d" % blob_count, color=(255, 255, 0))
    if target_blob:
        img.draw_string_advanced(
            0, 62, 22,
            "XY:%03d,%03d" % (target_blob[5], target_blob[6]),
            color=(255, 255, 0)
        )
        img.draw_string_advanced(
            0, 89, 22,
            "WH:%03d,%03d" % (target_blob[2], target_blob[3]),
            color=(255, 255, 0)
        )
    else:
        img.draw_string_advanced(0, 62, 22, "XY:---,---", color=(255, 0, 0))

def draw_threshold_debug(img, threshold):
    """Show the LAB threshold currently used by Mode1/Mode2."""
    img.draw_string_advanced(
        0, 116, 18,
        "T:%d,%d,%d,%d,%d,%d" % tuple(threshold),
        color=(0, 255, 255)
    )

def draw_message(img, message):
    """绘制message信息 / Draw message information"""
    img.draw_string_advanced(0, 0, 30, f'DBG2 Mode: {message:.3f}', color=(255, 255, 255))

def send_xy(uart, x, y):
    # 转为整数并限制范围，支持最大 65535
    x = max(0, min(65535, int(x)))
    y = max(0, min(65535, int(y)))
    # 拆分为高低字节
    x_high = (x >> 8) & 0xFF
    x_low = x & 0xFF
    y_high = (y >> 8) & 0xFF
    y_low = y & 0xFF
    # 按协议组包：帧头、x高、x低、y高、y低、帧尾
    buf = bytes([0xA3, x_high, x_low, y_high, y_low, 0xC3])
    uart.write(buf)  # 通过串口发送数据

def draw_first_rect(img, corners, shrink_ratio_x, shrink_ratio_y):
    # 多轮合并x/y
    new_corners = [list(pt) for pt in corners]
    changed = True
    while changed:
        changed = False
        for i in range(4):
            for j in range(i+1, 4):
                if abs(new_corners[i][0] - new_corners[j][0]) < 4:
                    avg_x = int(round((new_corners[i][0] + new_corners[j][0]) / 2))
                    if new_corners[i][0] != avg_x or new_corners[j][0] != avg_x:
                        new_corners[i][0] = avg_x
                        new_corners[j][0] = avg_x
                        changed = True
    changed = True
    while changed:
        changed = False
        for i in range(4):
            for j in range(i+1, 4):
                if abs(new_corners[i][1] - new_corners[j][1]) < 4:
                    avg_y = int(round((new_corners[i][1] + new_corners[j][1]) / 2))
                    if new_corners[i][1] != avg_y or new_corners[j][1] != avg_y:
                        new_corners[i][1] = avg_y
                        new_corners[j][1] = avg_y
                        changed = True
    xs = [pt[0] for pt in new_corners]
    ys = [pt[1] for pt in new_corners]
    unique_x = list(set(xs))
    unique_y = list(set(ys))
    if len(unique_x) == 2 and len(unique_y) == 2:
        x_max, x_min = max(unique_x), min(unique_x)
        y_max, y_min = max(unique_y), min(unique_y)
        # 右上、右下、左下、左上
        corners_sorted = [None] * 4
        for pt in new_corners:
            x, y = pt
            if x == x_max and y == y_min:
                corners_sorted[0] = pt  # 右上
            elif x == x_max and y == y_max:
                corners_sorted[1] = pt  # 右下
            elif x == x_min and y == y_max:
                corners_sorted[2] = pt  # 左下
            elif x == x_min and y == y_min:
                corners_sorted[3] = pt  # 左上
        if None in corners_sorted:
            corners_sorted = new_corners.copy()
    else:
        # 原有逻辑
        corners_sorted = sorted(corners, key=lambda c: c[1])
        if corners_sorted[1][0] <= corners_sorted[2][0]:
            corners_sorted[1], corners_sorted[2] = corners_sorted[2], corners_sorted[1]
        corners_sorted[2], corners_sorted[3] = corners_sorted[3], corners_sorted[2]

    # 计算中心点
    cx = sum([pt[0] for pt in corners_sorted]) / 4
    cy = sum([pt[1] for pt in corners_sorted]) / 4

    # 分别按x和y方向缩小
    shrinked = []
    for x, y in corners_sorted:
        new_x = int(cx + (x - cx) * shrink_ratio_x)
        new_y = int(cy + (y - cy) * shrink_ratio_y)
        shrinked.append([new_x, new_y])

    # 画小矩形
    for i in range(4):
        x1, y1 = shrinked[i]
        x2, y2 = shrinked[(i+1)%4]
        img.draw_line(x1, y1, x2, y2, color=(255, 255, 255))  # 白线
        img.draw_circle(x1, y1, 3, color=(0, 255, 0))         # 绿点

    return shrinked  # 返回缩小后的四个点

# 高八位低八位数据处理函数
def data_process(corners):
    bufs = []
    for x, y in corners:
        x = max(0, min(65535, int(x)))
        y = max(0, min(65535, int(y)))
        x_high = (x >> 8) & 0xFF
        x_low = x & 0xFF
        y_high = (y >> 8) & 0xFF
        y_low = y & 0xFF
        buf = bytes([x_high, x_low, y_high, y_low])
        bufs.append(buf)
    return bufs


def process_and_pack_corners(uart, corners, zuobiao):
    def process_single_corners(corners, label):
        # 多轮合并x
        new_corners = [list(pt) for pt in corners]
        changed = True
        while changed:
            changed = False
            for i in range(4):
                for j in range(i+1, 4):
                    if abs(new_corners[i][0] - new_corners[j][0]) < 4:
                        avg_x = int(round((new_corners[i][0] + new_corners[j][0]) / 2))
                        if new_corners[i][0] != avg_x or new_corners[j][0] != avg_x:
                            new_corners[i][0] = avg_x
                            new_corners[j][0] = avg_x
                            changed = True
        # 多轮合并y
        changed = True
        while changed:
            changed = False
            for i in range(4):
                for j in range(i+1, 4):
                    if abs(new_corners[i][1] - new_corners[j][1]) < 4:
                        avg_y = int(round((new_corners[i][1] + new_corners[j][1]) / 2))
                        if new_corners[i][1] != avg_y or new_corners[j][1] != avg_y:
                            new_corners[i][1] = avg_y
                            new_corners[j][1] = avg_y
                            changed = True

        xs_new = [pt[0] for pt in new_corners]
        ys_new = [pt[1] for pt in new_corners]
        unique_x = list(set(xs_new))
        unique_y = list(set(ys_new))
        if len(unique_x) == 2 and len(unique_y) == 2:
            x_max, x_min = max(unique_x), min(unique_x)
            y_max, y_min = max(unique_y), min(unique_y)
            # 右上、右下、左下、左上
            sorted_corners = [None] * 4
            for pt in new_corners:
                x, y = pt
                if x == x_max and y == y_min:
                    sorted_corners[0] = pt  # 右上
                elif x == x_max and y == y_max:
                    sorted_corners[1] = pt  # 右下
                elif x == x_min and y == y_max:
                    sorted_corners[2] = pt  # 左下
                elif x == x_min and y == y_min:
                    sorted_corners[3] = pt  # 左上
            if None in sorted_corners:
                sorted_corners = new_corners.copy()
        else:
            # 第一种情况：原有逻辑
            sorted_corners = sorted(new_corners, key=lambda c: c[1])
            if sorted_corners[1][0] < sorted_corners[2][0]:
                sorted_corners[1], sorted_corners[2] = sorted_corners[2], sorted_corners[1]
            sorted_corners[2], sorted_corners[3] = sorted_corners[3], sorted_corners[2]
        print("输入:", corners)
        print("合并后:", new_corners)
        print("unique_x:", unique_x, "unique_y:", unique_y)
        print("排序后:", sorted_corners)
        # 打包
        bufs = []
        for x, y in sorted_corners:
            x = max(0, min(65535, int(x)))
            y = max(0, min(65535, int(y)))
            x_high = (x >> 8) & 0xFF
            x_low = x & 0xFF
            y_high = (y >> 8) & 0xFF
            y_low = y & 0xFF
            buf = bytes([x_high, x_low, y_high, y_low])
            bufs.append(buf)
        return bufs
    # 处理两个角点数组
    bufs1 = process_single_corners(corners, "corners")
    bufs2 = data_process(zuobiao)
    # 合并所有协议包为一个大bytes
    all_bufs = b''.join(bufs1 + bufs2)
    # 加包头0xB3和包尾0xC3
    packet = bytes([0xB3]) + all_bufs + bytes([0xC3])
    uart.write(packet)  # 通过串口发送数据
    return packet  # 返回包

def run_get_rect(sensor, key_main, key_aux, key_esc, uart,
                 WIDTH=640, HEIGHT=480, thresholds=None):

    pto = YbProtocol()
    mode = 1
    data = 0

    # 默认阈值（与 get_rect.py 相同）
    if thresholds is None:
        thresholds = [
            (67, 100, 4, 40, -12, 24),  # 红色阈值
            (42, 100, -128, -17, 6, 66),# 绿色阈值
            (43, 99, -43, -4, -56, -7), # 蓝色阈值
            (37, 100, -128, 127, -128, -27)
        ]

    # 选择当前阈值
    color_index = 0
    threshold = thresholds[color_index]
    detect_color = get_closest_rgb(threshold)

    # 状态变量
    flag_find_first_rect = False
    flag_find_second_rect = False
    first_rect_corners = [[0, 0]] * 4
    second_rect_corners = [[0, 0]] * 4
    show_first_rect = True
    show_second_rect = True
    show_target_rect = True
    found_rect = 0
    send_state = 0
    last_laser_x = 0
    last_laser_y = 0
    last_laser_age = LASER_HOLD_FRAMES + 1
    rect_confirm_count = 0
    rect_candidate_corners = [[0, 0]] * 4
    rect_candidate_area = 0

    clock = time.clock()

    while True:
        clock.tick()
        os.exitpoint()
        img = sensor.snapshot()
        # Do not blur the image here. When the strong green spot is close to the
        # red spot, gaussian blur mixes colors and makes the red spot disappear.

        # 一键退出
        if key_esc.is_pressed():
            time.sleep(0.05)
            return thresholds

        # 按下主按键切换模式
        if key_main.is_pressed():
            time.sleep(0.1)
            while key_main.is_pressed():
                time.sleep(0.1)
            mode = mode + 1
            flag_find_first_rect = False
            flag_find_second_rect = False
            found_rect = 0
            rect_confirm_count = 0
            rect_candidate_area = 0
        if mode >= 6:
            mode = 1  # 模式循环

        # 模式1：色块检测与坐标发送
        if mode == 1:
            target_blob = None
            last_point = (last_laser_x, last_laser_y) if last_laser_age <= LASER_HOLD_FRAMES else None
            blobs = find_laser_blobs(img, threshold, TRACK_ROI)
            if blobs:
                target_blob = process_blobs(img, blobs, detect_color, pto, last_point)  # 画框和十字
                if target_blob:
                    last_laser_x = target_blob[5]
                    last_laser_y = target_blob[6]
                    last_laser_age = 0
                else:
                    last_laser_age += 1
                # 检测辅助按键，发送色块坐标
                if target_blob and key_aux.is_pressed():
                    time.sleep(0.1)
                    while key_aux.is_pressed():
                        time.sleep(0.1)
                    send_xy(uart, target_blob[5], target_blob[6])  # 发送最大色块的中心坐标
                    num = 1
                    #print(num)
            else:
                last_laser_age += 1
            # 串口接收数据
            data = uart.read()
            #print(data)
            flag_find_first_rect = False
            flag_find_second_rect = False
            rect_confirm_count = 0
            draw_message(img, mode)  # 显示当前模式
            draw_blob_debug(img, blobs, target_blob)
            draw_threshold_debug(img, threshold)
            img.draw_rectangle(TRACK_ROI, color = (255, 255, 255), thickness=1)
            Display.show_image(img)  # 显示图像

        elif mode == 2:
            target_blob = None
            last_point = (last_laser_x, last_laser_y) if last_laser_age <= LASER_HOLD_FRAMES else None
            blobs = find_laser_blobs(img, threshold, TRACK_ROI)
            if blobs:
                target_blob = process_blobs(img, blobs, detect_color, pto, last_point)  # 画框和十字
                if target_blob:
                    last_laser_x = target_blob[5]
                    last_laser_y = target_blob[6]
                    last_laser_age = 0
                    send_xy(uart, last_laser_x, last_laser_y)
                else:
                    last_laser_age += 1
                    if last_laser_age <= LASER_HOLD_FRAMES:
                        img.draw_cross(last_laser_x, last_laser_y, color=(255, 255, 0), thickness=1)
                        send_xy(uart, last_laser_x, last_laser_y)
            else:
                last_laser_age += 1
                if last_laser_age <= LASER_HOLD_FRAMES:
                    img.draw_cross(last_laser_x, last_laser_y, color=(255, 255, 0), thickness=1)
                    send_xy(uart, last_laser_x, last_laser_y)
            #print(data)
            draw_message(img, mode)  # 显示当前模式
            draw_blob_debug(img, blobs, target_blob)
            draw_threshold_debug(img, threshold)
            img.draw_rectangle(TRACK_ROI, color = (255, 255, 255), thickness=1)
            Display.show_image(img)  # 显示图像

        elif mode == 3:
            # 找外框
            if flag_find_second_rect == False:
                best_rect = None
                best_area = 0
                for rect in img.find_rects(threshold = RECT_FIND_THRESHOLD, x_gradient=8, y_gradient=8):
                    if rect:
                        area = rect.magnitude()
                        if area > best_area:
                            best_area = area
                            best_rect = rect

                rect_candidate_area = best_area
                if best_rect and best_area > RECT_MIN_MAGNITUDE:
                    rect_confirm_count += 1
                    rect_candidate_corners = best_rect.corners()
                    if rect_confirm_count >= RECT_CONFIRM_FRAMES:
                        flag_find_second_rect = True
                        # 获取矩形的四个角的坐标
                        second_rect_corners = rect_candidate_corners
                else:
                    rect_confirm_count = 0

                img.draw_string_advanced(0, 145, 18, "R:%d A:%d" % (rect_confirm_count, rect_candidate_area), color=(255, 255, 0))

            if flag_find_second_rect == True:
                if found_rect == 0:
                    found_rect = 1
                    print("first:", first_rect_corners)
                    print("second:", second_rect_corners)
                if show_second_rect:
                    # 绘制外框矩形的四条边
                    img.draw_line(second_rect_corners[0][0], second_rect_corners[0][1], second_rect_corners[1][0], second_rect_corners[1][1], color=(255, 255, 255))#by kongcheng
                    img.draw_line(second_rect_corners[1][0], second_rect_corners[1][1], second_rect_corners[2][0], second_rect_corners[2][1], color=(255, 255, 255))
                    img.draw_line(second_rect_corners[2][0], second_rect_corners[2][1], second_rect_corners[3][0], second_rect_corners[3][1], color=(255, 255, 255))
                    img.draw_line(second_rect_corners[3][0], second_rect_corners[3][1], second_rect_corners[0][0], second_rect_corners[0][1], color=(255, 255, 255))
                    # 圈出外框顶点
                    for p in second_rect_corners:
                        img.draw_circle(p[0], p[1], 3, color = (255, 0, 0))
                    first_rect_corners = draw_first_rect(img, second_rect_corners, shrink_ratio_x=0.86, shrink_ratio_y=0.87)
            # 检测辅助按键，发送色块坐标
            if key_aux.is_pressed():
                time.sleep(0.1)
                while key_aux.is_pressed():
                    time.sleep(0.1)
                if flag_find_second_rect:
                    process_and_pack_corners(uart, second_rect_corners, first_rect_corners)
            draw_message(img, mode)  # 显示当前模式
            Display.show_image(img)
            time.sleep_ms(1)

        #模式4和其他
        else:
            draw_message(img, mode)
            Display.show_image(img)
